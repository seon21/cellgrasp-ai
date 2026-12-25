"""R01 analysis using only Python stdlib; no Fusion or ROS import.
Analytical checks, not physical certification. Run from any working directory.
"""
from __future__ import annotations
import ast
import argparse
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "cad/scripts/CellGrasp_Gantry_Fusion.py"

def read_geometry():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8-sig"))
    pnode = next(n.value for n in tree.body if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == "P" for t in n.targets))
    assert isinstance(pnode, ast.Call) and isinstance(pnode.func, ast.Name) and pnode.func.id == "dict" and not pnode.args
    p = {k.arg: ast.literal_eval(k.value) for k in pnode.keywords}
    mx = (p["x_rail"]-p["x_travel"]-p["block_clear"]-p["x_block_centres"])/2
    my = (p["y_rail"]-p["y_travel"]-p["block_clear"])/2
    mz = (p["z_rail"]-p["z_travel"]-p["block_clear"])/2
    x = (p["base_x"]-p["x_rail"])/2+mx+(p["block_clear"]+p["x_block_centres"])/2
    y = (p["base_y"]-p["y_rail"])/2+my+p["block_clear"]/2
    # Replay only the arithmetic/loop geometry declarations (not run(), imports,
    # Fusion API, or boolean cutouts). Reject unexpected AST syntax or calls.
    run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "run")
    body = next(n.body for n in run.body if isinstance(n, ast.Try))
    start = next(i for i,n in enumerate(body) if isinstance(n, ast.Assign)
                 and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "guards")
    stop = next(i for i,n in enumerate(body) if isinstance(n, ast.Assign)
                and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "plate")
    fragment = ast.Module(body=body[start:stop], type_ignores=[])
    allowed = (ast.Module,ast.Assign,ast.Name,ast.Load,ast.Store,ast.List,ast.Tuple,
               ast.For,ast.Expr,ast.Call,ast.Constant,ast.BinOp,ast.Add,ast.Sub,
               ast.Mult,ast.Div,ast.UnaryOp,ast.USub,ast.Subscript,ast.JoinedStr,
               ast.FormattedValue,ast.IfExp,ast.Compare,ast.Eq,ast.Attribute)
    for n in ast.walk(fragment):
        if not isinstance(n, allowed):
            raise ValueError(f"Unexpected CAD declaration: {type(n).__name__}")
        if isinstance(n, ast.Attribute) and not (isinstance(n.value, ast.Name) and n.value.id=="guards" and n.attr=="append"):
            raise ValueError("Unexpected attribute")
        if isinstance(n, ast.Call) and not (isinstance(n.func,ast.Name) and n.func.id in {"box","cylinder","enumerate","range"} or isinstance(n.func,ast.Attribute)):
            raise ValueError("Unexpected call")
    boxes, cylinders = {}, {}
    def box(link,name,a,d):
        boxes[name]=(link,tuple(a),tuple(d))
        return name
    def cylinder(link,name,a,b,r):
        cylinders[name]=(link,tuple(a),tuple(b),r)
        return name
    bx,by,gh=p["base_x"],p["base_y"],p["guard_h"]
    cx,cy=bx/2,by/2
    zrail,yz,zhome=p["x_rail_z"],p["y_rail_z"],p["z_block_home"]
    tcp=zhome-p["tcp_drop"]
    env=dict(p=p,x=x,y=y,bx=bx,by=by,gh=gh,cx=cx,cy=cy,zrail=zrail,yz=yz,zhome=zhome,tcp=tcp,
             B="base_link",X="x_carriage",Y="y_carriage",Z="z_toolhead",box=box,cylinder=cylinder,
             enumerate=enumerate,range=range,__builtins__={})
    exec(compile(fragment,str(SOURCE),"exec"),env)
    return p,(x,y,mx,my,mz),boxes,cylinders

def ray_box(origin, target, lo, size):
    """Slab intersection of the open camera-to-target segment with an AABB."""
    tmin,tmax=1e-9,1-1e-9
    for o,t,a,s in zip(origin,target,lo,size):
        d=t-o
        if abs(d)<1e-12:
            if not a<=o<=a+s: return False
            continue
        u,v=sorted(((a-o)/d,(a+s-o)/d))
        tmin,tmax=max(tmin,u),min(tmax,v)
        if tmin>tmax: return False
    return True

def in_fov(camera,point,hfov,aspect):
    dx,dy,dz=(point[i]-camera[i] for i in range(3))
    h=math.tan(math.radians(hfov)/2)
    return dz<0 and abs(dx)<=-dz*h and abs(dy)<=-dz*h/aspect

def run(margin=5.0,aspect=4/3):
    if margin<=0 or not math.isfinite(margin) or aspect<=0 or not math.isfinite(aspect):
        raise ValueError("Positive finite margin and aspect required")
    p,(x,y,mx,my,mz),boxes,cylinders=read_geometry()
    tray=next(v for k,v in boxes.items() if k.startswith("tray_"))
    _,a,d=tray; tray_top=a[2]+d[2]
    dummy=[v for k,v in sorted(cylinders.items()) if k.startswith("inert_dummy_")]
    assert len(dummy)==3
    target_top=max(v[2][2] for v in dummy)
    _,ca,cd=boxes["RGBD_camera_proxy_lens_down"]
    camera=(ca[0]+cd[0]/2,ca[1]+cd[1]/2,ca[2])
    home=p["z_block_home"]-p["tcp_drop"]
    low=home-p["z_travel"]
    floor=max(-p["z_travel"],tray_top+margin-home)
    qtarget=target_top-home
    checks=[]
    for axis,m in zip("XYZ",(mx,my,mz)):
        checks.append((f"{axis} rail end allowance",m>=15,f"{m:.1f} mm/end (CAD allowance; physical switch clearance pending)"))
    zhome_error=p["z_block_home"]-p["z_rail_bottom"]-p["z_rail"]+mz+p["block_clear"]/2
    checks.extend([("Z home block placement",abs(zhome_error)<1e-6,f"error {zhome_error:.3f} mm"),
                   ("Raw bottom TCP above tray",low>=tray_top+margin,f"{low:.1f} mm vs tray {tray_top:.1f} mm"),
                   ("Target-top reach with floor",floor<=qtarget<=0,f"q={qtarget/1000:.3f} m"),
                   ("Proposed floor",floor<=0 and home+floor>=tray_top+margin-1e-8,f"q >= {floor/1000:.3f} m; TCP >= {home+floor:.1f} mm")])
    for label,ok,detail in checks: print(f"{'PASS' if ok else 'FAIL':4} | {label:30} | {detail}")
    print(f"Home TCP={home:.1f} mm; raw bottom={low:.1f} mm; target top={target_top:.1f} mm; penetration={max(0,tray_top-low):.1f} mm")
    print(f"Camera CAD lens center: {camera} mm; assumed centered pinhole, optical +Z down, image X along CAD X, aspect={aspect:.4f}")
    print("FOV coverage: top-face center plus 16 rim points per dummy; shell corners at target height, no lens distortion.")
    samples=[[b]+[(b[0]+r*math.cos(i*math.pi/8),b[1]+r*math.sin(i*math.pi/8),b[2]) for i in range(16)] for _,a,b,r in dummy]
    cx,cy=camera[:2]
    corners=[(cx+sx*p["target_x"]/2,cy+sy*p["target_y"]/2,target_top) for sx in (-1,1) for sy in (-1,1)]
    print("HFOV | VFOV | dummy 0/1/2 | housing corners")
    for f in (60,75,90):
        vf=math.degrees(2*math.atan(math.tan(math.radians(f)/2)/aspect))
        flags=[all(in_fov(camera,s,f,aspect) for s in group) for group in samples]
        print(f"{f:4} | {vf:4.1f} | {' / '.join('PASS' if v else 'FAIL' for v in flags)} | {'PASS' if all(in_fov(camera,c,f,aspect) for c in corners) else 'FAIL'}")
    print("Ray/AABB occlusion (sampled top-face rays; PASS=no intersecting box):")
    print("pose | roof bridge D0/D1/D2 | moving Y beams D0/D1/D2 | other modeled boxes D0/D1/D2")
    for label,qx,qy,qz in [("home",0,0,0),("mid-X",p["x_travel"]/2,0,0),("far-X",p["x_travel"],0,0),("mid-XY",p["x_travel"]/2,p["y_travel"]/2,0)]:
        def hit(name,group):
            link,a,d=boxes[name]
            offs=(0,0,0) if link=="base_link" else (qx,0,0) if link=="x_carriage" else (qx,qy,0) if link=="y_carriage" else (qx,qy,qz)
            lo=tuple(a[i]+offs[i] for i in range(3))
            return any(ray_box(camera,s,lo,d) for s in group)
        roof=["2020_camera_bridge"]
        moving=[k for k in boxes if k.startswith(("2040_Y_bridge_beam_","MGN12_Y_rail_"))]
        other=[k for k in boxes if k not in roof+moving and not k.startswith(("PC_","RGBD_camera_proxy"))]
        def flags(names):
            return "/".join("FAIL" if any(hit(k,g) for k in names) else "PASS" for g in samples)
        print(f"{label:8} | {flags(roof):14} | {flags(moving):14} | {flags(other)}")
        for i,g in enumerate(samples):
            hits=[k for k in moving+other if hit(k,g)]
            if hits: print(f"  D{i} intersected: {', '.join(hits)}")
    print("NOTE: sampled rays and box envelopes only; cylinders, guard refraction, wiring, real lens depth range and continuous motion are NOT validated.")
    print("Raw CAD Z failure is expected; use the restricted planning URDF and independent physical safety review.")
    return all(ok for label,ok,_ in checks if label!="Raw bottom TCP above tray")

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--margin-mm",type=float,default=5.0,help="assumed positive clearance above tray")
    parser.add_argument("--aspect",type=float,default=4/3,help="image width/height, assumption")
    args=parser.parse_args()
    raise SystemExit(0 if run(args.margin_mm,args.aspect) else 1)
