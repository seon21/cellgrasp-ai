"""CellGrasp AI: Fusion 360 guarded XYZ layout generator (mm inputs).

Run inside Fusion (Utilities > Scripts and Add-Ins). This is an envelope CAD
model, not a vendor-accurate assembly, collision proof or fabrication release.
Regenerate after adjusting dimensions; R01 solid proxies live in BaseFeatures
inside a parametric assembly (the proxies themselves are not feature-parametric).
No motion is commanded to hardware. Exports are local STEP/F3D and view images.
"""
import os
import tempfile
import traceback
import adsk.core
import adsk.fusion

P = dict(base_x=640, base_y=540, guard_h=660, x_travel=350, y_travel=250,
         z_travel=120, block_nominal=45.4, block_clear=46, x_block_centres=65,
         x_rail=500, y_rail=350, z_rail=200, x_rail_y0=45, x_rail_y1=495,
         y_rail_spacing=120, z_rail_spacing=50, x_rail_z=240,
         y_rail_z=299, z_rail_bottom=140, z_block_home=300, tcp_drop=140,
         rail_height=8, block_stack=13, guard_thick=4, camera_lens_z=550,
         screw_length=250, screw_diameter=8, screw_pitch=2, screw_lead=2,
         target_x=300, target_y=200, plate_thick=6)

def derive(p):
    # Exact end allowance uses rounded-up 46 mm swept block (HIWIN 45.8 max).
    mx=(p['x_rail']-p['x_travel']-p['block_clear']-p['x_block_centres'])/2
    my=(p['y_rail']-p['y_travel']-p['block_clear'])/2
    mz=(p['z_rail']-p['z_travel']-p['block_clear'])/2
    assert min(mx,my,mz)>=15, 'Insufficient end allowance; change rail length.'
    x0=(p['base_x']-p['x_rail'])/2+mx+(p['block_clear']+p['x_block_centres'])/2
    y0=(p['base_y']-p['y_rail'])/2+my+p['block_clear']/2
    assert abs(p['z_block_home']-p['z_rail_bottom']-p['z_rail']+mz+p['block_clear']/2)<1e-6
    return x0,y0,mx,my,mz

def point(x,y,z): return adsk.core.Point3D.create(x/10,y/10,z/10)
def vec(x,y,z): return adsk.core.Vector3D.create(x,y,z)

def run(context):
    app=adsk.core.Application.get(); ui=app.userInterface
    output=os.path.join(os.path.expanduser('~'),'Documents','CellGrasp_Gantry_Exports')
    report_path=os.path.join(output,'generation_report.txt')
    stage='initialization'
    joint_report=[]
    try:
        os.makedirs(output,exist_ok=True)
        p=P; x,y,mx,my,mz=derive(p); cx=p['base_x']/2; cy=p['base_y']/2
        bx=p['base_x']; by=p['base_y']; gh=p['guard_h']; zrail=p['x_rail_z']
        yz=p['y_rail_z']; zhome=p['z_block_home']; tcp=zhome-p['tcp_drop']
        doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design=adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            raise RuntimeError('No active Fusion design.')
        design.designType=adsk.fusion.DesignTypes.ParametricDesignType
        root=design.rootComponent
        mgr=adsk.fusion.TemporaryBRepManager.get()
        origins={}; occs={}
        for name,origin in [('base_link',(0,0,0)),('x_carriage',(x,cy,zrail)),
                            ('y_carriage',(x,y,yz+p['block_stack'])),('z_toolhead',(x,y,zhome))]:
            t=adsk.core.Matrix3D.create(); t.translation=vec(origin[0]/10,origin[1]/10,origin[2]/10)
            occ=root.occurrences.addNewComponent(t); occ.component.name=name
            occs[name]=occ; origins[name]=origin
        # Some Fusion versions ground a newly inserted occurrence to its parent.
        # Remove that implicit constraint before creating the serial joint chain.
        for name,occ in occs.items():
            if hasattr(occ,'isGroundToParent') and occ.isGroundToParent:
                occ.isGroundToParent=False
            occ.isGrounded=(name=='base_link')

        # Generate the original transient BReps first; only commit them while
        # their component's BaseFeature is in edit mode (parametric API rule).
        stage='R01 temporary body generation'
        pending={name:[] for name in occs}

        def local(link,a): return point(*(a[i]-origins[link][i] for i in range(3)))
        def tmpbox(link,a,d):
            assert min(d)>0
            c=tuple(a[i]+d[i]/2 for i in range(3))
            ob=adsk.core.OrientedBoundingBox3D.create(local(link,c),vec(1,0,0),vec(0,1,0),d[0]/10,d[1]/10,d[2]/10)
            return mgr.createBox(ob)
        def cyl(link,a,b,r): return mgr.createCylinderOrCone(local(link,a),r/10,local(link,b),r/10)
        def add(link,name,body):
            if not body:
                raise RuntimeError('Temporary BRep creation failed: '+name)
            pending[link].append((name,body))
            return name
        def box(link,name,a,d): return add(link,name,tmpbox(link,a,d))
        def cylinder(link,name,a,b,r): return add(link,name,cyl(link,a,b,r))
        B='base_link'; X='x_carriage'; Y='y_carriage'; Z='z_toolhead'
        guards=[]
        # Base 2040 (40 mm vertical), support columns, rail beams.
        for i,v in enumerate([0,by-20]): box(B,f'2040_base_X_{i+1}',(0,v,0),(bx,20,40))
        for i,v in enumerate([0,(bx-20)/2,bx-20]): box(B,f'2040_base_Y_{i+1}',(v,20,0),(20,by-40,40))
        box(B,'removable_deck_6mm',(20,20,40),(bx-40,by-40,6))
        for j,ry in enumerate([p['x_rail_y0'],p['x_rail_y1']]):
            for i,xx in enumerate([40,bx-80]): box(B,f'2040_X_support_{j}_{i}',(xx,ry-10,40),(40,20,160))
            box(B,f'2040_X_guide_beam_{j}',(40,ry-10,200),(bx-80,20,40))
            box(B,f'MGN12_X_rail_{j}',((bx-p['x_rail'])/2,ry-6,zrail),(p['x_rail'],12,p['rail_height']))
            for k,dx in enumerate([-p['x_block_centres']/2,p['x_block_centres']/2]):
                box(X,f'MGN12H_X_block_{j}_{k}',(x+dx-p['block_nominal']/2,ry-13.5,zrail+8),(p['block_nominal'],27,5))
            belt_y=ry+(25 if j==0 else -25)
            box(X,f'X_bridge_end_plate_{j}',(x-78,ry-(20 if j==0 else 35),zrail+13),(156,55,6))
            # X belt plane = XZ; pulley axes and common shaft = Y. Paired
            # inside offset routes avoid the rail-beam solid envelopes.
            for k,zz in enumerate([212.6,225.4]): box(B,f'GT2_X_run_{j}_{k}',(30,belt_y-3,zz-1),(bx-60,6,2))
            for k,xx in enumerate([30,bx-30]): cylinder(B,f'X_pulley_{j}_{k}',(xx,belt_y-4,219),(xx,belt_y+4,219),6.37)
            box(X,f'X_belt_clamp_bracket_{j}',(x-10,belt_y-4,225.4),(20,8,zrail+13-225.4))
            for k,xx in enumerate([75,bx-85]): box(B,f'X_endstop_reserve_{j}_{k}',(xx,ry-19,249),(8,8,10))
        cylinder(B,'X_sync_shaft_envelope',(30,48,219),(30,by-20,219),4)
        box(B,'X_NEMA17_reserved',(9,6,198),(42,42,42))
        for j,rx in enumerate([x-p['y_rail_spacing']/2,x+p['y_rail_spacing']/2]):
            box(X,f'2040_Y_bridge_beam_{j}',(rx-10,20,259),(20,by-40,40))
            box(X,f'MGN12_Y_rail_{j}',(rx-6,(by-p['y_rail'])/2,yz),(12,p['y_rail'],8))
            box(Y,f'MGN12H_Y_block_{j}',(rx-13.5,y-p['block_nominal']/2,yz+8),(27,p['block_nominal'],5))
            box(Y,f'Y_carriage_side_plate_{j}',(rx-15,y-40,yz+13),(30,80,6))
        for j,yy in enumerate([y-40,y+34]): box(Y,f'Y_carriage_crossstrap_{j}',(x-45,yy,yz+13),(90,6,6))
        # Y belt plane = YZ; pulley axes = X, offset outside the left bridge beam.
        for j,zz in enumerate([yz-25.4,yz-12.6]): box(X,f'GT2_Y_run_{j}',(x-81,43,zz-1),(6,by-86,2))
        for j,yy in enumerate([43,by-43]): cylinder(X,f'Y_pulley_{j}',(x-82,yy,yz-19),(x-74,yy,yz-19),6.37)
        box(Y,'Y_belt_clamp_bracket',(x-82,y-10,yz-12.6),(12,20,25.6))
        box(X,'Y_NEMA17_reserved',(x-124,22,yz-40),(42,42,42))
        # Vertical fixed Z guide assembly and moving toolhead. Rail mount normal +X.
        box(Y,'Z_fixed_plate_6mm',(x-25,y-42,130),(6,84,220))
        box(Y,'Z_mount_bracket',(x-45,y-40,318),(20,80,16))
        for j,ry in enumerate([y-25,y+25]):
            box(Y,f'MGN12_Z_rail_{j}',(x-19,ry-6,p['z_rail_bottom']),(8,12,p['z_rail']))
            box(Z,f'MGN12H_Z_block_{j}',(x-11,ry-13.5,zhome-p['block_nominal']/2),(5,27,p['block_nominal']))
        box(Z,'Z_moving_plate_4mm',(x-6,y-40,zhome-28),(4,80,56))
        cylinder(Y,'TR8x2_single_start_screw_proxy',(x+23,y,130),(x+23,y,130+p['screw_length']),p['screw_diameter']/2)
        cylinder(Z,'TR8x2_matching_nut_proxy',(x+23,y,zhome-8),(x+23,y,zhome+8),9)
        box(Z,'nut_to_moving_plate_bracket',(x-2,y-12,zhome-8),(25,24,16))
        for j,zz in enumerate([130,369]): box(Y,f'Z_bearing_bracket_{j}',(x+12,y-15,zz),(22,30,10))
        box(Y,'Z_NEMA17_reserved',(x+2,y-21,389),(42,42,42))
        box(Y,'counterbalance_retention_reserve',(x-44,y+26,240),(16,20,105))
        box(Z,'lightweight_tool_spine',(x-2,y-14,tcp+40),(8,28,zhome-28-tcp-40))
        box(Z,'5kg_load_cell_envelope',(x-12,y-40,tcp+35),(24,80,12))
        box(Z,'jaw_actuator_proxy',(x-19,y-32,tcp+14),(38,64,21))
        for j,yy in enumerate([y-27,y+17]): box(Z,f'compliant_jaw_pad_{j}',(x-12,yy,tcp),(24,10,14))
        box(Z,'HX711_envelope',(x-17,y+32,tcp+48),(20,12,5))
        # Fixture on base. Housings are illustrative empty shell walls, not cells.
        box(B,'tray_330x230x6',(cx-165,cy-115,46),(330,230,6))
        for j,yy in enumerate([cy-100,cy+97]): box(B,f'inert_housing_Ywall_{j}',(cx-150,yy,52),(300,3,30))
        for j,xx in enumerate([cx-150,cx+147]): box(B,f'inert_housing_Xwall_{j}',(xx,cy-97,52),(3,194,30))
        for j,xx in enumerate([cx-162,cx+150]): box(B,f'adjustable_tray_clamp_{j}',(xx,cy-28,52),(12,56,18))
        box(B,'placement_tray_proxy',(cx+75,cy+43,52),(62,46,8))
        for i,xx in enumerate([cx-90,cx-25,cx+40]): cylinder(B,f'inert_dummy_{i}',(xx,cy-30,52),(xx,cy-30,86),12)
        # Fixed cage. Panels are envelope representations; door hardware and access
        # distances need qualified design review. Door is shown closed.
        for xx in [0,bx-20]:
            for yy in [0,by-20]: box(B,f'2020_guard_post_{xx}_{yy}',(xx,yy,40),(20,20,gh-60))
        for yy in [0,by-20]: box(B,f'2020_guard_top_X_{yy}',(0,yy,gh-20),(bx,20,20))
        for xx in [0,bx-20]: box(B,f'2020_guard_top_Y_{xx}',(xx,20,gh-20),(20,by-40,20))
        box(B,'2020_camera_bridge',(cx-10,20,gh-20),(20,by-40,20))
        box(B,'camera_drop_mount',(cx-15,cy-12,p['camera_lens_z']+28),(30,24,gh-20-p['camera_lens_z']-28))
        box(B,'RGBD_camera_proxy_lens_down',(cx-45,cy-15,p['camera_lens_z']),(90,30,28))
        for xx in [0,bx-p['guard_thick']]: guards.append(box(B,f'PC_side_{xx}',(xx,20,40),(p['guard_thick'],by-40,gh-60)))
        guards.append(box(B,'PC_rear',(20,by-p['guard_thick'],40),(bx-40,p['guard_thick'],gh-60)))
        guards.append(box(B,'PC_front_interlocked_door_closed',(20,0,40),(bx-40,p['guard_thick'],gh-60)))
        guards.append(box(B,'PC_roof',(0,0,gh-p['guard_thick']),(bx,by,p['guard_thick'])))
        # E-stop plate and mounting cutout use 22.5 mm nominal only; actual switch datasheet controls.
        plate=tmpbox(B,(20,-4,460),(80,4,100))
        if not mgr.booleanOperation(plate,cyl(B,(60,-6,515),(60,2,515),11.25),adsk.fusion.BooleanTypes.DifferenceBooleanType): raise RuntimeError('E-stop plate cutout failed')
        add(B,'E_STOP_plate_22p5_provisional',plate)
        switchplate=tmpbox(B,(20,5,592),(50,4,44))
        if not mgr.booleanOperation(switchplate,tmpbox(B,(34,3,608),(20,8,12)),adsk.fusion.BooleanTypes.DifferenceBooleanType): raise RuntimeError('Switch opening failed')
        add(B,'guard_switch_bracket_20x12_provisional',switchplate)
        box(B,'guard_switch_body_keepout',(20,5,600),(35,22,30))

        # Insert transient solids into one BaseFeature per link. The result
        # bodies (not the editable source bodies) control saved visibility.
        result_bodies={}
        for link,items in pending.items():
            stage='BaseFeature: '+link
            comp=occs[link].component
            bf=comp.features.baseFeatures.add()
            if not bf or not bf.startEdit():
                raise RuntimeError('Cannot enter BaseFeature edit mode: '+link)
            try:
                for name,body in items:
                    result=comp.bRepBodies.add(body,bf)
                    if not result:
                        raise RuntimeError('Cannot insert body: '+name)
                    result.name=name
            finally:
                if not bf.finishEdit():
                    raise RuntimeError('Cannot exit BaseFeature edit mode: '+link)
            bodies=bf.bodies
            if bodies.count!=len(items):
                raise RuntimeError('BaseFeature result count mismatch: '+link)
            result_bodies[link]={}
            for i,(name,_) in enumerate(items):
                body=bodies.item(i)
                body.name=name
                result_bodies[link][name]=body
        guard_bodies=[result_bodies[B][name] for name in guards]
        if design.designType!=adsk.fusion.DesignTypes.ParametricDesignType:
            raise RuntimeError('Design must remain parametric for as-built joints.')

        # R01 link origins are already the intended joint anchors. Reuse the
        # child's origin in assembly context: unlike raw Point3D construction
        # points, this is valid parametric JointGeometry. All axes are global.
        vp=app.activeViewport
        def position(link):
            t=occs[link].transform2.translation  # Fusion length unit = cm
            return (t.x,t.y,t.z)
        def relative(parent,child):
            a=position(parent); b=position(child)
            return tuple(b[i]-a[i] for i in range(3))
        def verify_home():
            for link,origin in origins.items():
                if any(abs(v-o/10)>0.001 for v,o in zip(position(link),origin)):
                    raise RuntimeError('R01 home position changed: '+link)
        def refresh():
            vp.refresh()
            adsk.doEvents()

        joints=[]
        std_dirs=[adsk.fusion.JointDirections.XAxisJointDirection,
                  adsk.fusion.JointDirections.YAxisJointDirection,
                  adsk.fusion.JointDirections.ZAxisJointDirection]
        def make_slider(name,first,second,child,mode,axis,std_dir):
            anchor=occs[child].component.originConstructionPoint.createForAssemblyContext(occs[child])
            geo=adsk.fusion.JointGeometry.createByPoint(anchor)
            if not geo:
                raise RuntimeError('Cannot create parametric joint geometry: '+name)
            ji=root.asBuiltJoints.createInput(occs[first],occs[second],geo)
            if mode=='custom':
                ok=ji.setAsSliderJointMotion(adsk.fusion.JointDirections.CustomJointDirection,axis)
            else:
                ok=ji.setAsSliderJointMotion(std_dir)
            if not ok:
                return None,None
            j=root.asBuiltJoints.add(ji)
            if not j:
                raise RuntimeError('Cannot create '+name)
            j.name=name
            m=adsk.fusion.SliderJointMotion.cast(j.jointMotion)
            if not m:
                raise RuntimeError('Joint is not a Slider: '+name)
            return j,m
        def at_home():
            return all(abs(v-o/10)<=0.001 for link,origin in origins.items() for v,o in zip(position(link),origin))
        def probe_slider(parent,child,m,probe):
            before=relative(parent,child)
            try:
                m.slideValue=probe
                refresh()
                sv=m.slideValue
                after=relative(parent,child)
                delta=tuple(after[i]-before[i] for i in range(3))
                if all(abs(v)<0.002 for v in delta):
                    design.computeAll()
                    refresh()
                    sv=m.slideValue
                    after=relative(parent,child)
                    delta=tuple(after[i]-before[i] for i in range(3))
            finally:
                m.slideValue=0.0
                refresh()
                if not at_home():
                    design.computeAll()
                    refresh()
            verify_home()
            return sv,delta

        for name,parent,child,axis,idx,lo,hi in [
            ('joint_x',B,X,root.xConstructionAxis,0,0,p['x_travel']),
            ('joint_y',X,Y,root.yConstructionAxis,1,0,p['y_travel']),
            ('joint_z',Y,Z,root.zConstructionAxis,2,-p['z_travel'],0)]:
            stage='Slider: '+name
            verify_home()
            probe=-0.1 if hi==0 else 0.1  # cm, inside requested limits
            expected=tuple(probe if i==idx else 0 for i in range(3))
            std_dir=std_dirs[idx]
            joint=None
            motion=None
            sign=None
            fallback=None
            diag=[]
            for mode in ('custom','std'):
                for first,second in [(child,parent),(parent,child)]:
                    j,m=make_slider(name,first,second,child,mode,axis,std_dir)
                    if j is None:
                        diag.append(f'{mode}/{first}->{second}: rejected')
                        continue
                    sv,delta=probe_slider(parent,child,m,probe)
                    diag.append(f'{mode}/{first}->{second}: sv={sv:.4f} d=({delta[0]:.4f},{delta[1]:.4f},{delta[2]:.4f})')
                    if all(abs(a-b)<0.002 for a,b in zip(delta,expected)):
                        joint,motion,sign=j,m,1
                        break
                    if fallback is None and all(abs(a+b)<0.002 for a,b in zip(delta,expected)):
                        fallback=(first,second,mode)
                    if not j.deleteMe():
                        raise RuntimeError('Cannot remove wrong-direction joint: '+name)
                if joint is not None:
                    break
            if joint is None and fallback is not None:
                first,second,mode=fallback
                joint,motion=make_slider(name,first,second,child,mode,axis,std_dir)
                if joint is None:
                    raise RuntimeError('Fallback slider rejected: '+name)
                _,delta=probe_slider(parent,child,motion,probe)
                if not all(abs(a+b)<0.002 for a,b in zip(delta,expected)):
                    raise RuntimeError('Fallback slider changed direction: '+name+' | '+'; '.join(diag))
                sign=-1
            if joint is None:
                raise RuntimeError('Could not validate signed slider motion: '+name+' | '+'; '.join(diag))
            eff_lo,eff_hi=(lo,hi) if sign==1 else (-hi,-lo)
            lim=motion.slideLimits
            lim.minimumValue=eff_lo/10; lim.maximumValue=eff_hi/10
            lim.isMinimumValueEnabled=True; lim.isMaximumValueEnabled=True
            if (not lim.isMinimumValueEnabled or not lim.isMaximumValueEnabled or
                abs(lim.minimumValue-eff_lo/10)>1e-6 or abs(lim.maximumValue-eff_hi/10)>1e-6):
                raise RuntimeError('Slider limit readback failed: '+name)
            joints.append(name)
            axis_label=('+' if sign==1 else '-')+'XYZ'[idx]
            joint_report.append(f'{name}: {parent} -> {child}; CAD {axis_label}; '
                                f'[{eff_lo/1000:.3f}, {eff_hi/1000:.3f}] m; signed CAD probe PASS')

        stage='assembly verification'
        if not design.computeAll():
            raise RuntimeError('Parametric design recompute failed.')
        verify_home()
        if root.asBuiltJoints.count!=3 or root.joints.count!=0:
            raise RuntimeError('Assembly must have exactly three as-built Slider joints.')
        if [k for k,v in occs.items() if v.isGrounded]!=[B]:
            raise RuntimeError('Only base_link may be grounded.')
        if any(getattr(occs[k],'isGroundToParent',False) for k in (X,Y,Z)):
            raise RuntimeError('Moving occurrence is grounded to its parent.')
        # Export the complete, guarded home-pose assembly. Stage all files so
        # an API failure cannot masquerade as a successful new export batch.
        views=[('01_assembly_iso',(1000,-800,1050),(0,0,1),True),
               ('02_internal_iso',(1050,-850,900),(0,0,1),False),
               ('03_top_fixture',(cx,cy,1500),(0,1,0),False)]
        def set_view(eye,up,show):
            for body in guard_bodies:
                body.isLightBulbOn=show
            cam=vp.camera; cam.eye=point(*eye); cam.target=point(cx,cy,330)
            cam.upVector=vec(*up); cam.isFitView=True; vp.camera=cam
            refresh()
        def require_file(path):
            if not os.path.isfile(path) or os.path.getsize(path)==0:
                raise RuntimeError('Missing or empty export: '+path)
        em=design.exportManager
        with tempfile.TemporaryDirectory(prefix='.cellgrasp_',dir=output) as tmp:
            stage='guarded STEP/F3D exports'
            set_view(*views[0][1:])
            files=['CellGrasp_Gantry_Layout.step','CellGrasp_Gantry_Layout.f3d']
            step_path=os.path.join(tmp,files[0]); f3d_path=os.path.join(tmp,files[1])
            if not em.execute(em.createSTEPExportOptions(step_path,root)):
                raise RuntimeError('STEP export failed.')
            require_file(step_path)
            if not em.execute(em.createFusionArchiveExportOptions(f3d_path,root)):
                raise RuntimeError('F3D export failed.')
            require_file(f3d_path)
            try:
                for name,eye,up,show in views:
                    stage='viewport capture: '+name
                    set_view(eye,up,show)
                    path=os.path.join(tmp,name+'.png')
                    if not vp.saveAsImageFile(path,1600,1200):
                        raise RuntimeError('Viewport capture failed: '+name)
                    require_file(path)
                    with open(path,'rb') as image:
                        if image.read(8)!=b'\x89PNG\r\n\x1a\n':
                            raise RuntimeError('Invalid PNG: '+name)
                    files.append(name+'.png')
            finally:
                set_view(*views[0][1:])
            stage='publish export files'
            for name in files:
                os.replace(os.path.join(tmp,name),os.path.join(output,name))
            with open(report_path,'w',encoding='utf-8') as f:
                f.write('Status: PASS - five CAD/image exports generated and checked.\n')
                f.write('R01 geometry; parametric BaseFeatures; only base_link grounded.\n')
                f.write('Created joints: '+', '.join(joints)+'\n')
                f.write('\n'.join(joint_report)+'\n')
                f.write(f'End margins X/Y/Z: {mx:.1f}/{my:.1f}/{mz:.1f} mm per end.\n')
                f.write('Exports:\n'+'\n'.join(f'{n}: {os.path.getsize(os.path.join(output,n))} bytes' for n in files)+'\n')
                f.write('Issues: None reported by API.\n')
                f.write('CAD envelope only: clearance, URDF inertias and qualified physical safety remain unverified.\n')
        ui.messageBox('CellGrasp layout generated. Six exports saved to:\n'+output+'\nJoints: '+', '.join(joints)+'\nSee generation_report.txt for signed-motion and limit checks.')
    except Exception:
        failure=traceback.format_exc()
        try:
            with open(report_path,'w',encoding='utf-8') as f:
                f.write('Status: FAIL - do not treat any existing exports as a new verified batch.\n')
                f.write('Stage: '+stage+'\n'+'\n'.join(joint_report)+'\n'+failure)
        except OSError:
            pass
        ui.messageBox('CellGrasp generator stopped at '+stage+':\n'+failure)
