# R01 CAD audit

Evidence: [native Fusion report](exports/generation_report.txt). Windows audit uses source AST and a geometry declaration replay without Fusion or ROS. Results are analytical, not physical.

| Check | Status | Evidence / boundary |
|---|---|---|
| F3D | Verified file + reported API success | 496209 bytes; parametric native archive |
| STEP | Verified file + reported API success | 587008 bytes; CAD interchange, not joints |
| Assembly ISO | Verified file + visually inspected | 177594 bytes; guard appears too opaque for hero image |
| Internal ISO | Verified file + visually inspected | 273050 bytes; rails, roof bridge and dummy cells visible |
| Top fixture | Verified file + visually inspected | 88678 bytes; grey overlay obscures details |
| Generation report | Verified file | 794 bytes; Status PASS, no API issues |
| Grounding | Verified by native Fusion report | Only base_link grounded |
| X signed slider | Verified by native Fusion report | +X, [0, 0.350] m |
| Y signed slider | Verified by native Fusion report | +Y, [0, 0.250] m |
| Z signed slider | Verified by native Fusion report | +Z, [-0.120, 0] m (raw CAD) |
| Endstop allocation | Calculated PASS; hardware pending | X/Y/Z = 19.5/27.0/17.0 mm per end; actual switch/stop/bracket clearance not proven |
| Raw Z drop | Calculated FAIL | TCP home 160 mm; raw bottom 40 mm vs 52 mm tray |
| Tray floor | Calculated; provisional | 5 mm margin -> qz >= -0.103 m; TCP >=57 mm. Target top 86 mm reachable at qz=-0.074 m |
| Mechanical clearances | Pending | Full travel/interference, jaw access, clamping, guard, E-stop and cable clearance |
| Camera FOV and beam occlusion | Analytical only; physical pending | 60/75/90 deg HFOV at 4:3 all cover the dummy top samples and shell corners; roof beam above lens, but moving Y beams can occlude targets mid-X |
| URDF inertias | Pending | Positive envelope approximations, TODO replace with Fusion mass properties |
| ROS 2 / MoveIt | Pending | No Ubuntu runtime, collision or planning test run |
| Physical safety | Pending | Qualified EHS review, independent actuator disconnect, interlocks, anti-drop, stop distances; no powered motion yet |

## Images

Keep R01 exports as the original evidence set. For presentation, additionally export clear guard materials (assembly), hide roof and all guard panel proxies (top), switch off layout grid/joint icons, look perpendicular to tray. Do not change real geometry or remove guarding from the actual assembly. Use new filenames (e.g. assembly_public.png, top_fixture_public.png) until verified and retain original report provenance.

![Assembly](exports/01_assembly_iso.png)
![Internal](exports/02_internal_iso.png)
![Top fixture](exports/03_top_fixture.png)

## Windows audit

From repo root: `python scripts/verify_r01_geometry.py`. Default 5 mm provisional planning margin, 4:3 image aspect. The report intentionally flags raw Z as FAIL. A successful script exit means the restricted analytical geometry checks pass; it does not imply all occlusion or raw travel checks pass. The FOV check assumes centered pinhole, no distortion, optical +Z downward, and no camera-specific range/cropping. Ray-box test is sampled; cylinders, E-stop cutouts, wiring and optical refraction excluded.

[R01 source](scripts/CellGrasp_Gantry_Fusion.py) | [STEP](exports/CellGrasp_Gantry_Layout.step) | [F3D](exports/CellGrasp_Gantry_Layout.f3d)
