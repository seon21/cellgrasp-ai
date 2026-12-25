# CellGrasp AI | Guarded Cartesian Inert Extraction

Student robotics engineering project for the MBRDI Student Launchpad (target April 2027 Demo Day). We are developing an offline, AI-guided Cartesian extraction subsystem for representative clean, empty/decontaminated 2W/3W battery housings. **TRL 5 is a target, not an achieved claim.**

![R01 internal CAD](cad/exports/02_internal_iso.png)

## R01 engineering baseline

| Parameter | R01 |
|---|---|
| Frame envelope | 640 x 540 x 660 mm, 2020/2040 extrusion |
| CAD travel | 350 x 250 x 120 mm |
| Guide system | 6 MGN12 rails (500/350/200 mm per axis), 8 MGN12H blocks |
| X/Y drive | Open-ended GT2 belts; paired X drive |
| Z drive | Single-start TR8x2 (2 mm pitch / 2 mm lead), anti-drop/counterbalance concept |
| Tool | Compliant jaw proxy, 5 kg load cell/HX711 envelope, <=250 g inert target and <=1 kg moving Z mass design targets |
| Fixture | 330 x 230 x 6 mm tray, 300 x 200 mm inert shell |
| Camera | Overhead RGB-D proxy, lens center (320, 270, 550) mm |
| Planning Z limit | -0.103 to 0 m using provisional 5 mm tray clearance, vs raw CAD -0.120 to 0 m |

## Verified vs pending

- Native Fusion report: parametric BaseFeatures, only base_link grounded, three signed prismatic CAD probes passed; 6 export files present. Rail end allocations calculated: 19.5 / 27.0 / 17.0 mm per end.
- Windows geometry analysis: full CAD Z would penetrate tray by 12 mm. Reduced planning floor proposed; target-top reach is analytical, not grasp feasibility. Ideal FOV covers samples; moving bridge occlusion remains a concern. No measured physical camera coverage.
- ROS 2 Humble / MoveIt 2: model, mock-controller configuration, launch files and Docker template prepared; **runtime, simulation, collision clearance, calibration, mass properties and physical safety validation pending**.
- No physical extraction performance, detection FPS, precision, payload validation or endurance results are claimed.

[Full R01 audit](cad/README.md) | [Generation report](cad/exports/generation_report.txt) | [Windows audit output](cad/r01_windows_audit.txt) | [Fusion script](cad/scripts/CellGrasp_Gantry_Fusion.py)

[Guarded ISO](cad/exports/01_assembly_iso.png) | [Internal ISO](cad/exports/02_internal_iso.png) | [Top fixture](cad/exports/03_top_fixture.png) | [STEP](cad/exports/CellGrasp_Gantry_Layout.step) | [F3D](cad/exports/CellGrasp_Gantry_Layout.f3d)

## Architecture and scope

Planned pipeline: RGB-D + YOLO11n primitive perception -> calibrated 3D target -> ROS 2 / MoveIt 2 trajectory -> ESP32 step/dir, force/current and thermal telemetry with fault latching. Independent hardware disconnect and qualified guard interlock are required before powered operation. This repo contains simulation scaffolding, not a real actuator driver.

No live, charged, damaged or intact Li-ion cells are admitted to the student bench, including nominally discharged cells. No pack cutting, prying, welded busbar removal, cell opening or thermal-runaway experiments. TRL 5 validation is limited to the medium-fidelity integrated inert extraction system in a relevant simulated operational environment with documented T1-T8 gates. Industrial live-HV handling and waste processing are outside scope.

## Reproduce

Windows (Python standard library only): `python scripts/verify_r01_geometry.py`

Ubuntu: [Docker walkthrough](docker/README.md) and [MoveIt collision/safety notes](ros2_ws/src/cellgrasp_gantry_moveit_config/README.md). Use default restricted planning model and mock hardware only.

## Next milestones

1. R01 render cleanup; confirm physical switch envelopes and CAD interference at all travel extremes.
2. Ubuntu Docker build, Xacro expansion, TF/axis and joint-range tests, RViz then MoveIt mock planning with intentional fault/rejection checks.
3. Obtain camera/linear-guide/safety component loan confirmations; qualify fixture, guard, independent E-stop and Z retention with campus EHS before powered motion.
4. Camera calibration, park-pose occlusion, perception/force integration, multi-housing T1-T8 tests; retain failures and actual logs. Submit evidence against TRL 5 criteria, not a premature claim.

[Scope](safety/scope.md) | [Requirements and validation gates](safety/requirements.csv)

**Team:** Seon Shiji (Lead, Business & Safety Documentation), Aaron (AI & ROS 2), Samjo (Hardware & Safety).

Public repository: [seon21/cellgrasp-ai](https://github.com/seon21/cellgrasp-ai). No open-source license is asserted by this package; team should choose one before granting reuse rights.
