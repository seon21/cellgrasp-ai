# CellGrasp AI — TRL 5 Inert Extraction Subsystem

Guard-enclosed 3-axis XYZ Cartesian extraction cell (350 × 250 × 120 mm target travel) built for the MBRDI Student Launchpad (Dec 2026 – Apr 2027).

- **Architecture:** XYZ Cartesian gantry + RGB-D perception (YOLOv11) + ROS 2 Humble / MoveIt 2 + ESP32 step/dir control with load-cell/INA226/thermal fault latching.
- **Claim boundary:** TRL 5 target strictly covers the integrated perception, localization, extraction, and fault-handling subsystem tested on empty/decontaminated inert 2W/3W housings. No live, charged, damaged, or intact Li-ion cells on the student bench.
- **Team:** Seon Shiji (Lead, Docs & Safety) · Aaron (AI & ROS 2) · Samjo (Hardware & Safety)

## Structure
- `cad/` — Fusion 360 R01 generator script, STEP, F3D, renders
- `perception/` — YOLOv11 baseline training & `targets.json` export
- `ros2_ws/` — ROS 2 Humble / MoveIt 2 gantry URDF & supervisor node
- `firmware/` — ESP32 watchdog, limits, HX711/INA226 telemetry
- `safety/` — `scope.md`, `requirements.csv`, FMEA, E-stop wiring notes
- `tests/` & `evidence/` — T1–T8 protocols, CSV logs, demo clips
