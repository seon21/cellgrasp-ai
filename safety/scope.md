# CellGrasp AI - TRL 5 Scope & Claim Boundary

- **Baseline Date:** 2026-12-25 (R01 XYZ Gantry)
- **Program Window:** 16 weeks (2026-12-25 to 2027-04-15 freeze; Demo Day April 2027)
- **Team:** Seon Shiji (Lead, Docs & Safety) | Aaron (AI & Software) | Samjo (Hardware & Safety)

## 1. Architecture & Target Envelope
- **Platform:** Guarded 3-axis XYZ Cartesian extraction gantry (NOT a 5-DOF/6-DOF hobby-servo arm).
- **Usable Travel:** ~350 x 250 x 120 mm (`joint_x`: 0 to 0.350 m, `joint_y`: 0 to 0.250 m, `joint_z`: -0.120 to 0 m).
- **Frame & Guides:** 640 x 540 x 660 mm (2040/2020 aluminum extrusion, 4 mm provisional polycarbonate guard), 6 MGN12 rails / 8 MGN12H blocks (46 mm/block allocated), open-ended GT2 belts (XY), single-start TR8x2 screw (2 mm pitch / 2 mm lead, Z) with anti-drop retention.
- **Control & Telemetry:** Offline laptop running ROS 2 Humble + MoveIt 2, YOLO11n perception, ESP32 step/dir via 3x TB6600-class drivers, 24 V 10 A SMPS, 5 kg load cell + HX711, INA226 (0-36 V bus), temperature probes.
- **Load Limits:** Inert target <= 250 g; moving Z mass <= 1 kg; fixture footprint 300 x 200 mm (330 x 230 x 6 mm tray).

## 2. TRL 5 Claim Boundary
TRL 5 is claimed **strictly** for the integrated perception, 3D localization, collision-aware Cartesian extraction, and fault-handling subsystem tested on **clean, empty, decontaminated/inert 2W/3W housings** inside a simulated operational environment.

**Not claimed at TRL 5 (requires TRL 6 partner bay):** full arbitrary-pack disassembly, bonded/welded cell extraction, live high-voltage operations, thermal-runaway containment, or validated DaaS unit economics.

## 3. Hard Safety Exclusions (Mandatory)
- **NO** live, charged, damaged, or intact lithium-ion cells at the student bench (even if labeled discharged).
- **NO** cell opening, prying, cutting, welded busbar removal, chemical processing, or cell heating.
- **NO** airborne dust tests (use sealed removable speckle masks instead).
- **NO** powered gantry motion before qualified EHS/lab approval of polycarbonate guard, latching E-stop, guard interlock switch, manual reset, safety relay/contactor disconnect, and Z anti-drop retention. ESP32/software is **not** a safety-rated disconnect.
- **Force & Thermal Limits (inert bench):** normal <= 10 N, process trip 15 N, peak <= 20 N; thermal anomaly simulated only (> 40 degC, +10 degC above baseline, or stale/invalid signal). No automatic retry on stuck target.

## 4. Budget Cap & Open Gates
- **Grant Allocation:** INR 50,000 total (INR 43,000 hardware cap incl. contingency + INR 7,000 Demo Day travel reserve).
- **Active Open Gates (do not order before clearing):**
  1. Loaned registered RGB-D camera (W3-W16); verify near-field alignment and HFOV >= 47.9 deg / VFOV >= 36.9 deg at ~450 mm.
  2. Loaned 24 V safety relay/contactor + qualified EHS review.
  3. Linear guide quote or in-kind loan (R01 purchased guides push hardware estimate to INR 55,721 vs. INR 43,000 cap).
  4. Native Fusion 360 R01 execution checking Z-drop reach (past Z = 180 mm down to ~86 mm housing top) and endstop clearance.

## 5. Validation Gates (T1-T8)
T1 Nominal + geometry (20) | T2 Unseen housing (20 + 10 blocked) | T3 Lighting bands ~150/350/700 lux (3x10) | T4 Surface/occlusion (30) | T5 Stuck/current fault (10 + 5) | T6 Simulated thermal fault (5 + 5) | T7 Endurance (30 consecutive) | T8 Offline boot + safety disconnects (5 x 5).
All failed, rejected, and canceled runs are retained in `evidence/`.
