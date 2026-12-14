| Req. | Requirement | Measured | Target | Status | Lesson | Script |
|---|---|---|---|---|---|---|
| R1 | Workspace: whole 250x300 mm cut area reachable with the 30 deg knife tilt | 100.0 % covered | 100 % | **PASS** | L5, L10 | `workspace.py` |
| R2 | No singularity along the task (|c3|, |s5| >= sin 15 deg; wrist >= 5 cm off J1) | min factor ratio 1.93 | >= 1 | **PASS** | L6 | `manipulability.py` |
| R3 | Static: 1 kg payload + 20 N anywhere, x1.5 <= reducer average-torque limit | min margin x1.20 (J3) | >= 1 | **PASS** | L7, L10 | `actuators.py` |
| R4 | Cut path: peak <= repeated-peak limit, average <= average-torque limit | max load ratio 0.14 | <= 1 | **PASS** | L7, L10 | `actuators.py` |
| R5 | Cut speed 20 mm/s within 5 % | max deviation 0.00 % | <= 5 % | **PASS** | L8 | `trajectory.py` |
| R6 | Joint speeds <= 3 rad/s | max 0.64 rad/s | <= 3 | **PASS** | L8 | `manipulability.py` |
| R7 | Joint limits never closer than 5 deg | min margin 30.5 deg | >= 5 deg | **PASS** | L4, L5 | `manipulability.py` |
| R8 | Tip accuracy during the cut <= 0.5 mm (with gravity comp. + integral) | 0.418 mm (PD only: 1.29 mm) | <= 0.5 mm | **PASS** | L7, L9 | `gravity_comp.py` |
| R9 | Model validity: Isaac Sim torques = hand-derived Newton-Euler | RMS difference 0.08 % | <= 1 % | **PASS** | L7 | `compare_torques.py` |
