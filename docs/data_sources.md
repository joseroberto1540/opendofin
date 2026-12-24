# Data sources

| Data | Source | Status |
|---|---|---|
| Reference geometry, weight, inertias, derivatives, drag polar | J. Roskam, *Airplane Flight Dynamics*, Appendix B, Table B1 (Airplane A), copied from the author's Flight Mechanics coursework (UFSC, 2026) | Check once against the book |
| Transfer functions in `tests/roskam_reference.py` | Same table, same route | Check once against the book |
| AVL geometry and run cases, `data/avl/geometry/` | The same coursework, done with a partner who authorised its use (stated by the author on 2026-12-24) | Names and comments translated to English; numbers unchanged |
| AVL results, `data/avl/results/` | Regenerated on 2026-12-24 with AVL 3.52 from those files | Match the coursework tables |
| Engine power, 160 hp | Cessna 172R (IO-360-L2A), via the coursework | Roskam gives no engine data |
| Propeller efficiency, 0.80 | Typical value | Assumption |
| Control surface limits | [EASA TCDS IM.A.051](https://www.easa.europa.eu/es/downloads/7423/en), Issue 11, 17 November 2025, Model 172R and 172S, item 21: elevator 28° up and 23° down, aileron 20° up and 15° down, rudder 17°44' each way perpendicular to the hinge | Checked on 2026-12-24. The aileron input is one value for both sides, so its limit is the 17.5° mean (a modelling choice) |
| Range of alpha for linear lift | Chosen for this project | Assumption |

The airplane in Roskam's table weighs 2650 lb and does not match a production
version exactly.

## AVL results

The `.st` files come from the `ST` command in the `OPER` menu; the `.sys` files
(state matrices) come from `S` in the `MODE` menu. `MASS` was not used, because
AVL then adds the apparent mass of the air. AVL is not distributed here.

Known differences between AVL and Roskam, found in the coursework: AVL places
the neutral point too far aft (static margin 22.8 % instead of 13.9 %), and its
control derivatives for elevator and aileron are 21 to 45 % larger. AVL does not
compute alpha-dot derivatives.

## Left out of the repository

The coursework report, the AVL executable, the refined-mesh and resized-tail
variants, the mass file (its values are in the run cases) and the Xcos diagrams.
