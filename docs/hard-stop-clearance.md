# 60-degree hinge-stop clearance audit

This audit uses a fixed **60-degree total interval**, ±30° around the sole-down orientation at the current hardware Stand pose. The four passive hinges have different absolute CAD references. These numbers are **passive joint angles in the model**, not servo commands and not the foot angle relative to the floor.

| Leg | Proposed stop interval (CAD degrees) | Minimum clearance to bare-CAD angular collision boundary (degrees) | Recovered gait ideal-flat demand (degrees) | Maximum demand beyond stop (degrees) |
|---|---:|---:|---:|---:|
| FL | -100.539 to -40.539 | 15.645 | -59.447 to -40.176 | 0.363 |
| FR | -98.889 to -38.889 | 15.645 | -57.796 to -38.525 | 0.363 |
| RL | 25.315 to 85.315 | 15.645 | 21.691 to 45.840 | 3.624 |
| RR | 29.022 to 89.022 | 15.645 | 25.398 to 49.547 | 3.624 |

The entire proposed interval remains inside the prior exact STEP foot/shank intersection scan's collision-free interval, with at least **15.6449°** to its boundary. The original scan used a 0.01 mm³ overlap threshold. This is an audit of the saved scan, not a new CAD Boolean calculation, and it applies only to the original bare printed geometry.

The recovered gait requests a sole-flat ankle angle outside the proposed stop for about **1.8%** of front-leg samples and **12.1%** of rear-leg samples. Its rear-leg demand exceeds the stop by **3.6243°**. A truly stiff stop therefore changes the gait mechanics; a gait optimizer must not rely on the previous soft stop yielding those extra degrees. These kinematic samples assume a level body and ideally flat soles; body pitch and contact dynamics can increase or decrease the required hinge angle.

## What this does not prove

- The location of the real rubber-pad/front-lip catch is not measured or represented in the saved CAD scan.
- A collision-free printed foot/shank range does not guarantee the added rubber clears the floor or bracket.
- The modeled stop is an angular constraint, not a bumper contact shape, bolt design, material-strength check, or printable design.
- A stop cannot guarantee flat ground contact under arbitrary body load. It may transmit torque into the lower leg instead.
- A front-folding direction is not globally the same signed CAD angle on front and rear legs; use each leg's fixed reference when designing geometry.

The study can establish whether a gait remains within these modeled intervals with negligible numerical overtravel. **It cannot yet certify that a printed bumper prevents the observed real catch.** The bumper must engage before that measured catching orientation, while leaving the gait's required motion clear.

Evidence: `artifacts/hard_stop_research/clearance_audit.json` includes source hashes and per-leg values; `clearance_audit.png` compares the saved CAD limits, proposed stops, and current gait demand. No installed robot configuration, model, or gait was changed.
