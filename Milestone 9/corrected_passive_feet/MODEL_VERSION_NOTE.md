# Model generations and valid comparisons

Rigid-foot v1 results are superseded. Unrestricted passive-foot v2 results are superseded because rear feet became inverted. V3 omitted active-knee CAD interference; its gait results are historical and not mechanically clearance-qualified. Their archived traces must not be presented as performance of the corrected robot.

This package uses **me193-cad-clearance-v4**. Compare only actual measurements from this model generation:

| Trial | Centroid speed(cm/s) | Software target-rate cap | Duration(s) |
|---|---:|---|---:|
| Hand-coded baseline | 2.738240 | 5 rad/s | 60 |
| Selected nominal gait | 24.450784 | 5 rad/s | 60 |

The baseline-to-final difference includes gait changes and any listed target-cap change; it is not an isolated optimizer-only comparison. Motor supply and torque-speed constraints remain6V. Separate paired cap trials document software rate effects. Assumption-sensitivity cases use different friction/damping/mass values and must not replace the nominal winner's speed.
