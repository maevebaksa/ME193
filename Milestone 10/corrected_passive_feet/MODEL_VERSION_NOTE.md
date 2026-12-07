# Model generations and valid comparisons

Rigid-foot v1 results are superseded. Unrestricted passive-foot v2 results are also superseded because rear feet became inverted. Their archived traces must not be presented as performance of the corrected robot.

This package uses **me193-cad-bracket-v3**. Compare only actual measurements from this model generation:

| Trial | Centroid speed(cm/s) | Software target-rate cap | Duration(s) |
|---|---:|---|---:|
| Hand-coded baseline | 0.256374 | 1 rad/s | 60 |
| Selected nominal gait | 4.678833 | 3 rad/s | 60 |

The baseline-to-final difference includes gait changes and any listed target-cap change; it is not an isolated optimizer-only comparison. Motor supply and torque-speed constraints remain6V. Separate paired cap trials document software rate effects. Assumption-sensitivity cases use different friction/damping/mass values and must not replace the nominal winner's speed.
