# Simulation evidence generations

Use **Milestone 9/corrected_passive_feet** and **Milestone 10/corrected_passive_feet** at repository root for current PowerPoint ingredients.

| Source folder | Physics and status |
|---|---|
| `cad_quadruped_bracket` | Current four-leg study: CAD bracket stops, correctly oriented passive feet, model me193-cad-bracket-v3 |
| `cad_bracket_inspection` | Current model renders, mass budget and full URDF highlights |
| `cad_bracket_extras` | Rerun sinusoidal, environment, damage and multi-objective comparisons |
| `cad_bracket_assumptions` | Fixed-gait friction, damping and printed-mass sensitivity |
| `cad_bracket_phase_search`, `cad_bracket_slew_search` | Separate coordination and target-rate experiments |
| `cad_foot_clearance` | Exact STEP foot/bracket interference proof |
| `cad_validation/bracket_*` | Independent current-model certification |
| `cad_quadruped_passive`, `cad_passive_inspection`, `cad_passive_extras`, `cad_validation/passive_*` | Historical v2 model; unrestricted hinges allowed inverted rear feet |
| Other `cad_*` locomotion studies | Superseded rigid-foot physics; not valid speed evidence for the physical robot |
| `cad_inspection` | Original STEP extraction and mass estimates remain useful; original dynamics and link grouping are superseded |
| Remaining provisional studies | Earlier demonstration robot; not the final CAD robot |

Historical files retain their original values and hashes for reproducibility. Their presence is not an endorsement of fixed feet or unlimited rotation. Never combine an old gait trace with the corrected bracket-limited model and label it a new result.
