# CAD-constrained, genuinely lifting four-leg gait

The selected gait came from Supplementary hill climber, seed4, evaluation8; same candidate selected by the energy/impact-weighted comparison. It uses model `me193-cad-clearance-v4`, the unchanged nominal 6 V motor envelope, all four grippy pads (assumed sliding coefficient 0.8), and a 5 rad/s target slew ceiling. All eight leg motors move; both arm targets remain fixed at {'arm_l': -0.6, 'arm_r': -0.6} radians. Four feet remain passive.

| Trial | COM speed (cm/s) | Phase-aligned base (cm/s) | Max heading (deg) | Actual joint margin (rad) | Lift cycles per foot |
|---|---:|---:|---:|---:|---|
| 30 s | 24.589588 | 24.621132 | 5.1822 | 0.098585 | FL: 27/27, FR: 27/27, BL: 27/27, BR: 27/27 |
| 60 s | 24.450784 | 24.490362 | 10.0882 | 0.098585 | FL: 60/60, FR: 60/60, BL: 60/60, BR: 60/60 |

Speed calculation: 13.44744212 m / 54.998000 s = 0.244507839 m/s = 24.450784 cm/s. Lateral displacement is 1.296037 m; final heading is 9.8447 degrees.

The equal-budget optimizer comparison completed 216 physics trials across random search, hill climbing and CEM, three seeds each. Invalid IK proposals are logged separately (180). Shared warm-start screening is excluded from those budgets. The two-panel curve separates warm-started incumbent performance from newly evaluated proposals. Exact method/seed attribution and held-out results are preserved in final_selection.json.

The shared screen used 25 additional physics evaluations: one initial reference, twelve posture proposals and twelve family proposals. A predeclared late-improvement rule extended every optimizer run equally from twelve to twenty-four evaluations. The first twelve remain available as a separate comparison. Error bars show population standard deviation across three optimizer seeds, not physical uncertainty or confidence intervals.

| Separate stage | 60-second simulated COM speed (cm/s) |
|---|---:|
| Manual hand-coded baseline | 2.738240 |
| Equal-budget crawl optimization | 15.084823 |
| Separate trot CEM refinement | 22.489265 |
| Matched arm tuck | 22.892284 |
| Final fastest qualified candidate | 24.450784 |

After the locked method comparison, paired crawl/trot tests used the same taller stance and three matched frequencies. The winning trot family received its own twelve-evaluation CEM refinement, seed 19367, with a separate learning curve. A matched arm-pose test then changed only the two fixed arm targets. Finally, the supplementary eight-evaluation hill-climber runs compared speed-only and energy/impact-weighted objectives; both selected the same later candidate. These stages are not mixed into the 216-evaluation error-bar plot.

The extended-arm trot remains the straighter default: 22.489265 cm/s with maximum heading error 2.1301 degrees. The fastest tucked option has maximum heading error 10.0882 degrees. Both satisfy the predefined gates, but speed and straightness are separate considerations.

Tucking did not improve every gait. On the earlier crawl, the matched tuck caused an actual front-left knee-limit violation and insufficient front-left lift, so it was rejected. The final trot permits the tuck. Its total mass is unchanged; at fixed phase zero, the tuck shifts whole-robot COM about 10.03 mm backward and 16.65 mm upward. Full inertia tensors and exact arm-entry/cycle intersection checks are retained in the comparison folders.

Actual full-foot mesh clearance and ground forces establish the lifting claim: at least 2 mm clearance, under 0.1 N load, for at least 40 ms in at least 90% of complete cycles for every foot. The planned IK endpoint is the ankle pin; a planned lift alone would not establish this result. All-time sole orientation and active joint margins include settling.

This is the fastest long-qualified candidate among the tested candidates, not a global optimum or a measured hardware speed. The model uses estimated mass, friction and actuator properties. Measured CAD knee constraints prevent the upper/lower interference discovered in earlier v3 trajectories; the independent full-assembly CAD review is sampled and must be reported with its sampling limits. Earlier v3 speeds are historical simulation diagnostics and cannot be treated as physically executable references.

See STUDY_NOTES.md for algorithm details, manifest.json for bounds and source hashes, verification/ for complete 30/60 s traces, and the independent cad_validation directory for clearance and reproduction checks.
