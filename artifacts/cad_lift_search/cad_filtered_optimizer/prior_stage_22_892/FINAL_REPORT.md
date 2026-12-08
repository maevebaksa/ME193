# CAD-constrained, genuinely lifting four-leg gait

The selected gait came from Matched post-optimizer arm-pose comparison; all eight leg command traces unchanged. It uses model `me193-cad-clearance-v4`, the unchanged nominal 6 V motor envelope, all four grippy pads (assumed sliding coefficient 0.8), and a 5 rad/s target slew ceiling. All eight leg motors move; both arm targets remain fixed at {'arm_l': -0.6, 'arm_r': -0.6} radians. Four feet remain passive.

| Trial | COM speed(cm/s) | Phase-aligned base(cm/s) | Max heading(deg) | Actual joint margin(rad) | Lift cycles per foot |
|---|---:|---:|---:|---:|---|
| 30s | 23.095562 | 23.122446 | 6.4765 | 0.098696 | FL: 28/28, FR: 28/28, BL: 28/28, BR: 28/28 |
| 60s | 22.892284 | 22.934017 | 13.3330 | 0.098696 | FL: 61/61, FR: 61/61, BL: 61/61, BR: 61/61 |

Speed calculation: 12.59029839m / 54.998000s = 0.228922841m/s = 22.892284cm/s. Lateral displacement is 1.538535m; final heading is 12.9719degrees.

The equal-budget optimizer comparison completed 216 physics trials across random search, hill climbing and CEM, three seeds each. Invalid IK proposals are logged separately (180). Shared warm-start screening is excluded from those budgets. The two-panel curve separates warm-started incumbent performance from newly evaluated proposals. Exact method/seed attribution and held-out results are preserved in final_selection.json.

Actual full-foot mesh clearance and ground forces establish the lifting claim: at least 2 mm clearance, under 0.1 N load, for at least 40 ms in at least 90% of complete cycles for every foot. The planned IK endpoint is the ankle pin; a planned lift alone would not establish this result. All-time sole orientation and active joint margins include settling.

This is the fastest long-qualified candidate among the tested candidates, not a global optimum or a measured hardware speed. The model uses estimated mass, friction and actuator properties. Measured CAD knee constraints prevent the upper/lower interference discovered in earlier v3 trajectories; the independent full-assembly CAD review is sampled and must be reported with its sampling limits. Earlier v3 speeds are historical simulation diagnostics and cannot be treated as physically executable references.

See STUDY_NOTES.md for algorithm details, manifest.json for bounds and source hashes, verification/ for complete 30/60 s traces, and the independent cad_validation directory for clearance and reproduction checks.
