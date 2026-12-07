# Corrected passive-foot four-leg result

> **Superseded orientation model.** Independent replay confirmed the rear feet invert during settling because this version omits bracket interference. These speed figures describe that v2 simulation only. The user confirmed that the physical bracket prevents a full flip; CAD-derived interference and new orientation-qualified trials are required before using this result for the physical robot.

Model: me193-cad-passive-v2; all eight leg motors cycle, both arm motors fixed. Four foot hinges are passive and unactuated. All-foot friction0.8 is exploratory and requires grippy rear pads. User confirmed pad edges are covered.

| Trial | COM cm/s | Phase base cm/s | Final yaw deg | Max yaw deg | Lateral m | Min joint margin rad |
|---|---:|---:|---:|---:|---:|---:|
| 30s | 2.4633 | 2.5025 | 9.060 | 9.171 | 0.0453 | 0.06883 |
| 60s | 2.5101 | 2.5211 | 8.355 | 13.216 | 0.1922 | 0.06805 |

Speed is whole-robot COM displacement over the measured interval after settling; phase-base speed is a separate complete-cycle metric. No falls and all stated directional/joint-margin gates pass. This is the fastest verified candidate in these bounded trials, not a global optimum or hardware speed claim. Pin-center IK does not control sole angle. Numerical passive hinge damping and contact coefficients remain unmeasured.

Reproduction, full gait, source parameters and exact metrics are in final_selection.json and finalist.json. The annotated30second movie is finalist_video/gait.mp4, with frame_sequence.png and individual frames. Random/hill/CEM curves cover equal3seedÃ—8evaluation budgets; local refinement24trials is separate and should not be combined into those equal-budget curves.

## Existing-pad comparison

The same final gait with front sliding friction0.8 and rear0.1 gives COM0.7583cm/s but final yaw-159.26degrees and lateral-0.74337m at60seconds. It fails forward-direction qualification despite remaining upright. See existing_pads_60s; a failure movie is saved separately. The fast four-leg result requires grippy rear pads. The baseline crawl also fails current-pad direction gates at30/60seconds. These experiments do not establish measured hardware friction.

Three small current-pad baseline balance corrections (left-stroke0.85,0.90,0.95) also failed the30second lateral gate by1.4–4.0mm. No current-pad forward variant was qualified or published from these checks.
