# Left/right turning research

ME193 has two sagittal-plane joints per leg and a passive foot pin. It cannot independently place a foot sideways like a robot with a hip-abduction joint. Turning therefore needs asymmetric fore/aft propulsion and ground-contact rotation/slip; an in-place turn is not guaranteed by reversing one side's commands.

## Research and applicability

- Zhu et al. (2021) demonstrate spinning with a foot-contact model, center-of-mass planning and feedback. Their robot has 12 leg degrees of freedom, so its lateral foot-placement planner cannot be copied directly to ME193. The useful lessons are to model foot contact and verify body stability and translation drift during turns. [Paper and experiments](https://pmc.ncbi.nlm.nih.gov/articles/PMC8576540/).
- Molkov et al. (2026) examine speed-dependent steering asymmetries and sagittal stride adjustment. Their reduced mouse model excludes roll and pitch, so it is useful for ideas about support timing, not evidence that ME193 cannot tip. [Model assumptions and turning strategies](https://pmc.ncbi.nlm.nih.gov/articles/PMC13237494/).
- An independently documented eight-DOF servo quadruped uses differential stride, but reports that excessive steering authority during backward walking caused slip and reversed its yaw response. This is project-level evidence, not a specification for ME193; it reinforces the need to test both directions instead of assuming perfect left/right symmetry. [Eight-DOF project results](https://zerun.wang/quadruped-robot/).

## ME193 experiment

`scripts/research_turning.py` compares twelve fixed-command cases: the slow crawl, straighter trot and fastest trot; left and right; and two steering methods. The first exactly reproduces the current controller's pure-turn command by reversing the inside legs' traversal of the sampled trajectory. The second generates a forward arc with half-length inside strides while retaining lift and cadence. An interpolation check verifies that the first method matches the actual shared command sampler.

Each case uses the unchanged v4 geometry, passive feet, grippy pads and nominal 6 V motor envelope. Trials last 20 seconds, with five seconds settling and the same 3 mm initial sole clearance. Reports retain signed unwrapped yaw, degrees per second, measured body tilt, actual foot lift, falls and active-joint margins. Positive yaw is a requested left turn; negative yaw is a requested right turn. Direction and stability are separate requirements.

These are research comparisons, not another optimizer learning curve or commissioned turning programs. Their experimental trajectories do not enter the current release's gait library. Because the fast-gait turns failed, the published fast choices now explicitly disable manual and scripted turning, with a Drive status message. A rejected manual turn clears motion inputs and holds servo targets without disabling torque. Exact-solid CAD review, longer validation, entry transitions and real heading feedback would be required before treating a promising case as a reliable turn command. Path-script counts remain gait cycles, not calibrated degrees.

All twelve trials are complete. The slower crawl's half-length inside-stride arcs turned left and right at approximately +0.439 and -0.351 degrees/s, passing the numeric stability and measured foot-lift checks. These are gentle, slow arcs, not verified in-place turns. Both fast trot variants failed the stability gates with both tested steering methods. See [the full results](../artifacts/cad_turning_research/RESULTS.md) and [comparison figure](../artifacts/cad_turning_research/turning_comparison.png). A dedicated slow turning gait is the appropriate next optimization target; simply mirroring a fast forward gait is not sufficient.

## Follow-up optimization

The dedicated-turn optimization proposed above is now complete as a separate study: 96 optimizer evaluations plus four baselines, with two seeds per direction. Its selected 60-second trials reached 1.537 degrees/s left and 1.639 degrees/s right; a tighter right alternative reached 1.546 degrees/s. See [the follow-up study](turning-optimization.md) for videos, drift comparisons, CAD scope and sensitivity checks. These results do not qualify the fast forward gaits for turning or install new controller turn commands.

## Forward gait tipping question

The fastest forward candidate has maximum body tilt **3.1633 degrees** during the measured post-settling portion of its 60-second flat-ground trial, with no fall. Independent replay found maximum foot-sole tilt **34.7809 degrees**, no inverted feet and no passive actuator torque. The feet visibly rotate while the body stays comparatively level. This establishes observed behavior in that simulation, not a disturbance-recovery or physical tipping margin. Earlier wind/obstacle/damage experiments used the preceding 22.892 cm/s gait and must not be relabeled as robustness tests of the refined 24.451 cm/s winner.
