# Why the first lifting gait was slow

**Extended-arm leg optimization:** increasing stride and cycle rate, then changing stance and support coordination, produced a lifting trot at **22.4893 cm/s over 60 seconds** under the unchanged nominal 6 V motor model. The rounded hand-coded v4 baseline achieved 2.7382 cm/s. The formal 216-evaluation random/hill/CEM comparison produced a 15.0848 cm/s crawl; a separate taller-stance trot comparison and twelve-evaluation CEM refinement produced the faster candidate. These are distinct search stages, not one pooled learning curve. The final full-assembly CAD review and assignment package provide the qualification evidence.

**Final supplementary refinement:** after the matched tuck reached 22.8923 cm/s, the supplementary hill climbs selected a **24.4508 cm/s** candidate. It uses 138.97 mm stroke, 1.1046 Hz and duty factor 0.5694. This last gain came from changing gait timing and stroke within the same actuator limits; it did not require increasing frequency or simulated torque. The actual 50 Hz target replay retains 24.3309 cm/s. The nominal winning gait is still subject to estimated contact and motor dynamics, not a physical speed guarantee.

At the winning crawl's lower stance, switching to trot violated the CAD knee envelope before simulation. Moving the stance to -0.21 m made the trot feasible. That geometric rejection was not evidence of a motor-speed limit. A 50 Hz command replay of the faster trot achieved 22.1192 cm/s while retaining measured foot lift and joint margins. See [controller timing](controller-timing.md), the [current study](../artifacts/cad_lift_search/cad_filtered_optimizer/STUDY_NOTES.md), and `artifacts/cad_speed_diagnosis/v4_final` for the exact baseline/final replay comparison.

The following early-model experiments are retained as diagnostic history. Their absolute speeds must not replace v4 results.

The read-only v4 extended-arm trot replay reproduces 22.4893 cm/s exactly. Its commanded stance-speed reference is 26.2520 cm/s. The rear knees exceed the estimated available torque demand on about 31.4% and 35.2% of measured physics steps, and their targets are affected by the 5 rad/s slew limit on about 17.7% of steps. Loaded contact slip magnitudes average about 4.0, 4.0, 5.1 and 6.0 cm/s for FL/FR/BL/BR. These measurements identify tracking and stance contact as remaining losses; they do not prove that raising one limit would recover all the difference. This comparison is for the extended-arm leg winner, before the separate matched tuck comparison.

**Subsequent CAD finding:** the 90 mm / 0.8 Hz trajectory passes numerical MuJoCo qualification but has actual upper/lower leg interference in the exact CAD assembly. Detailed self-contact was absent from that model. Its 7.1 cm/s result is now diagnostic history, not a physically clearance-qualified final gait. The search is being restarted with CAD-derived knee restrictions and revised stance placement; archived numerical results remain unchanged.

The first verified lifting gait was a useful stable seed, not a speed limit for the robot. Its 30.63 mm stroke, 0.3747 Hz frequency and 0.778 duty factor imply a reference stance speed of only 1.475 cm/s (`stroke × frequency / duty`). Its measured 60-second centroid speed was 0.622 cm/s. It did not engage the 3 rad/s target-rate limiter; simply raising that limiter could not accelerate its unchanged trajectory.

The existing joint bounds accept planned strokes up to 120 mm at that stance. Those bounds therefore did not require the search to stay near 30 mm. Increasing the seed to a 90 mm stroke and 0.8 Hz, using a 5 rad/s target cap, produced **7.113 cm/s with all four feet lifting** in a 24-second nominal-model screen. Its reference stance speed is 9.253 cm/s. This short screening result requires separate long verification before publication as the final gait. See the new optimizer's final selection for the eventual qualified result.

These reference speeds describe commanded pin sweeps, not universal physical speed limits. Actual motion also depends on support coordination, servo tracking, body movement and contact slip. `docs/motion-limit-audit.md` distinguishes command limits, geometric assumptions and physical motor estimates.

## Diagnostic experiments are separate from optimization

`scripts/diagnose_actuator_assumptions.py` runs 18 fixed-command trials: three gait families under six actuator-response assumptions. They do not constitute a random-search, hill-climber or CEM learning curve. Their purpose is to test possible explanations for low speed. The nominal MJCF and runtime are unchanged; every altered scenario has a distinct diagnostic model ID and cannot be mistaken for a controller gait.

The 90 mm / 0.8 Hz family produced these matched 24-second results:

| Model assumption | COM speed (cm/s) | Interpretation |
|---|---:|---|
| Nominal conservative 6 V model | 7.113 | The improvement exists without stronger motors |
| Double position-response gain | 4.735 | Increasing gain did not improve this trajectory |
| Half velocity-response gain | 1.600 | Fell; not an acceptable gait |
| Alternate published 6 V stall torque | 7.224 | Small sensitivity, not evidence that this robot has that revision |
| Current-limited braking estimate | 7.138 | Small sensitivity for this gait |
| Unrealistically strong/fast actuators | 9.250 | Diagnostic only; nearly recovers the reference stance speed |

This experiment supports a concrete conclusion: the first large speed improvement came from stride and timing. It does **not** establish that the hardware can reproduce any simulated speed, or that motor response is irrelevant at more demanding trajectories. At 120 mm / 1.2 Hz the requested peak joint rate is about 9.2 rad/s, above the nominal 6 V no-load estimate; a larger software cap does not make that trajectory physically trackable.

The nominal model uses the older manual's 15 kg·cm and 0.18 s/60° at 6 V. Published revisions disagree: the current Hiwonder table lists 17 kg·cm at 6 V, while the cited newer manual gives its speed only at 7.4 V. The alternate-torque test changes only stall torque to 1.6671 N·m and retains the nominal speed estimate; it is an explicit sensitivity assumption, not a claimed measured specification for one confirmed revision. Sources: [older LX16A manual](https://images-na.ssl-images-amazon.com/images/I/91DLnW8nTnL.pdf), [Hiwonder product specifications](https://www.hiwonder.com/products/lx-16a), [newer Hiwonder manual](https://cdn.robotshop.com/rbm/a5e9ab51-86bc-497b-adac-003de3088fb7/9/92896585-5e83-4c7c-a663-650b81e5978b/67e9729b_lx-16a-serial-bus-servo-user-manual.pdf).

The nominal symmetric torque envelope also reduces braking torque with absolute speed. A separate diagnostic permits braking up to the same stall-current torque while retaining the motoring torque-speed slope. Four-quadrant motor control distinguishes these operating directions, but LX16A firmware braking behavior has not been measured here. That experiment is therefore kept separate from nominal optimization. See [maxon's explanation of driving and braking quadrants](https://www.maxongroup.com/en-in/knowledge-and-support/blog/id-1-q-vs-4-q-controllers-172804).

## Reproduction

Run `python scripts/diagnose_actuator_assumptions.py`, then `python scripts/plot_actuator_sensitivity.py`. If source hashes have changed, use `--out artifacts/new_actuator_study` on both commands; the script refuses to relabel cached trials with different source inputs. It recreates variant mesh copies from the tracked nominal meshes. Variant XML/profile files, frozen gait commands, raw traces, hashes and results are in `artifacts/cad_speed_diagnosis/actuator_sensitivity`; duplicate mesh copies are intentionally excluded from Git. The crawl input is the archived earlier crawl, not whichever gait later becomes the controller default.

Position gain and velocity gain describe assumed internal servo response, not parameters that this software has demonstrated it can program into an LX16A. The unrealistic diagnostic uses 10 N·m and 50 rad/s and must never be presented as hardware performance. No motor voltage, torque setting or physical servo was changed by these experiments.
