# Matched v5 measurements

All values below are read from trial metrics. Existing v4 results use a different mass distribution.

| Trial | Signed yaw deg/s | COM cm/s | Max excursion m | Max tilt deg | Joint margin rad | All-foot lift | Nonfoot contact steps |
|---|---:|---:|---:|---:|---:|---|---:|
| baseline left | 1.6417090817735032 | 0.0062 | 0.0673 | 5.054 | 0.0889 | True | 0 |
| baseline right_tight | 1.7520601641309563 | 0.1290 | 0.1130 | 4.436 | 0.1132 | True | 0 |
| baseline right_fast | 1.5842255380334918 | 0.7501 | 0.5880 | 5.176 | 0.1239 | True | 0 |
| baseline forward_fast | N/A | 24.5822 | 13.6303 | 2.878 | 0.0986 | True | 0 |
| baseline forward_straight | N/A | 22.7674 | 12.5728 | 1.980 | 0.1209 | True | 0 |
| selected left | 1.9882548926093961 | -0.0252 | 0.0530 | 4.068 | 0.0994 | True | 0 |
| selected right | 2.847021892740299 | 0.0514 | 0.0802 | 2.896 | 0.1262 | True | 0 |
| alternative left_tighter | 1.9728376391618625 | -0.0219 | 0.0398 | 5.200 | 0.0989 | True | 0 |
| alternative right_tighter | 2.6239685406721733 | 0.0729 | 0.0652 | 4.911 | 0.1208 | True | 0 |
| alternative right_faster | 2.981606455250718 | 0.1231 | 0.1053 | 3.281 | 0.1462 | True | 0 |

## Scenario failures remain part of the evidence

- left: 21/24 scenarios pass; failed: contact_solref_004_dt002, contact_solref_004_dt001, servo_pd_half.
- right: 24/24 scenarios pass; failed: none.
- left_tighter: 18/24 scenarios pass; failed: foot_friction_05, contact_condim4, contact_condim6, pin_damping_fourfold, contact_solref_004_dt001, servo_pd_half.
- right_tighter: 24/24 scenarios pass; failed: none.
- right_faster: 22/24 scenarios pass; failed: added_hardware_150g, servo_pd_half.

Sensitivity scenarios are assumptions, not measured tolerances. A passing tilt gate alone does not establish support stability. Read support traces and nonfoot contact counts.

## Limitations

- All speeds are simulated. The nominal canopy is the user’s approximate 350 g recollection, not a scale measurement; unknown print orientation and small hardware remain uncertain.
- Every included candidate improves nominal 60 s yaw and maximum excursion over its same-model reference. The passed flag describes nominal qualification, not all scenarios or physical hardware.
- Read robustness_failed_cases for each candidate. Changed friction, pin/contact response or servo gains can cause lift or drift failures without a fall.
- Dynamic COM sometimes leaves the actual loaded-foot hull. No-fall tests, small tilt and bounded pushes do not prove that the real robot cannot tip.
- The estimated 6 V torque-speed envelope and servo gains are not measured identification. Recorded mechanical torque/work does not establish electrical consumption, temperature or continuous-duty capability.
- Serial-skew checks estimate eight sequential UART commands, excluding measured USB/OS/firmware latency and internal servo interpolation.
- CAD verification samples discrete arm entry and commanded/actual poses; it is not a continuous swept-volume or manufactured-tolerance guarantee.
- Formal 192 optimizer calls exclude 16 warm observations, 33 rejected IK proposals, longer validation and scenario tests. Reused observations count once.
- Existing forward commands were re-evaluated on v5; the resulting speed change is not a new forward-optimizer gain. Older v4 measurements remain explicitly separate.
- Research turn trajectories are not automatically installed as calibrated physical turn-angle commands. Personal slide details, real photos and external video posts remain student-supplied.
