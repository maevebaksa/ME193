# Controller timing and simulation

The Pi runtime schedules trajectory targets at a nominal 50 Hz. Each live gait/manual-arm packet requests a 20 ms move, matching that interval. The scheduler includes serial I/O time in the deadline rather than sleeping another 20 ms after I/O. If a deadline is missed it skips missed slots instead of sending a burst of stale commands. Explicit startup/home poses retain their requested three-second duration.

`tests/test_runtime_timing.py` checks packet durations, deadlines, overrun behavior and disarming after a bus failure. These are hardware-free integration tests. No physical servo was moved during this work.

The nominal optimization updates targets at the 2 ms MuJoCo physics interval. `scripts/check_control_timing.py` freezes a selected gait and replays the same model with targets held between 20 ms updates. The rate limiter also uses the 20 ms interval. Model forces, friction and gait commands are unchanged. The script archives both runner versions and hashes, and writes its results to a separate diagnostic folder; these trials are not optimizer evaluations.

For the formal hill-climber winner, the 60-second nominal result was approximately 15.085 cm/s; the 50 Hz replay achieved **15.030 cm/s**, retaining the measured four-foot lift qualification, no fall and an active-joint margin above 0.085 rad. Evidence: `artifacts/cad_speed_diagnosis/control_timing/hill2_high_60s`. This comparison suggests that ideal 50 Hz target timing is not a major speed bottleneck for that candidate.

This is a timing sensitivity check, not measured hardware performance. Serial jitter, actual servo firmware response, available bus current and physical friction remain unmeasured. The milestone package includes a timing comparison for the final selected gait when provided to its builder with `--control-timing`.

The final faster trot comparisons also passed: the extended-arm version achieved **22.1192 cm/s** at 50 Hz versus **22.4893 cm/s** nominal, while the tucked-arm version achieved **22.6903 cm/s** versus **22.8923 cm/s** nominal. Both retained measured foot lift, no fall and the required joint margins. Their records are `control_timing/tall_trot_60s` and `control_timing/tucked_trot_60s` under `artifacts/cad_speed_diagnosis`. The tucked variant has more heading drift; its small speed gain does not make it the straighter controller choice.

The subsequent supplementary hill-climber winner reached **24.3309 cm/s** at 50 Hz versus **24.4508 cm/s** nominal, a reduction of about 0.49%. Its 60-second replay retained measured all-foot lift, no fall, maximum heading excursion 8.31 degrees and minimum joint margin 0.0986 rad. This final timing record is `artifacts/cad_speed_diagnosis/control_timing/refined_tucked_trot_60s`.
