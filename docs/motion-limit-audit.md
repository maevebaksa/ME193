# Motion-limit audit

This audit changes no nominal model, calibration or gait. It separates software assumptions from demonstrated restrictions on the initial gentle lifting gait (30.6 mm / 0.3747 Hz). Numerical evidence is in `artifacts/cad_validation/motion_limit_audit.json`.

## Initial gentle lifting gait (30.6 mm / 0.3747 Hz)

The initial gentle lifting trajectory requests at most **1.673 rad/s** of joint-target change. Reconstructing ten complete cycles at the simulator's 2 ms interval produces **zero target-limiter clips at its declared 3 rad/s**. Raising that cap alone cannot change this trajectory. The portable maximum of 5 rad/s is a software bound, not a measured motor capability.

Keeping the initial gentle gait's stance, phases, frequency, lift height and weight-transfer offsets, strokes of **40, 60, 80, 100 and 120 mm** all pass the existing CAD IK and configured joint margins. The initial gentle stroke is about 30.6 mm. Thus substantially larger planned steps can be tested without widening any joint limit. Passing this planning check does not establish collision clearance, actual lift, stability or forward speed.

The independent 60-second replay has a minimum active-joint margin of **0.253 rad** and zero active-stop constraint steps. The initial gentle gait is not relying on or reaching an active stop. These findings support trying larger trajectories under existing bounds before changing the model's joint ranges.

## Active travel is assumed, not reconstructed from CAD

`me193/cad/build.py` assigns hip ±0.8 rad, knee ±1.0 rad and arm ±0.7 rad. Each profile marks these as `assumed_conservative_about_CAD_pose_not_hardware_verified`. These correspond to total hip travel 91.7°, knee travel 114.6° and arm travel 80.2°. Unlike the four passive foot-pin stops, active-joint bounds were not obtained by solid-interference scans.

The driver's 0–240° servo-angle range does not establish ±120° about the robot's CAD pose. The installed horn zero and direction are unknown until calibration. Hardware mapping is `zero_deg + direction * degrees(q)`; allowable travel must satisfy that electrical range as well as mechanical clearance, cabling and manufactured tolerances. A range can fit within 240° total yet still be invalid for a particular installed zero.

Before a wider simulation-only profile is interpreted as physically feasible, check exact STEP solids for upper-link/chassis, lower-link/upper-link, servo-body/horn/bracket and adjacent-leg interference. Scan a coupled hip/knee grid and the actual proposed trajectory, not each joint independently at neutral: collision-free ranges depend on the other joint. Include the passive foot's allowed angular envelope, gripper-arm configuration and sampled initial transition. Refine first interference boundaries and distinguish intended mating surfaces from unintended overlap. CAD can establish ideal-geometry clearance; it cannot determine electrical horn zero, wiring clearance, tolerance or safe hardware travel. Wider experiments should use an explicitly separate model identity and remain incompatible with the current calibrated hardware configuration.

## Torque-speed model restriction

The runner uses the profile's estimated 6 V stall torque of 1.4709975 Nm and no-load speed of 5.8177642 rad/s in the symmetric envelope

`abs(torque) <= stall * max(0, 1 - abs(velocity) / no_load_speed)`.

This reduces both driving and braking torque identically and allows zero actuator torque at or above the no-load speed. It is explicitly an estimate, not an identified LX-16A controller or continuous thermal model. Actual braking behavior is not established by a no-load speed/stall-torque pair; changing the rule would be a model sensitivity study, not a verified hardware improvement.

In 50 Hz post-settling telemetry, the left rear knee is within 2% of this estimated envelope in **16.18%** of samples; the right rear knee in **5.38%**. Samples both braking and near the envelope account for **11.20%** and **5.05%**, respectively. Other joints have no samples that close to the envelope. This makes rear-knee braking a concrete place to investigate model sensitivity and tracking error. These are sampled diagnostics rather than exact continuous saturation percentages, and the envelope update and saved telemetry occur at slightly different integration stages.

At 5 rad/s the same formula permits only about 0.207 Nm, so increasing target rate toward the estimated no-load speed does not preserve full torque. The independently observed peak joint velocity of the initial gentle lifting gait is 2.291 rad/s at the left rear knee. Larger steps and greater cycle frequency change loading and tracking; their benefit must be measured with the same torque model, actual-contact lift gate and matched long-duration verification.

## Faster, larger-step target audit

The subsequent 90 mm / 0.8 Hz trajectory requests a peak **5.073 rad/s**. Reconstructing the exact 2 ms target limiter over ten cycles and measuring after the first two cycles shows that cap 5 clips at least one leg in 4.0% of samples, but its largest target-angle distortion is only **0.000896 rad**. The 5 rad/s cap has very little geometric effect on this candidate. This does not itself quantify a dynamic speed change.

The same geometric family at 120 mm / 1.2 Hz requests **9.199 rad/s**, substantially above the model's estimated 6 V no-load speed. Its target limiter materially reshapes recovery:

| Target cap | Samples with any leg clipping | Maximum target distortion |
|---|---:|---:|
| 5 rad/s | 84.34% | 0.18448 rad |
| 5.8178 rad/s | 74.41% | 0.13264 rad |
| 8 rad/s | 19.68% | 0.02621 rad |

These are target-only diagnostics: no production cap, model torque, motor speed or calibration was changed. Removing the software limiter would not make a 9.199 rad/s trajectory physically trackable under the existing torque-speed assumption. Recovery timing, duty factor and stroke/frequency must be considered together. Evidence and reproducible analysis: `artifacts/cad_validation/fast_target_slew_audit.json` and `audit_fast_slew.py`.

The subsequent actuator sensitivity study concerns the faster 90 mm / 0.8 Hz family: its alternate braking model changes short-trial speed by only about +0.36%, and a 13% higher stall-torque assumption by about +1.56%. The gentle gait's rear-knee braking diagnostics therefore do not establish the principal bottleneck for the faster family. See `docs/speed-bottlenecks.md` for the matched studies.
