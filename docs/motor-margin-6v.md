# 6 V actuator margin audit — 2026-12-08

The published fast gaits are simulation performance results, not hardware-qualified trajectories with a demonstrated motor safety factor. The nominal model includes a torque-speed limit, but this does not establish spare torque or accurate tracking of the requested motion.

The model uses the older LX-16A manual's 15 kgf cm (1.4709975 N m) and 0.18 s per 60 degrees (5.8177642 rad/s) at 6 V. Source: https://images-na.ssl-images-amazon.com/images/I/91DLnW8nTnL.pdf . The current manufacturer table gives a different 17 kgf cm at 6 V; do not combine revisions or treat either stall rating as continuous duty.

Estimated symmetric envelope: `available torque = 1.4709975 * max(0, 1 - abs(speed)/5.8177642)`. This provides approximately 0.97 N m at 2 rad/s, 0.71 N m at 3 rad/s, 0.46 N m at 4 rad/s, and 0.21 N m at 5 rad/s. It is an engineering approximation rather than a measured servo curve; real internal control, braking, current limits, temperature and supply sag need identification.

## What was checked

`scripts/audit_motor_margin.py` replays the four published nominal v5 gaits for 60 seconds each, with 5 seconds settling, the original 50 Hz control updates, 5 rad/s target slew limit and 2 ms physics steps. It observes every physics step without modifying the runner, motor parameters or gait. The observer reads the held command, position, velocity, delivered actuator force and unclipped affine PD demand after `mj_forward`.

The enforced limit is based on the preceding physics step's velocity. The report therefore distinguishes demand exceeding that held limit from demand exceeding the freshly calculated current-speed envelope. Both are post-step diagnostics, not exact integration-stage records.

## Interpretation

| Gait | Motor with highest envelope exceedance | Post-settle samples exceeding estimated envelope | Largest tracking error across all motors |
|---|---|---:|---:|
| Left turn | Front-left knee | 17.09% | 13.13 degrees |
| Right turn | Front-right knee | 15.01% | 13.10 degrees |
| Fast forward | Back-right knee | 29.59% | 15.03 degrees |
| Straighter forward | Back-right knee | 37.42% | 17.12 degrees |

Each replay exactly reproduced its recorded speed, maximum heading error and fall flag. The `yaw_rate_deg_s` comparison is null/unavailable in both records and is not a validated measurement. Source hashes were collected after the run; they identify the source files, not a pre/post mutation guard. No source/model/gait changes were made during these replays.

`stall torque / peak delivered torque` is approximately 1.00 for all four gaits. This is **not a validated load factor of safety**: delivered torque is clipped by construction. The relevant load ratio would compare available torque at operating speed against torque required to achieve a specified trajectory/contact solution. Raw PD demand is controller-dependent feedback effort, not that inverse-dynamics load calculation.

Saturation plus tracking error shows that the model cannot execute the held commands exactly. A servo can saturate and still move; saturation is not itself proof of a locked rotor. Conversely, a completed, non-falling simulation does not establish a comfortable torque margin or sustainable motor temperature.

The audit evaluates demand at achieved speed. It does not infer a physically meaningful desired acceleration by differentiating discontinuous held position commands. No claim is made that torque at the requested trajectory speed has been independently proven adequate.

The next hardware-oriented optimization must explicitly constrain motor effort, sustained saturation and tracking error, accepting lower speed if needed. A candidate design target such as 1.5 times torque headroom must be evaluated against a validated speed-dependent capacity and trajectory load; it cannot be certified from clipped output torque. Bench identification of loaded speed, current/temperature, supply voltage and position tracking is still needed before a hardware safety factor can be established.

See `../artifacts/motor_margin_v5/summary.json` for all ten motors, exact sample counts, original/replay comparisons and source hashes. Published milestone release files remain unchanged; this audit qualifies their interpretation.
