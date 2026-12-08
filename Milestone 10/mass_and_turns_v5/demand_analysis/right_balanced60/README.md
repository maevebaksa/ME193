# Recorded actuator demand

Post-settle torque/speed samples from `artifacts/cad_turn_v2/studies/right_strict/additional_validation/proposal_0040_60s`. See summary.json for per-joint RMS, peaks, near-stall fractions and mechanical power.

- Approximately 50 Hz saved telemetry can miss sub-sample torque/speed peaks and saturation.
- RMS torque is a mechanical demand descriptor, not a validated continuous servo rating.
- Near-stall fraction is relative to catalog stall torque, not the speed-dependent envelope.
- No current, efficiency, temperature, battery sag or thermal endurance is inferred.
- Signed torque-times-speed includes braking; absolute work is not electrical energy.

Model work integrates actuator_force × actuator_velocity at physics steps. CSV reconstruction multiplies saved generalized actuator torque × joint qvel at approximately50Hz; MuJoCo post-step velocity staging and decimation differ. Both are post-settle, with small endpoint differences. Treat the physics-step model work as the reference; sampled work is not an exact energy audit.
