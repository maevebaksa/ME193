**Historical v3 diagnostic only:** subsequent exact CAD checks found active-knee interference in these trajectories. These replays explain the earlier simulator behavior but are not mechanically clearance-qualified robot performance. Current optimization uses v4 and must supply its own results.

# Gait-speed diagnosis

These are diagnostic replays/ablations, not optimization runs. Every replay must reproduce its source metrics before interpretation. No actuator, friction, control or mass assumption is changed by this script.

| Case | Stroke(m) | Frequency(Hz) | Duty | Nominal no-slip(cm/s) | Actual COM(cm/s) | Replay match |
|---|---:|---:|---:|---:|---:|---|
|fast_crawl|0.10122|0.5926|0.8596|6.9785|4.6882|True|
|gentle_lift|0.03063|0.3747|0.7781|1.4750|0.6223|True|
|large_step_short|0.09000|0.8000|0.7781|9.2527|7.1131|True|

The gentle lift command itself asks for much less travel per second. The nominal large-step/faster-cycle case provides a causal check that larger commanded stride/frequency can increase true-lift speed without changing motor physics. Its short trial is not a replacement for30/60-second qualification. Do not infer insufficient hardware torque from the slower search result alone.

Tracking error, torque saturation and slip coexist; percentages are diagnostics, not proof that changing a single actuator assumption would recover all lost speed. See the separate controlled actuator-sensitivity study for causal changes. Body weight shifting and unequal leg scaling mean nominal stroke*f/duty is not a strict whole-robot speed bound.

Per-case diagnosis.json contains actual FK stance displacements, contact-slip integrals, RMS joint/pin tracking errors, waveform lag and separate braking-demand clipping. Full actual world pin paths and raw/limited/measured joint traces are in CSV. Source files and exact replay comparisons are archived in each case.
