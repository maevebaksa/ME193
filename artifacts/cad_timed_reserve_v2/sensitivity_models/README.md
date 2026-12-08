# Isolated numerical sensitivity

`timestep_001/robot.xml` changes the canonical v5 timestep from2 ms to1 ms. Its compiler points to the unchanged canonical STL directory using a relative path. `profile.json` is an exact byte copy of the nominal profile. The physical model ID is retained; the distinct XML hash and this directory identify a numerical sensitivity, never a nominal optimizer trial.

`manifest.json` records source and variant hashes, the two XML changes, compiled mass2.534465424 kg, and exact equality checks for masses, inertias, joint ranges, actuator gains, and geometry/friction arrays. No canonical model or old runner was changed.

Run the frozen timed runner with this model path only after selecting a nominal candidate. Preserve its exact gait,20 ms command interval, timed-reference hypothesis,6 V envelope, gains, duration and settling time. Report1 ms and2 ms results side by side; do not relabel a passing sensitivity as the original nominal result.

Sequential bus arrival and0.24° command quantization are **not modeled in the frozen timed runner**. Nominal timings remain simultaneous ideal20 ms updates. The separate hardware timing audit documents that omission. Those effects need an independently versioned interface model and measured command ordering/calibration offsets; adding them during optimization would invalidate frozen-source comparability.
