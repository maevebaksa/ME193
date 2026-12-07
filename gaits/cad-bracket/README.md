# CAD bracket-limited four-leg crawl

Use this gait with `configs/robot-cad-bracket.json`, model `me193-cad-bracket-v3`. Eight leg motors cycle, two arm targets stay fixed, and four feet rotate passively within limits measured from actual CAD bracket interference. The feet have no servo IDs.

The verified gait declares a **3 rad/s target slew**. The runtime uses this declared rate and rejects uploads above its configured ceiling; a higher local ceiling does not silently change the gait. The simulator retains the confirmed 6 V motor torque-speed envelope. Startup/home uses the same initial leg targets over three seconds.

All four foot contacts use estimated grippy friction 0.8. Nominal sustained simulated centroid speed is **4.679 cm/s**, with soles facing down throughout. This is mostly a contact-sliding crawl, not a demonstrated lift-clear walk. Foot orientation, contact loads, long-run metrics and uncertainty tests are in the current Milestone folders. Hardware calibration and measured contact properties remain outstanding.

Older v1 rigid-foot and v2 unrestricted-hinge gaits are incompatible. Do not change their model IDs to bypass the model check.
