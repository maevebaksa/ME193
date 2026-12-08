# Optimized left and right turns

The Milestone 9 and 10 downloads now add a turning-optimization appendix with learning curves, two-seed error bars, baseline comparisons, videos, motor plots, centroid paths and friction sensitivity. The previous forward-gait evidence is preserved.

The new search uses 96 physics evaluations: 12 random proposals followed by 12 adaptive hill-climbing proposals, for two seeds in each direction. Four initial baselines and longer validation runs are counted separately. An independent audit reconstructs the proposals, rejections, scores and hill-climbing updates.

The nominal 60-second simulations achieved 1.537 degrees/s left and 1.639 degrees/s right, with all-foot lift and no falls. The left candidate stayed within 6.4 cm of its starting centroid. The fastest right candidate moved about 60 cm; a 1.546 degrees/s right alternative reduced that excursion to about 22 cm. These are simulated results under assumed pad friction, not calibrated physical turning commands.

These research trajectories are **not installed in the controller gait library**. They require explicit directional dispatch, entry-transition validation and hardware commissioning. The existing fast forward gaits still block turning. Read the appendix report for full CAD audit scope and friction-trial outcomes.

The verified forward choices remain 24.451 cm/s fastest and 22.489 cm/s straighter. Start the native Python dry-run app with `scripts/launch-cad-controller.cmd`.

[Milestone 9 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%209/START_HERE.md) · [Milestone 10 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%2010/START_HERE.md)
