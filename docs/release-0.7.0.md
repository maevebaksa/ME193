# Revised mass model and faster, tighter turns

The Milestone 9 and 10 downloads include a new `mass_and_turns_v5` appendix with updated videos, frame sequences, motor plots, learning curves, support diagnostics, mass figures, and the full revised URDF. Earlier v4 evidence remains separately labeled.

The nominal mass estimate is **2.534 kg**. The new model integrates printed walls, skins and infill using the confirmed 1.24 g/cm³ PLA density and 0.4 mm line width. It anchors the canopy to the user's approximate 350 g recollection and preserves separately accounted purchased assemblies. Missing small hardware and unknown print orientation remain explicit uncertainties; heavier scenarios are reported rather than treated as measurements.

The formal turning search comprises **192 optimizer physics evaluations**, with two seeds per direction, cross-entropy search and adaptive hill climbing. Sixteen warm observations, rejected IK proposals, longer validation and sensitivity trials are counted separately. An independent audit reconstructs random draws, generated commands, acceptance scores and optimizer states.

The selected left turn reaches **1.988°/s with 5.3 cm maximum excursion**, versus **1.642°/s and 6.7 cm** previously; a tighter alternative reaches **1.973°/s and 4.0 cm**. Right-turn choices trade speed against excursion: **2.624°/s and 6.5 cm**, the selected balanced **2.847°/s and 8.0 cm**, and **2.982°/s and 10.5 cm**, compared with the previous tight turn's **1.752°/s and 11.3 cm**. These are matched 60-second simulations.

The selected right turn passes **24/24** declared scenarios; the selected left passes **21/24**, failing drift under two stiff-contact settings and foot lifting under halved servo gains. The tighter left passes 18/24, tighter right 24/24, and faster right 22/24. All failures remain in the figures and data; faster nominal performance is not a blanket robustness claim. Bounded pushes and estimated sequential-bus timing are also recorded separately from the optimizer budget.

Unchanged forward commands re-evaluated on v5 achieve **24.582 cm/s** (fast) and **22.767 cm/s** (straighter). These are new-model measurements, not new forward optimization gains.

Four passive, CAD-limited foot hinges, CAD-derived knee limits and the estimated 6 V motor envelope remain in place. Real contact forces, foot lift, joint margins, unintended ground contact and dynamic support are checked. Brief COM excursions outside the loaded-foot support hull remain; no physical tipping guarantee or continuous-duty motor rating is established.

Turning trajectories remain **simulation research assets**, not automatically deployed hardware commands. The existing controller gait channel and physical calibration requirements remain explicit. These downloads provide presentation assets; personal title-page details, physical photos and discussion/portfolio posts are supplied by the student.

[Milestone 9 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%209/START_HERE.md) · [Milestone 10 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%2010/START_HERE.md)
