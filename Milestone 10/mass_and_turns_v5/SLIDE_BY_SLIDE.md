# Milestone 10: v5 mass and turning appendix

Use this appendix for model **me193-cad-mass-v5**. Nominal mass is 2.534465 kg; canopy approximately 350 g is a user estimate, not a scale measurement. The earlier `corrected_passive_feet` folder remains unchanged and describes v4 mass assumptions.

## Open the presentation assets

| Motion | Movie | Frames | Motor plots |
|---|---|---|---|
| Forward Fast | [MP4](forward_videos/forward_fast/gait.mp4) | [Sequence](forward_videos/forward_fast/frame_sequence.png) | [Angles/speed/torque](forward_videos/forward_fast/motor_telemetry.png) |
| Forward Straight | [MP4](forward_videos/forward_straight/gait.mp4) | [Sequence](forward_videos/forward_straight/frame_sequence.png) | [Angles/speed/torque](forward_videos/forward_straight/motor_telemetry.png) |
| Left turn | [MP4](turns/left/video/gait.mp4) | [Sequence](turns/left/video/frame_sequence.png) | [Angles/speed/torque](turns/left/video/motor_telemetry.png) |
| Right turn | [MP4](turns/right/video/gait.mp4) | [Sequence](turns/right/video/frame_sequence.png) | [Angles/speed/torque](turns/right/video/motor_telemetry.png) |
| Left Tighter | [MP4](turn_alternatives/left_tighter/video/gait.mp4) | [Sequence](turn_alternatives/left_tighter/video/frame_sequence.png) | [Angles/speed/torque](turn_alternatives/left_tighter/video/motor_telemetry.png) |
| Right Tighter | [MP4](turn_alternatives/right_tighter/video/gait.mp4) | [Sequence](turn_alternatives/right_tighter/video/frame_sequence.png) | [Angles/speed/torque](turn_alternatives/right_tighter/video/motor_telemetry.png) |
| Right Faster | [MP4](turn_alternatives/right_faster/video/gait.mp4) | [Sequence](turn_alternatives/right_faster/video/frame_sequence.png) | [Angles/speed/torque](turn_alternatives/right_faster/video/motor_telemetry.png) |

The refreshed forward movies use unchanged gait commands on the new mass model. Use the fast forward video for the fastest forward-motion demonstration; compare the straighter option separately. A turn's world-forward COM speed is not its yaw rate.

## Build the slides

1. **Model and mass** — use `mass/mass_breakdown_v5.png`, `mass/mass_scenarios_v5.png` and the source audit in `docs/`. Explain known electronics quantities and unmeasured small hardware.
2. **Matched turning comparison** — use `report/matched_comparison.png` and `report/REPORT.md`. Compare each selected direction against its declared matched baseline. An absent selected direction means no accepted improvement, not a missing success.
3. **Learning process** — use study histories and learning curves in `studies/`. State the exact recorded seeds, budgets and stage ordering from manifests. Do not combine post-hoc validation or sensitivity trials into optimizer counts or invent error bars.
4. **Motion evidence** — `turns/<direction>/video/` contains actual movies and any rendered frames/motor/centroid plots; `nominal60/` contains sustained verification. Report yaw in deg/s and COM speed in both m/s and cm/s. These research trajectories are not calibrated hardware turn-angle commands.
5. **Support and robustness** — show `report/robustness_comparison.png` when available and actual support figures/traces alongside body tilt. Red bars are failures. Nonfoot support, lift, contact and excursion are separate checks; no blanket hardware robustness claim follows.
6. **Full URDF appendix** — `model/robot.urdf` plus all 29 `mass/urdf_slides/` snippets and highlights (15 links, 14 joints). New v5 inertias are in the XML. The reused highlights show unchanged geometry only.

Nominally qualified alternatives in `turn_alternatives/` are checked against their own declared matched baseline, just like the selected turns. Nominal qualification does not mean every engineering scenario passed:

- left: 21/24 scenarios pass; failed: contact_solref_004_dt002, contact_solref_004_dt001, servo_pd_half.
- right: 24/24 scenarios pass; failed: none.
- left_tighter: 18/24 scenarios pass; failed: foot_friction_05, contact_condim4, contact_condim6, pin_damping_fourfold, contact_solref_004_dt001, servo_pd_half.
- right_tighter: 24/24 scenarios pass; failed: none.
- right_faster: 22/24 scenarios pass; failed: added_hardware_150g, servo_pd_half.

Compare yaw rate and maximum excursion together; a faster turn can require more space. `demand_analysis/` provides sampled torque/speed/power when available; neither servo heat nor continuous-duty capability is validated. `serial_skew/` contains available sequential bus-timing sensitivity evidence, which is distinct from synchronized nominal simulations.

The compact robustness overview shows nominal, combined-heavy, added-hardware, stiffer-contact/1 ms, supply-sag and half-PD cases where measured. Use `report/robustness_full_<selection>.png` for each selection's complete landscape table of bars, and `report/comparison_data.json` for exact values and gate results. Turn-only yaw/excursion panels exclude long forward translations so drift differences remain readable.

When present, `phase_push_checks/` retains separate worst-support-phase push trials. These are additional checks, not extra cases in the fixed 24-scenario comparison and not optimizer iterations. Read each batch manifest for its exact gait and force timing; exploratory candidates may differ from the finalized selection.

`baseline_sensitivity/` contains explicitly tested subsets for the previous commands under the same changed assumptions. These subsets are not complete 24-case matrices; use matching case names and trial durations when comparing them with the new turns.

## Rubric mapping (assign final slide numbers after arranging your PowerPoint)

| Exact rubric wording | Points | Suggested appendix pages | Evidence / limits |
|---|---:|---|---|
| Mass/inertia properties included in URDF | 10 | V1 and V6–V34 | Full v5 model and per-link inertia excerpts |
| Contact/collision included in URDF | 10 | V6–V34 | Model collision geometry; sensitivity is separate |
| Joint limits included in URDF | 10 | V6–V34 | Active and passive joint excerpts |
| Other goals tried (e.g. jumping, turning) | 10 | V2–V5 | Actual turning attempts and accepted winners; simulation only |
| robot moving (frames + link to video) | 10 | V4 | Supplied actual movies/frames, if accepted winners exist |
| plots of motor speed/position/torques | 10 | V4 | Actual recorded motor plots and telemetry |
| Plotted motor angles/speed/torque as function of time. | 10 | V4 | Milestone 9 wording for the same evidence; do not double-count |
| Learning curve error bars show from multiple runs | 10 | V3 | Claim only where actual multi-seed histories support the displayed error bars |

This appendix does not supply personal title-page data, physical photos, discussion-board posts or portfolio links. No credit is claimed for those missing items. Review the original assignment's exact capitalization and rubric list when assembling the final deck.

## Sources

[Selection and provenance](final_selection.json), [mass audit](docs/mass-audit-2026-12-08.md), [component sources](docs/component-mass-sources.md), [sensitivity assumptions](docs/turn-sensitivity-models.md), [measurement report](report/REPORT.md), and [file hashes](source_manifest.json).

[Portable local-path index](portable_selection.json) locates the copied evidence without the original checkout. Original JSON proof records retain their repository-relative provenance paths. Scenario XML/profile files are preserved under `repository_models/` with the original relative mesh-directory layout, so their physical inputs remain available rather than only their numeric results.
