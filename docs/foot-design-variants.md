# Foot shape and hinge-stop sensitivity system

`scripts/foot_design_variants.py` modifies an in-memory MuJoCo model before
compilation. It does not change the robot, calibrated directions, installed CAD
or current gait study. Baseline `{}` leaves the XML byte-for-byte unchanged.

Variants accept `id`, `scale`, `mass_mode` and `hinge_offsets_deg`. Scale is
`[fore_aft, lateral, vertical]` in the foot's CAD body frame; each factor must be
between 0.5 and 2. The current presets cover shorter, longer, wider, short/wide,
constant-mass comparisons, hinge limits of ±15°, ±25°, ±35°, an asymmetric
−15°/+35° case and a short/wide foot combined with ±25° stops.

The code scales collision and visual meshes together. Center of mass and full
inertia tensor are transformed consistently under geometric scaling. With
`constant_density`, mass scales by volume; `constant_mass` isolates shape and
inertia effects at the original mass. Neither is a new slicer-derived estimate.

Hinge limits are fixed joint angles measured about CAD +Y, centered at the
sole-down orientation of one fixed reference leg pose supplied by the caller.
They intersect the original CAD stop interval and never expand it. They are not
world-angle clamps and do not actively hold the foot level. An asymmetric range
is a signed-CAD-angle experiment, not automatically an anatomical toe stop.

This is a research geometry system, **not printable replacement CAD**. Scaling
the mesh also scales its pin bore, housing and internal clearances; existing
adjacent-part collision limits do not prove compatibility after scaling. Actual
rubber geometry, catching lips, manufacturing tolerances and bracket latching
remain unmodeled. Any promising dimensions require a new mechanical CAD design
that preserves the real pin/bore and a clearance audit before fabrication.

Unit checks compile the changed MuJoCo meshes, verify their measured dimensions,
mass and positive inertia, and confirm that the hinge remains passive and limits
only tighten. Invalid or non-overlapping changes reject without partly modifying
the caller's XML tree.

Run `python scripts/test_foot_designs.py --out artifacts/foot_design_research/new_run --deadline 2026-12-09T08:00:00-05:00` to compare presets against the original fast gait, current crawl, and a captured gait-search checkpoint. The reference hinge pose is fixed from the original fast gait for every comparison. Use `--variants baseline shorter stop_25` for a subset or `--variant-file designs.json` for a JSON mapping of names to definitions. `--quick` is a smoke test and cannot qualify a design.

Results include per-case metrics/CSV, fixed stop intervals, mass changes, time
spent within one degree of the stops, and a summary chart. Candidate videos are
research evidence, not necessarily successful designs. Current crawl uses the
explicit electrical-limit sensitivity because of its CAD knee discrepancy;
these cases cannot qualify. Reports are copied to separate milestone research
folders. The background launcher uses above-normal priority. Create `STOP` in
the run folder to finish the current trial and stop early; otherwise it starts
no more trials after the supplied deadline. No existing gait study is restarted.
