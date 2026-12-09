# Passive-foot tipping research

The physical robot's foot self-levels when airborne, but rolls onto its toe under
load and catches. This study keeps the hinge and original robot software intact.
No robot connection, deployment or physical movement occurs.

The CAD mass-v5 model includes a 6 V torque-speed envelope, passive pin stops and
estimated hinge damping. Hardware-local angles are converted to CAD coordinates;
20 ms foot-space target slew and the saved 25% speed factor are represented. A
timed servo-reference hypothesis is used, not measured LX16 firmware behavior.

## What is and is not reproduced

The simulation can reproduce loaded edge tipping and loss of flat-sole contact.
It cannot reproduce the literal mechanical latch: adjacent bracket contact,
actual rubber ribs/thickness and manufacturing tolerances are absent. The mesh
contact uses a convex hull. Do not interpret sustained tilt as a proven jam.

Three contact hypotheses keep central sole friction the same:

- Full: high friction across the foot, including its edges.
- Sole: high friction on the flat underside only.
- Trimmed: high friction on the underside inset 4 mm from BOTH fore/aft ends.

The search uses high friction 1.8 and exposed material friction 0.25, both
unmeasured hypotheses. Four millimeters is not a recommended physical trim.
Contact-location friction is a simplified representation, not cut-pad CAD.

The published crawl conflicts with an older modeled knee limit. Conservative
CAD limits remain the search gate. A separately labeled electrical-limit
sensitivity permits evaluating that existing gait without silently asserting
mechanical clearance. Such results cannot qualify a selected candidate.

## Search and evidence

`scripts/start_foot_research.ps1` launches one hidden, below-normal-priority
worker with a six-hour search budget and maximum 2000 alternating seeded random
and hillclimber proposals. It varies stride, lift, stance height, outward reach,
duty factor, frequency and planned fore/aft body shift. It ranks loaded tipping,
body stability, tracking and torque reserve before speed. No passing candidate
means an explicit failed search, not permission to deploy the least-bad gait.

Results are checkpointed under `artifacts/foot_catch_research/overnight_v1`:
`run.log`, `progress.json`, per-trial metrics and candidate JSON. Final evidence
includes `complete.json`, learning curve, pad comparison chart and selected
candidate videos. A selected video can depict a FAILED candidate; read its
qualification. Holdouts vary friction, damping and an artificial leaning push.
New research figures are copied into separate `foot_catch_research` subfolders
of Milestones 9 and 10; earlier evidence is preserved.

Create an empty file named `STOP` inside the experiment folder to request a stop
after the current trial. The process does not prevent Windows sleep. The job
cannot continue while the computer is asleep or powered off. It does not install
an autostart service. Reports/rendering can take several minutes after search.
