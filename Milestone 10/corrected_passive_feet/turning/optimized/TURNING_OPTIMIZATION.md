# Turning optimization and evidence

Start with `artifacts/cad_turn_optimization/report/REPORT.md`, or the identical `turning/optimized/REPORT.md` in each current milestone folder. The appendix includes videos, frame sequences, motor plots, centroid paths, learning curves and full comparison data. All reported performance is simulated.

## What was optimized

ME193 has no hip-abduction joint. The search changes the fore–aft sweep of the inside legs while preserving the crawl's lift order. A negative inside-sweep ratio makes those legs push in the opposite direction, rather than reversing their entire timing. All four feet remain passive and all four pads retain the nominal grippy contact model.

For each direction, two independently seeded runs use 12 random-search evaluations followed by 12 adaptive hill-climbing evaluations. Frequency, stroke, lift, duty factor, inside sweep, rear stroke, body weight transfer, stance height and arm tuck vary. The initial baseline is additional: 96 optimizer evaluations plus four baselines. Rejected inverse-kinematics proposals are logged separately. The forward optimization study is unchanged.

The score rewards signed unwrapped yaw rate and penalizes net translation. Candidates must turn the requested way, remain upright, retain active-joint clearance and lift all four feet according to the measured mesh-clearance/contact-force test. The independent audit reconstructs the random proposals, rejections, hill updates and scores from the saved records.

## Long validation and limitations

Both seed winners in each direction are replayed for 60 seconds, excluding five seconds of settling. The score-selected left turn reaches about 1.537 degrees/s and stays within 6.4 cm of its initial centroid. The selected right turn reaches about 1.639 degrees/s but moves about 60 cm; the alternative right turn reaches 1.546 degrees/s with about 22 cm excursion. Retain that tradeoff when choosing a motion for a path.

The report retains both candidates, baseline results, separate 30-second videos and pad-friction sensitivity tests. Read their individual pass/fail outcomes. Small excursion does not establish physical in-place turning, and total centroid path length includes gait oscillation. The sampled exact-solid CAD audit is separate from the dynamics model and is not continuous swept-volume or manufacturing-tolerance certification.

These files are research trajectories baked for the forward sampler. They are **not installed as controller turn commands**: applying the current left/right sampler would transform them again. Runtime integration needs explicit directional dispatch, checked entry and exit poses, joystick-blend validation and hardware calibration. Open-loop gait cycles are not degrees. The fast forward choices continue to block turning.

## Reproduce

Use the project Python environment with MuJoCo and the simulation dependencies. From the repository root:

```text
python scripts/optimize_turning.py --direction left --seed 19381 --out artifacts/cad_turn_optimization/left_seed19381
python scripts/optimize_turning.py --direction left --seed 19382 --out artifacts/cad_turn_optimization/left_seed19382
python scripts/optimize_turning.py --direction right --seed 19381 --out artifacts/cad_turn_optimization/right_seed19381
python scripts/optimize_turning.py --direction right --seed 19382 --out artifacts/cad_turn_optimization/right_seed19382
python scripts/validate_turning.py --direction left
python scripts/validate_turning.py --direction right
```

Existing completed studies are verified and reused. For a fresh experiment, choose new output folders; preserve the archived source files and model hashes. Exact numerical reproduction depends on simulator and numerical-library versions. Packaging requires completed validation in both directions; `scripts/report_turn_optimization.py` updates both milestone manifests without replacing forward-gait evidence.
