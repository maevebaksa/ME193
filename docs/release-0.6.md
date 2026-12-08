# Corrected CAD walking and assignment assets

Download **ME193-Milestone-9.zip** and **ME193-Milestone-10.zip** below. Each contains a slide-by-slide guide, videos, frame sequences, figures, measured speed calculations, full URDF with highlighted link/joint images, and a rubric checklist. You supply the PowerPoint, personal details, physical photos and posting evidence.

The current MuJoCo model includes four passive pinned feet, CAD-derived foot stops and active-knee clearance limits. Earlier v3 results omitted knee interference and remain historical.

The fastest qualified simulated candidate reaches **24.451 cm/s (0.24451 m/s)** in a 60-second trial with settling excluded. The controller defaults to a straighter **22.489 cm/s** extended-arm trot; the faster tucked-arm variant and slow hand-coded baseline are separate choices. All four feet lift during swing. These are model results, not measured hardware speeds.

The evidence separates 216 formal random/hill-climber/CEM evaluations across three seeds, a 12-evaluation single-seed trot refinement, and two eight-evaluation supplementary optimizations. Screening, matched arm comparisons and long verification are counted separately. Failed obstacle/damaged-motor cases are retained honestly.

Twelve additional turning-research trials showed that the fast forward gaits do not support the existing pivot commands. Their turn commands are now blocked and labeled in the UI. Slow crawl arcs are promising research results, not commissioned turn programs. The milestone appendices include the comparison and failures.

For the native Python app, use `scripts/launch-cad-controller.cmd` or the CAD-specific command in the README. It starts a dry-run robot; `--setup` practices motor identification and ID rewriting. The Pi and controller share model-checked data-only gait updates. New profiles remain uncalibrated until hardware commissioning.

[Project and setup instructions](https://github.com/maevebaksa/ME193#readme) · [Milestone 9 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%209/START_HERE.md) · [Milestone 10 guide](https://github.com/maevebaksa/ME193/blob/main/Milestone%2010/START_HERE.md)
