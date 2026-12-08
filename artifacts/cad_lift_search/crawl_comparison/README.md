# Matched existing-crawl comparison

All runs use the same6V motor envelope, v3 CAD model, all-foot assumed friction0.8,3mm minimum initial sole clearance, and5s settling. Only arm posture, software target-rate cap and the four explicitly recorded small balance variants change. Original published gait and original trial traces are preserved.

Best qualified60s case: **extended arms,5rad/s target cap; COM4.735788cm/s**. Matched extended cap3 reference:4.688201cm/s. Improvement:1.015%. This is a deterministic matched experiment, not a statistically established hardware gain.

Tucked-arm cases were faster by raw COM speed but failed long directional limits. Four bounded±2/±4% left-joint trajectory scalings, anchored at phase0, also failed60s qualification. They are rejected results, not recommended gaits. All cases fail the true-lift contract; these remain crawl/propulsion comparisons.

The3/4/5rad/s values limit target changes; they do not replace the physical6V torque-speed envelope. The static inertia plot uses the actual crawl phase0 leg pose, so its absolute moments differ from the separate representative-lift-posture geometry figure. COM shifts are body-frame changes; plotted inertia axes are not principal axes.

|60s case|COM(cm/s)|Final yaw(deg)|Lateral(m)|Qualified|
|---|---:|---:|---:|---|
|left 102|5.356008|-14.055|-0.6828|False|
|left 104|5.715302|-19.306|-0.8155|False|
|left 96|4.433136|-10.668|-0.6063|False|
|left 98|4.730984|-10.036|-0.6012|False|
|extended cap 3|4.688201|-0.603|-0.3135|True|
|extended cap 5|4.735788|-1.480|-0.3267|True|
|tucked cap 4|5.022108|-11.321|-0.6109|False|
|tucked cap 5|5.017292|-9.952|-0.5921|False|

No gait is published by these scripts. Qualification combines positive signed COM and phase-base progress, uprightness, endpoint≤15deg/max≤20deg heading, lateral≤max(.02m,.2forward), active-joint margin≥.02rad, and no inverted feet. True-lift qualification is reported separately.
