REAR-FOOT ORIENTATION UNDER REVIEW: The rear feet appear inverted in the v2 video. The 2.510 cm/s figure is an existing simulation measurement, not a validated prediction for the physical robot. Presentation recommendations are provisional until the foot geometry/orientation is checked and any corrected model receives new long-duration verification. Original v2 telemetry and videos are preserved; do not relabel them as corrected-orientation results.

# Milestone 10: corrected model

Model **me193-cad-passive-v2**, four-leg propulsion, eight cycling leg actuators, two fixed arm targets, four freely rotating passive foot-pin joints. No rigid-foot performance claims are reused.

Start with [SLIDE_BY_SLIDE.md](SLIDE_BY_SLIDE.md). The selected finalist has measured whole-body centroid speed **0.0251008m/s = 2.51008cm/s** over a 60s trial excluding 5s settling. [Calculation](SPEED_CALCULATION.txt). Movie and frame sequence are in [selected_movie](selected_movie).

Fill your own title details: Printable Robotics ME193, Fall Semester, Assignment 10, Full name(s), Student ID(s), actual Date/Time Submitted, Grace hours(before/used or gained/after), robot title. Physical photos and publication URLs/screenshots are yours to add.

Keep the model folder intact; all mesh paths resolve locally. Passive joints are continuous with zero commanded torque, zero spring stiffness/friction loss,0.001Nm·s/rad assumed damping. Hardware interference/stops and pin friction are unmeasured. [Model assumptions](MODEL_ASSUMPTIONS.md).

Suggested layout:16:9, titles28–32pt, body18–22pt, one font family, aligned images. Full XML snippets may need continuation slides; never omit the base-link code to fit.
