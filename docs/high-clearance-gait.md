# Higher-clearance trial

Select **Four-leg high clearance (+20 mm lift, slower)** after updating the Deck
application, then use **Upload & select** to send it to the Pi. Stop walking
before switching. No default gait or calibration is changed.

This variant derives from the outward-v2 four-leg-fast gait. It keeps the stance
targets, stride, diagonal timing and arm positions. During recovery it adds a
smooth 20 mm peak upward displacement of the ankle pin, using the same positive
knee IK branch. Cycle frequency is 80% of the original; the robot's saved speed
scale still applies. The original gait remains available.

Tests check unchanged stance targets and fore/aft keyframe coordinates, the lift
envelope, gait loading and electrical range over 1,000 samples. These are
kinematic checks, not measurements of actual sole clearance or a dynamic balance
validation. Servo lag and the passive foot's angle can still cause catching.

If the pinned foot folds on contact, higher pin clearance may help but does not
control the hinge. A small centered mass below the pin can bias the hanging sole
toward level, at the cost of motor load and swing inertia. Toe-heavy ballast can
make catching worse. A light return spring/elastic or a suitable hinge stop may
be more effective; neither is included in the current model or verified here.

Rebuild the JSON with `python scripts/build_high_clearance_gait.py`.
