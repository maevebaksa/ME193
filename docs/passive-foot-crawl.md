# Passive-foot crawl trial

Keep the existing pinned feet. This gait is intended to reduce toe catches by
separating recovery into vertical lift, horizontal transfer, and vertical lower.
It is a physical-test candidate, not a proven cure for hinge inversion.

After **Update application** on the Deck, stop motion, choose **Passive-foot
crawl - lift, step, lower**, and use **Upload & select**. Support the body during
the initial transition and first trial. The original gaits remain available;
no defaults, servo directions, offsets or hardware are changed.

- 50 mm stride, 35 mm commanded ankle-pin lift.
- One scheduled swing leg at a time, with all-four-stance intervals between.
- Constant, equal robot-relative rearward speed for every stance foot.
- Positive-knee local-outward convention; identical symmetric leg geometry.
- Peak interpolated target joint speed capped at 2.5 rad/s before the saved
  speed scale. At 25%, the full cycle takes about 18.1 seconds and the peak
  target rate is 0.625 rad/s. Each leg steps once per full cycle.
- Straight travel only. This does not add a turning gait.

Tests cover phase overlap, foot path, electrical range, generated bundle,
and two cycles through the actual dry-run runtime from Stand. Matching runtime
targets does not demonstrate actual servo tracking, ground contact or balance.
The free foot can still tilt: this gait has no hinge-angle/contact feedback and
does not actively move the body's center of mass over each support triangle.
The ankle pin being lifted does not guarantee the entire foot clears the floor.

Observe whether the foot reaches the floor flat and whether it rolls onto its
toe before or after taking weight. That distinguishes recovery catching from
loaded stance tipping for the next gait revision. Do not increase speed while
the foot is folding onto its edge.

Rebuild with `python scripts/build_passive_foot_crawl.py`.
