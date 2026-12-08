# Extra support-phase pushes

These are additional fixed-command checks, separate from each 24-case sensitivity matrix and the 192 optimizer calls. Each folder contains an unforced 30-second reference and four world-horizontal pushes (±X, ±Y): 2 N for 0.2 s, applied as a wrench equivalent to a point 8 cm above the base COM. They are bounded engineering disturbances, not measurements of real impacts or a tipping threshold.

- `left`: proposal0023 (the tighter left alternative), pulse starts at 23.342 s.
- `right`: proposal0040 (balanced right), pulse starts at 13.362 s.

Start times were selected from the corresponding unforced 60-second support traces: the minimum finite COM support margin between 5 and 29.5 s, restricted to ground vertical load at least half the nominal robot weight. This gives an actual recorded weak-support phase within the 30-second replay. The left sample margin was −0.169698 m; the right sample margin was −0.059996 m. Saved traces are approximately 50 Hz, so these are sampled extrema, not exact continuous-time minima.

Read each `summary.json` for completion and every pass/failure. A negative quasi-static COM margin during motion is not itself a fall, and successful recovery from these pushes does not certify real-world stability.
