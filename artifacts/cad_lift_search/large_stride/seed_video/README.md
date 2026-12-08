# Simulation-only movie: CAD interference discovered

This movie accurately reproduces the 30-second MuJoCo trial, but a subsequent exact-CAD audit found upper/lower leg interference that the simplified collision model omitted. It is diagnostic history, not the final physically clearance-qualified gait or a hardware recommendation. Do not use its 7.1 cm/s result as the final milestone headline.

The corrected search must enforce the actual knee clearance and separately verify its selected trajectory. See `docs/motion-limit-audit.md` and the current final model/selection before choosing presentation evidence.
