# Historical rigid-foot gaits

These `me193-cad-v1` gaits were optimized with the feet rigidly attached. The real feet hinge freely, so these are no longer current robot programming. They remain unchanged for reproducibility.

Use `gaits/cad-passive` with `configs/robot-cad-passive.json`. The model IDs deliberately differ so a corrected controller rejects old rigid-foot downloads. Do not bypass this by renaming a gait's model ID.
