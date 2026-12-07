> **Superseded unrestricted-hinge model.** These v2 gaits allowed inverted rear feet. Current programming is in `gaits/cad-bracket`, with its matching robot configuration.

# Corrected four-leg gait

`four-leg-fast.json` uses model `me193-cad-passive-v2`. All eight leg motors cycle; the two arm targets remain fixed. Four foot hinges have no servos and receive no IDs or motor commands.

The tested fast gait needs grippy pads on **all four feet**, including contact edges. With slippery rear pads, the same gait turns sharply and fails forward-motion checks. Friction coefficients are estimates, not measured pad specifications.

The 60-second simulated result is 2.510 cm/s centroid speed; the 30-second video reports its own 2.463 cm/s result. These are separate measured windows. See `artifacts/cad_quadruped_passive/FINAL_REPORT.md` for exact conditions and certification. Hardware calibration remains required.
