# Actual foot-lift evidence

Status: qualifies under the simulation lift contract.

Each of four feet must have minimum signed clearance of all collision-mesh vertices >=2mm AND contact normal force<0.1N continuously for>=40ms in>=90% of complete gait cycles. Episodes crossing cycle boundaries are credited once by midpoint; a leg held in the air is not credited repeatedly.

The50Hz CSV/plot illustrates motion; it cannot independently resolve every40ms event. Qualification uses the physics-step episode records in metrics.json. Planned pin lift and unloaded contact alone are insufficient. This is simulation evidence, not hardware verification.

| Leg | Cycles with qualifying lift | Complete cycles | Fraction | Longest airborne episode(s) |
|---|---:|---:|---:|---:|
| FL | 60 | 60 | 1.000 | 0.2360 |
| FR | 60 | 60 | 1.000 | 0.2540 |
| RL | 60 | 60 | 1.000 | 0.2220 |
| RR | 60 | 60 | 1.000 | 0.2320 |
