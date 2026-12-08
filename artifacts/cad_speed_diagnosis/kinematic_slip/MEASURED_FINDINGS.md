**Historical v3 diagnostic only:** subsequent exact CAD checks found active-knee interference in these trajectories. These replays explain the earlier simulator behavior but are not mechanically clearance-qualified robot performance. Current optimization uses v4 and must supply its own results.

# Measured speed-loss diagnostics

These three exact replays are diagnostic comparisons, not optimizer evaluations. All source speed, displacement, heading and work values reproduce exactly. The 24-second large-step case is a screening result, not a long-verification claim.

| Case | Total / settle (s) | COM (cm/s) | Nominal stroke × frequency / duty (cm/s) | Loaded foot slip range (cm/s) | Pin tracking RMS range (mm) |
|---|---:|---:|---:|---:|---:|
| fast_crawl | 60.0 / 5 | 4.6882 | 6.9785 | 8.86–11.02 | 14.21–30.32 |
| gentle_lift | 60 / 5 | 0.6223 | 1.4750 | 0.51–1.28 | 7.05–12.59 |
| large_step_short | 24 / 4 | 7.1131 | 9.2527 | 2.28–3.27 | 14.02–18.56 |

The gentle gait requests only 1.475 cm/s nominal stance travel. Larger stride and higher frequency raise that command to 9.253 cm/s, and measured progress rises from 0.622 to 7.113 cm/s with unchanged nominal 6 V motor physics. This is evidence that the previous search range was too conservative, not evidence that more motor torque is required.

The gentle gait never hits the target-rate limiter. The large-step case differs from its limited target on roughly 2% of front-knee steps; the crawl is limited more often. Raising a cap alone therefore cannot explain the gentle gait’s low speed.

The faster lifting case still has tracking error, rear-knee torque saturation and contact slip. Their percentages are descriptive, not estimates of recoverable speed. Consult the separate actuator-sensitivity ablations before assigning causality to torque or gain changes.

Slip is the force-weighted tangential speed of foot material at actual ground contact points, from point Jacobians, sampled at 100 Hz. These speeds can exceed robot speed when a loaded foot scrubs back and forth. Integrated slip distances in diagnosis.json must not be compared directly across unequal trial durations; the table uses loaded-time averages.

FK pin positions agree with MuJoCo pin sites within 9.1e-13 m. The pin trajectory figure covers two complete cycles after two warm-up cycles. Each world trace has its own initial x subtracted; world height is absolute. The pin is above the passive sole, so pin height does not certify foot lift. Actual sole-mesh clearance and unloading qualification are separate metrics.

Waveform lag in diagnosis.json is correlation lag over ±0.5 seconds, not an isolated servo response delay. Model friction remains 0.8 on all feet. These simulations do not establish hardware performance.
