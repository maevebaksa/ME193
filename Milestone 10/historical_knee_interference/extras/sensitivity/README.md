# Assumption sensitivity, not parameter tuning for a faster headline

The selected gait and its target slew are fixed in all trials. Only one uncertain quantity changes per scenario. All trials retain the confirmed 6 V motor torque-speed envelope and CAD-derived passive stops. Colors show the same directional/clearance/orientation qualification as the nominal trial; speed alone does not establish robustness.

Friction is an unmeasured material assumption. Pin damping is an unmeasured passive-joint assumption. PLA mass bounds come from each component's existing print-estimate range; battery, motors, boards and TPE masses stay fixed. Each altered link's COM and inertia are recomputed from the component masses, not merely changed in a caption. Variant profiles/XML explicitly record the changes; their copied manifest is the nominal source component record.

These are deterministic one-factor tests, not statistical confidence intervals or an exhaustive combination of all uncertainties. Faster results under a favorable assumption do not replace the nominal optimized speed. Real pad friction, pin resistance and part weights still need measurement.
