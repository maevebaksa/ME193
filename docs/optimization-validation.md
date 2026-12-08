# Independent optimization audit

This audit checks `scripts/optimize_cad_clear_lift.py` and the saved records under `artifacts/cad_lift_search/cad_filtered_optimizer`. It does not rerun or modify the ongoing search. The reproducible checker is `artifacts/cad_validation/audit_optimizer.py`; its latest machine-readable snapshot is `optimizer_audit.json` in the same directory.

## Algorithms and accounting

The three methods are genuine optimizer implementations, separate from the preliminary parameter grid:

- Random search draws uniformly from the declared parameter box, retrying geometrically invalid proposals.
- Hill climbing proposes Gaussian perturbations around its incumbent and retains improvements.
- CEM samples batches of six, refits its mean and standard deviation from the top three entries of the batch plus incumbent, and applies a minimum distribution width. This is an explicitly elitist CEM variant.

For all three seeds of all three methods, the independent checker reconstructs every RNG draw, invalid-proposal skip, incumbent update, CEM distribution update, saved RNG state and best-so-far history exactly. It also independently evaluates physical qualification gates from the saved metrics and confirms qualified scores equal signed COM speed. Invalid IK records contain error explanations and no invented physics metrics. Geometrically valid but physically unqualified trials still consume the physics budget.

The preliminary cost is **25 physics evaluations**: one initial warm-start trial, twelve posture trials and twelve family trials. The best screen is the common incumbent at iteration zero. These evaluations are separate from the optimizer comparison, not attributed repeatedly as discoveries by every method.

Every run completed the initial twelve-evaluation budget, giving **108 comparable optimizer physics evaluations**. The prescribed extension rule then activated: global incumbent speed rose from 0.13245678 m/s after iteration 9 to 0.14098126 m/s after iteration 12, exceeding the predeclared 1% threshold. The extended study is now complete: **216 optimizer physics evaluations, exactly 24 per method/seed**, plus **180 logged invalid geometric proposals**. All proposals, RNG states, algorithm updates and histories were independently reconstructed. Including the separate 25-run screen gives 241 physics evaluations before long holdouts and supplementary checks.

Equal budget means equal valid physics-trial counts, not identical simulated seconds or wall-clock time. Each trial uses at least twelve seconds of motion rounded to whole nominal cycles, plus settling, so its duration varies with frequency. Final30/60-second trials are separate verification costs and should not be added to the optimizer's learning-curve iteration count.

## Learning curves and claims

The main curve is the mean and **population standard deviation** (`ddof=0`) of the best qualified incumbent across three seeds. Iteration zero is the shared screen winner. An additional plot independently shows the best newly evaluated qualifying proposal, without giving each method credit for discovering the warm start. Flat incumbent curves are truthful when no new proposal beats the shared screen.

Checkpoint histories are reconstructed exactly; independently derived per-method means and standard deviations are retained in the audit JSON. Final full-budget and first-twelve-evaluation counts, best-new-proposal values and summary histories all match the reconstructed records. The plots were regenerated after completion and visually inspected: legends, titles, warm-start distinction and error bars are legible. Earlier stale snapshots and character-encoding labels were corrected. Random search's incumbent remains at the common screen winner, while its separate new-proposal curve shows the actual lower values it discovered.

This evidence supports reporting random search, hill climbing, a third optimization method and multi-run error bars for the assignment. It does not establish global optimality, hardware speed or unearned rubric items such as portfolio publication. Short-window optimizer scores must be distinguished from independently reproduced long-test speeds and exact-CAD clearance checks.

Model provenance uses two explicitly different hash conventions: the study manifest hashes raw XML bytes, while runner metrics hash decoded XML text after universal newline normalization. The checker verifies both against the same model file; Windows CRLF normalization explains their different digest strings. Profile hashes use raw bytes and match directly.

## Separate taller-stance trot refinement

The final trot family is a separate post-hoc experiment, not part of the 216-trial, three-seed comparison. The taller-stance study ran six paired crawl/trot trials followed by twelve one-seed CEM physics evaluations (seed 19367; no invalid proposals). An independent reconstruction reproduced every draw, batch update, history and selected trajectory. It used batches of six with the best three plus the incumbent, and its short-window best improved from 20.1401 to 22.6028 cm/s. See `artifacts/cad_validation/trot_refinement_audit.json`. Raw evaluation files retain generic paired-comparison attribution; the canonical summary correctly identifies the CEM iterations. The paired patterns deliberately have different duty factors and phase schedules. Neither this one-seed refinement nor the later matched arm comparison belongs in the formal multi-seed error bars.
