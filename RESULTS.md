# Results summary

Research question (spec §2): compared with a fixed threshold, does an uncertainty-adaptive
verification threshold accept more true loops without admitting more false ones, especially when
drift is high? Baseline V0 is ROVER with a fixed τ0 = 0.5. Adaptive variants: V1 (threshold
γ·d0·√L + τ_floor), V2 (γ·a·L^b + τ_floor, fitted drift model), V3 (Mahalanobis gate on the loop
residual), V2+V3. All parameters were fitted and tuned on validation data only and reported on
separate test data (Warehouse → Escalator for the image sequences; validation seeds → test seeds for
synthetic pose graphs). **Note on data types:** Escalator (FusionPortable) is a real recording; Warehouse
(CSE) is photorealistic simulation rendered in NVIDIA Isaac Sim, run through the same image pipeline. "Image
sequences" below means both; "synthetic" means the E6/E7 pose graphs. Every number below is in [LOG.md](LOG.md) with its command and raw output.

## Hypotheses

| | Hypothesis | Verdict | Evidence |
|---|---|---|---|
| H1 | At equal precision, adaptive variants reach higher recall (MR) than the fixed threshold | **Partly held.** Held on synthetic data at moderate drift (5 test seeds, every seed). On the real test sequence (Escalator) held for MR only at label tolerances ≥ 2 m / 30° (the tolerance is now chosen on a real validation sequence, building_day: 2 m / 45°, LOG M8.11) and failed at the tuned operating point: too loose when tuned on Warehouse (E2, E2b), and collapsed to ROVER's own operating point when tuned on building_day (E2c). Did not hold at the highest synthetic drift | E2, E2b, E2c, E6 |
| H2 | The advantage grows with drift and is small at low drift | **Not supported.** Small or zero at low drift, as predicted, but it does not grow with drift: the MR gap peaks at moderate drift and vanishes or reverses at the highest (E6, V2 − tuned V0: Sphere 0 / 0 / 0 / −10.2, Manhattan 0 / +1.8 / +15.2 / −1.6 points; E3 with 5 seeds, V2 − V0: 18.7, 15.4 ± 10.7, 28.5 ± 24.3, 18.6 ± 20.2 points, seed spread larger than the trend) | E3, E6 |
| H3 | The adaptive gate adds little runtime compared with the verification | **Held.** The threshold computation is below measurement noise (< 0.1 % of ROVER's verification); the path length it needs costs at most ~4 µs (bounded by V3's total time) | E5 |

## Main findings

1. **Normalising ROVER's score by the expected drift ranks loops better (Escalator, real).** On Escalator
   (980 true, 109 false candidates), maximum recall at precision 1 rises from 80.2 % (V0) to 98.5 % (V1)
   and 98.9 % (V2); AP 99.93 → 100.00 (E2). This holds only at label tolerances of ≥ 2 m and ≥ 30°: at
   1 m or 15° MR is 0.0–0.1 % for both V0 and V2, and the tolerance could not be chosen on validation
   data (Warehouse has no revisits; DEV20). Under added odometry noise V2 stays ahead (MR gap 11–49
   points over 4 noise levels with one seed; with 5 seeds V2 ≥ V0 in all 15 noisy runs, mean gap 15–29
   points), but the gap does not grow with the noise (E3, LOG M8.6).
2. **But the tuned operating point did not transfer from Warehouse to Escalator (negative).** Warehouse
   has no revisits and its wrong loops are all far off, so tuning γ on it gives a very loose threshold:
   on Escalator V1/V2 accept all 980 true loops and 108 of 109 false ones (precision 0.90), while V0 at
   τ0 = 0.5 accepts 201 true and 0 false. Adding drift (E3) and every ablation (E7: floor, growth model,
   p) left this unchanged. **Adding 600 injected false loops to the Warehouse validation set (E2b,
   LOG M8.7) did not fix it:** γ halves (V2 38.5 → 16.4), but V1/V2 still accept 107–108 of 109 Escalator
   false loops, and an equally tuned fixed threshold (τ 2.98) accepts 107. So the failure is a shift in
   drift scale between the validation and test sequences (Warehouse drift ~10× smaller), not only a lack
   of hard negatives. **Tuning on a real validation sequence with revisits (building_day, E2c, LOG
   M8.11) removes the false acceptances but gains nothing:** it contains wrong constraints that agree
   with equally wrong odometry (camera and odometry both miss motion just before a stairs/lift stall),
   which ROVER scores ≈ 0; the tuning rule then allows no loosening (γ = 0), and V1/V2 reproduce ROVER's
   201 true / 0 false on Escalator. Their ranking stays better (MR 98.5 / 97.9 vs 80.2).
3. **With validation data that contains realistic false loops, the adaptive threshold beats an equally
   tuned fixed one at moderate drift (synthetic).** E6 (Sphere2500, Manhattan3500, false loops that copy a
   real loop's offset, tuned on validation seeds, 5 test seeds): at k = 0.03 and 0.1 on Manhattan, V2
   keeps 94 % and 75 % of true loops against 83 % and 60 % for the tuned fixed threshold (higher in
   every test seed), with 0 and 0.4 false per 100 against 0 and 0.2; MR 100 / 90 against 98 / 75. On
   Sphere at k = 0.1, 100 % with 0 false against 100 % with 0.8 false. Tuned on the other graph, V1/V2
   gave fewer false positives than the tuned fixed threshold for k ≤ 0.1, but more at Manhattan
   k = 0.3 (1.4 vs 0.8 per 100).
4. **At the highest drift the advantage disappears.** Sphere k = 0.3: the tuned fixed threshold ranks
   better (MR 95.4 vs 85.2) and reaches the same recall, and with 90 % false candidates it also has
   fewer false positives (3.2 vs 5.4 per 900) and higher AP (98.9 vs 97.2); Manhattan k = 0.3: equal
   (≈ 40 % recall).
5. **V3 (Mahalanobis gate) failed throughout.** Its covariance comes from the drift model only; it
   rejects every true loop on Escalator (drift far above the Warehouse model), rejects most true loops at
   low synthetic drift (loop measurement noise exceeds the modelled drift; no measurement term), and
   admits up to 8.8 false per 100 at high synthetic drift. No confidence level p from 0.9 to 0.9999 works
   across drift levels (E7). V2+V3 inherits these failures. **Adding a loop-measurement noise term
   estimated on the validation seeds (LOG M8.8) fixes the low-drift failure** (recall at p = 0.99 from
   2–46 % to 97–98 %, still 0 false) and gives the best recall at Manhattan k = 0.1 (98 % at 0.4 false per
   100, V2 75 %), **but not the high-drift one** (Manhattan k = 0.3: still 8.8 false per 100). The real-data
   version (E2c, Σ_meas and drift from building_day) keeps 95 % of validation true loops but only 18 % on
   Escalator (177 true, 0 false): drift, not measurement noise, dominates there.
6. **The drift-growth model matters where the true growth is known** (E7). On the synthetic
   random-walk odometry (√L) the linear model is clearly worse than √L or the fitted power law. On the
   image sequences the evidence is weak: Warehouse (simulated) drift grows as L^0.76 (M4), not √L as the spec assumed,
   and the power law fits it best, yet on Escalator the linear model ranks slightly best (MR 99.1 vs
   98.9). Removing the threshold floor raises recall at moderate drift (with up to 0.2 more false per
   100) and lowers MR at the highest drift.
7. **End to end (E4), the verifiers made no measurable difference to trajectory error on Escalator.**
   Inside ORB-SLAM2 (after its own geometric check, D16), every loop that reached a verifier was a true
   revisit. With 5 runs per variant on the remote machine (LOG M8.5), the runs that apply loops (none,
   V1, V2: 4.31–4.35 m mean ATE on common frames) are worse than those that reject them (V0, V3, V2+V3:
   4.02–4.10 m), Mann–Whitney p = 1.6e-5 over 15 vs 15 runs. **On this sequence, closing true loops
   slightly worsens the trajectory** (about 0.28 m), so rejecting them costs nothing here. The error is
   dominated by escalator-ride drift and tracking loss, which loop closure does not fix.
8. **Runtime (E5).** ROVER's verification: median 157 ms per candidate (p90 893 ms, max 1.75 s; one core
   of a Xeon W-2275, graphs up to 4,734 keyframes). The adaptive threshold adds −0.05 to −0.08 ms
   (noise); the path length is computed for every variant, so it is not in that difference, but V3's
   whole cost, which includes it, is 4 µs.

## Limitations

- **One real test sequence with true loops** (Escalator). Validation: Warehouse robot1 (simulated, Isaac
  Sim, no revisits) and, from M8 on, building_day (real, revisits; ORB-SLAM2 is 14.7 % off in scale on it
  for an unknown reason, removed by one global factor, D18). The operating-point result rests on this single transfer. Hotel and
  Cross-floor were dropped (no public data, LOG V8, V9); WildScenes was left out (LOG M0).
- **Our odometry differs from ROVER's.** Stereo ORB-SLAM2 without IMU stalls on escalators (ATE 4.2 m);
  ROVER used VINS-Fusion. E1 is therefore not a reproduction of the paper's Table I (LOG M3.4); MR on
  Escalator also depends strongly on the label definition (0–80 % over the tolerance grid).
- **E4 has 5 runs per variant** (LOG M8.5; the first E4 had one), but with the verifier after
  ORB-SLAM2's own check no false loop reached it: E4 measures only the cost of rejecting true loops.
- **Synthetic data uses one odometry noise model** (random walk, E3/E6) and one false-loop model (D17);
  both graphs share them, which is why cross-graph transfer worked there and may not elsewhere.
- **Pose-graph optimisations that hit the 100-iteration cap count as rejections**; in E6 this affected
  12 % of candidates, almost all false loops. Re-run with 1,000 iterations, 94 % converge and no decision
  changes in the main setting; with 900 false loops one extra false loop is accepted by the tuned fixed
  threshold, V1 and V2 alike (LOG M8.2).
- **Noise-level units:** k is a per-axis standard deviation, so the translation drift norm grows as about
  k·√(3L); the Manhattan odometry noise is full 6-DoF although its ground truth is planar.
- **Timing (E5)** is from one machine and a native g++ 11.4 build (DEV19), not the Docker build used for E4.
- ROVER's temporal error metric (tATE) was not computed: the paper defines it only partly (error term
  e(·) not defined, LOG V13), and E4 shows no ATE difference to resolve over time.

## Figures

| Figure | Shows | Script |
|---|---|---|
| `results/m3/e1/fig_e1_escalator_pr.png` | E1: ROVER precision-recall on Escalator | `scripts/m3_plot_e1.py` |
| `results/m4/drift_warehouse/fig_drift_vs_path_length.png` | M4: drift vs path length, fitted models | `scripts/m4_plot_drift.py` |
| `results/m5/e2/fig_e2_escalator_pr.png` | E2: all variants on Escalator | `scripts/m5_plot_e2.py` |
| `results/m5/e3/fig_e3_noise.png` | E3: AP, MR and operating points vs added odometry noise | `scripts/m5_plot_e3.py` |
| `results/m7/e6/fig_e6.png` | E6: synthetic MR, operating-point recall, outlier sweep | `scripts/m7_plot_e6.py` |
| `results/m7/e7/fig_e7.png` | E7: floor, drift growth, p | `scripts/m7_plot_e7.py` |
| `results/m8/e3_seeds/fig_e3_seeds.png` | E3 with 5 noise seeds | `scripts/m8_plot_e3_seeds.py` |
| `results/m8/e4_repeat/fig_e4_repeat.png` | E4, 5 runs per variant on Escalator | `scripts/m8_plot_figs.py` |
| `results/m8/e2c/fig_e2c.png` | Escalator operating point and ranking of V2 by tuning source (E2, E2b, E2c) | `scripts/m8_plot_figs.py` |

Commands to regenerate each figure from scratch are in [README.md](README.md).
