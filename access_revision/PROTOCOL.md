# IEEE Access revision: experiment protocol (frozen before any run)

Frozen: 14 Dec 2026, before any E0–E2 result was generated or seen.

## Code baseline

- Repository commit: `01c4828d9ef017e19d27bc64a320a23825201a8e`
- `sim/core.py` sha256 `48f72499dfe20e7ffda01ca19bfb5e101155e9903a80e89ea86454f67ff24530`
- `sim/runner.py` sha256 `54b6230fb9c38bf752d22ce79a99de683256867f781bd0f7006cf3e89a659206`
- `core.py` and `runner.py` are **not modified**. All variants are runtime patches in `access_revision/harness.py`:
  - **Twist mode:** which twist the leader packet carries (A below).
  - **Formation scale:** the default `s` of `core.formation` (S3).
  - **Gains and margins:** `Cfg` fields for the filter, and `apf_correction` defaults.
  - **Instrumentation:** a wrapper around `control_step` that only reads the state.

## Common settings

### A. Twist carried in the leader packet
- **`realized`:** the archived behaviour. The packet carries the leader's motor-lagged twist (`uact`).
- **`commanded`:** the firmware behaviour. The packet carries the leader's last commanded twist, i.e. the command sent to physics on the previous control step, after clipping.
- **Primary mode for every new result: `commanded`**, because it matches `SwarmAgent.h`. `realized` is run only in S1, to link back to the archived numbers.
- **Known approximation:** the commanded twist lags the packet's pose by one control step (50 ms), because the simulator broadcasts before it computes control.

### B. Instrumentation
Per mission, counting only after the 3 s settle time, the same window as RMSE:
- mean packet age E[τ] over alive followers;
- RMS of the leader's realized turn rate;
- planned path length;
- ground-truth slot RMSE split into *near-obstacle* steps (that follower's smallest range reading < 0.40 m) and other steps.

Ground-truth error for this split is taken before physics within each step. The headline metrics from `runner.run` are unchanged.

### C. Statistics
- **Prediction gain**, as in the paper: 1 − mean over formations of median(RMSE_CT), divided by the same for ZOH.
- **Gain CI:** paired bootstrap over missions within each formation, 4000 draws.
- **Bootstrap seeds:** 3101 (E2) and 3102 (E1).
- **Pairing:** methods share the mission seed, so mission *i* has the same obstacles and noise streams for every method.

## E0: twist content (part of S1)

- **Question:** how much does the commanded-twist packet change the CT-vs-ZOH ground-truth gain?
- **Cells reported:** bias 0.25° and 0.5°, p = 0.6.
- **Rule:** if the commanded-mode gain is less than two thirds of the realized-mode gain in either cell, every headline prediction number is taken from commanded-mode runs.

## E2: prediction slices

All slices use radius 0.12 m, no unmapped obstacles, linear slip U(0.99, 1), 100 missions per formation per cell, and mission seed **2101**. Methods are ZOH and CT; S1 also runs CA.

| Slice | Formations | Bias σ_b (°) | Loss p | Burst L | Other | Modes |
|---|---|---|---|---|---|---|
| S1 | triangle, Y | 0, 0.25, 0.5, 1, 2, 4 | 0, 0.2, 0.4, 0.6 | 4 | default mapped obstacles | commanded **and** realized |
| S2 | triangle, Y | 0.25 | 0.2, 0.4, 0.6 | 1, 4, 8, 12 | default mapped obstacles | commanded |
| S3 | triangle only | 0.25, 1, 2 | 0.6 | 4 | spacing s ∈ {0.25, 0.5, 1.0} m; `n_obs = 0` (open arena) to isolate extent | commanded |

### Rule under test (definitions fixed now)

**ρ = S / H**, using measured per-cell averages:
- **S** = (v_c + q̄·ω_rms)·E[τ]
  - v_c = 0.2 m/s (leader cruise speed);
  - q̄ = mean follower slot-offset norm (triangle 0.912 m, Y 1.095 m, scaled by s/0.5 in S3);
  - ω_rms = measured RMS of the leader's turn rate;
  - E[τ] = measured mean packet age.
- **H** = √2·σ_b·(D̄/2 + q̄), with σ_b in radians and D̄ the measured mean path length.
- **σ_b = 0:** ρ = +∞ (ranked highest).

**Primary test:** Spearman correlation between ρ and the CT gain over all commanded-mode cells (S1 ∪ S2 ∪ S3, triangle and Y pooled per cell as in C).

**PASS** if both hold:
- (a) Spearman ≥ 0.70;
- (b) at least 80% of cells with ρ > 1 have a gain CI whose lower bound is > 0.

**AMBIGUOUS** if Spearman is in [0.50, 0.70). Then at most one extra slice may be added.

**FAIL** otherwise.

**Secondary (descriptive):** Spearman of each single factor (−σ_b, p, E[τ]) against the gain, compared with ρ.

## E1: obstacle-response comparison

**Common settings:**
- Radius 0.142 m, p = 0.2, L = 4, nominal error model, CT prediction, commanded-twist mode.
- Conditions: triangle and Y × 1, 2, 3 unmapped obstacles (6 conditions).

**Tuning:** mission seed **1101**, 100 missions per condition, 12 settings per method, both with the shared recovery layer.
- **APF + recovery:** k ∈ {0.02, 0.04, 0.06, 0.10, 0.15, 0.20} × r₀ ∈ {0.25, 0.35} m.
- **Range filter + recovery:** λ ∈ {0.10, 0.25, 0.50} × r_s ∈ {0.05, 0.10} m × weighting ∈ {1/cos β (implemented), cos β}.

**Selection, one setting per method:**
- maximize the mean held rate over the 6 conditions;
- on a tie (within 0.5 points), take the higher mean contact-free rate;
- if still tied, take the earlier setting in the order above.

The chosen settings are written to `results/e1_frozen.json` before the test set is run.

**Test:** mission seed **2027**, 200 missions per condition, run **once**. Configurations:
- tuned APF + recovery;
- tuned filter + recovery;
- reference: the implemented filter (λ = 0.25, r_s = 0.10, 1/cos β);
- reference: APF k = 0.06, r₀ = 0.35, with recovery.

**Primary endpoints, tuned APF minus tuned filter:**
1. held-rate difference;
2. contact-free-rate difference.

Analysis: paired bootstrap stratified by condition, 4000 draws. Two-sided bootstrap p-values with Holm correction over the 2 endpoints, α = 0.05.

**Descriptive outcomes:** reach, contact time, completion time, ground-truth RMSE, near-obstacle RMSE.

**Trade-off curve:** from the tuning runs, contact-free rate vs near-obstacle RMSE vs held rate for all 24 settings.

## Stopping and the gate

- **No re-tuning** after test results are seen.
- **Gate:**
  - **NO-GO** if the E2 rule FAILS **and** the tuned filter is worse than the tuned APF on both primary endpoints, **or** if the commanded-mode CT gain at bias 0.25°, p = 0.6 has a CI that includes 0.
  - **GO** otherwise.
- Phase 3 (manuscript) starts only after the user reviews the results.
