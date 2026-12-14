# Addendum protocol: E1b and E3 (written 2026-12-15, before any E1b or E3 run)

This addendum responds to two review points on the first protocol (PROTOCOL.md):
1. In E1, six of the twelve filter settings used r_s = 0.05 m, below the IR minimum range, so they were ineffective.
2. ρ was tested only on the factors it was built from.

The original E1 and E2 results are kept unchanged and reported as they are. Nothing in `core.py`, `runner.py`, the ρ formula (Eq. S, H, ρ in the paper) or the band thresholds (0.3, 1) changes.

## E1b: obstacle comparison with twelve valid settings per method

- **Conditions:** the same as E1 (triangle and Y, 1/2/3 unmapped obstacles, p = 0.2, L = 4, 0.142 m footprint, commanded twist, CT prediction).
- **APF grid:** unchanged (12 settings): k ∈ {0.02, 0.04, 0.06, 0.10, 0.15, 0.20} × r0 ∈ {0.25, 0.35} m.
- **Filter grid (12 settings, all at or above the 0.10 m IR minimum range):** λ ∈ {0.10, 0.25, 0.50} × r_s ∈ {0.10, 0.15} m × plane ∈ {false, true}.
- **Tuning:** a new seed 1102, 100 missions per condition. The selection rule is unchanged from E1: highest mean held rate, ties within 0.5 points broken by contact-free rate, then by grid order.
- **Test:** a new seed 3027 that has never been used, 200 missions per condition. Only the two frozen settings are run.
- **Primary outcome:** the held-rate difference (APF − filter), with a paired bootstrap 95% CI over missions (4,000 resamples). It is reported whichever way it falls.

## E3: compact independent check of ρ

Four quantities are varied that E2 held fixed. Each is varied one at a time around the nominal setting, giving 8 settings:
- **Nominal:** v_c = 0.2 m/s, 10 Hz, nominal arena, mapped obstacles.
- **Cruise speed:** v_c = 0.1 and 0.3 m/s.
- **Broadcast rate:** 5 Hz and 20 Hz (`comm_every` 4 and 1).
- **Route length:** arena width 5 m and 10 m. The nominal is the simulator default of at least 7 m.
- **Curvature:** a straight route, with no mapped obstacles (n_obs = 0). Turning is the nominal, with mapped obstacles.

Each setting is crossed with (σ_b, p) ∈ {0.25°, 1°, 2°} × {0.2, 0.6}, with L = 4. That gives 48 cells.
- **Per cell:** ZOH and CT, triangle and Y, 100 missions each, new seed 3101, commanded twist, slip U(0.99, 1), no unmapped obstacles.
- **Gain:** the relative reduction in ground-truth slot RMSE from ZOH to CT, pooled over both formations, with a paired bootstrap CI as in E2.
- **ρ:** computed per cell from the measured mean packet age, the measured ω_rms, the measured path length and q̄, exactly as in `analyze.py`.

**Pre-specified tests:**
- **T1:** Spearman(ρ, gain) over the 48 cells ≥ 0.7 → PASS. 0.5–0.7 → WEAK. Below 0.5 → FAIL.
- **T2:** median gain by band (ρ < 0.3, 0.3–1, > 1) is non-decreasing.
- **T3:** the fraction of cells with ρ > 1 whose CI lies above zero is reported.

All results are reported in the paper whatever their outcome.
