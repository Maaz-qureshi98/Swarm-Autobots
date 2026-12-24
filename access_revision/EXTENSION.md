# Swarm Autobots: Pattern Formation Control for Robot Teams

These are supplementary simulations designed after the original studies. The transfer check combines a 0.142 m radius, 0.25 m/s cruise, 150 ms broadcasts and mean burst length 3. Cross three bias spreads with two loss rates. For each seed and cell use the ZOH inputs only, report gain and compare rankings (full ratio, reduced ratio, inverse bias, packet age). For an absolute forecast use the median gain of the five closest finite E2 cells in log score for each ratio. Compare absolute percentage point error with the overall finite E2 median. Do not fit on transfer results. Seed ranges describe variability. Conditions sharing seeds are dependent.

The obstacle check holds both E1b configurations fixed and includes APF without the shared recovery layer. Use two unknown obstacles, 40 missions per formation and seed, and report held and contact-free counts for each method. The comparison removes the whole recovery layer, including the guarded advance.

## Reproduction

From the repository root with Python 3 and NumPy, run

```sh
cd access_revision
python3 evaluate_extension.py | diff - extension-results.txt
```

To simulate again, use a fresh copy with empty results/transfer and results/robustness directories. Run python3 transfer.py and python3 robustness.py before evaluating. The harness reuses existing records. Wall-clock times vary. The added 72 and 18 records each contain 40 simulated missions. All use the same simulator as the earlier studies. The first experiment uses no unmapped obstacles and linear slip uniform on [0.99,1]. The second follows E1b. Seeds are 5201–5203 and 5101–5103 respectively.

## Findings

For each of three seeds both ratios correctly ordered all six prediction conditions. Across 18 seed-condition results, mean absolute forecast errors in percentage points were 4.51 (full), 5.96 (reduced) and 12.71 (constant). An exploratory sensitivity check with three neighbors reversed the first two methods (6.48 vs 6.19), while seven gave 4.45 vs 4.88. These comparisons use baseline trajectories from the target conditions. They do not establish universal calibration.

Of 240 missions per method, APF with recovery held formation at the endpoint under the composite criterion in 192, APF without recovery in 34, and the filter with recovery in 129. Both APF versions had 231 contact-free missions. The experiment cannot separate individual recovery actions or establish physical safety.
