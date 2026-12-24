# Reproducing the IEEE Access results

Run `python3 check.py .` from the repository root with NumPy installed. The script reads the archived mission arrays. Compare with [expected output](../access_revision/expected-results.txt). Minor last-digit differences may occur across environments.

| Study | Records and scripts in `access_revision/` | Purpose |
|---|---|---|
| E0 and E2 | `e2_prediction.py`, `analyze.py`, `results/e2/` | Packet content and prediction gains across 42 commanded-twist conditions |
| E3 | `e3_rho.py`, `analyze_v2.py`, `results/e3/` | 48 additional operating conditions |
| E1 and E1b | `e1_obstacle.py`, `e1b_obstacle.py`, `results/e1*_test/` | Tuning and held-out obstacle comparisons |

The original [protocol](../access_revision/PROTOCOL.md) and [addendum](../access_revision/PROTOCOL_v2.md) are preserved. A nominal loss of 0.6 at burst length 1 produces alternating reception and loss. The corrected loss is 0.5. The prediction ratio uses observed age and is unaffected. The baseline-only, split-mission, simplified-ratio and obstacle-outcome checks are post hoc.

The original simulator hash refers to the frozen source. The current source includes explanatory comments and a corrected formation docstring. Its executable logic is unchanged. The archival election study in `sim/results/e3_election.json` is separate from the E3 prediction study.

## Controller replay

From the root, run the following commands with a C++17 compiler.

```bash
python3 firmware/test/make_trace.py
c++ -O2 -std=c++17 -Ifirmware/swarm_agent firmware/test/test_equivalence.cpp -o firmware/test/test_equivalence
firmware/test/test_equivalence firmware/test/trace.txt
```

The five host replay scenarios comprised 15,716 steps with zero mismatches. They compare controller outputs, not physical positions. See [manual measurements](hardware_evaluation.md) for the hardware results.

## Earlier simulation experiments

These commands regenerate earlier simulations and figures. The study labels below belong to that archive.

```bash
pip install -r requirements.txt
make experiments   # optional: rerun all simulations (30-60 min, two cores)
make figs          # figures + results/stats.json + results/stats_tests.json
make test          # agent and ROS graph tests
```

## Experiment map

| Script call | Output | Used for |
|---|---|---|
| `experiments.py e1` | `e1_loss.json` | loss sweep (`fig_loss` a, b), formation-results table |
| `experiments.py e1b` | `e1b_burst.json` | burst-length results |
| `experiments.py e2` | `e2_safety.json` | unmapped obstacles with the nominal 0.12 m disc (superseded by E13 in `fig_safety`) |
| `experiments.py e3` | `e3_election.json` | leader-failure results |
| `experiments.py e3x` | `e3_example.json` | one leader-failure run (`fig_election`) |
| `experiments.py e4` | `e4_scale.json` | scalability (`fig_loss` c, d) |
| `experiments.py e5` | `e5_drift.json` | trajectories (`fig_traj`), drift numbers |
| `experiments.py e6` | `e6_switch.json` | pattern-switching text |
| `experiments.py e7a e7b` | `e7_consensus_*.json` | consensus baseline |
| `sensitivity.py` | `sensitivity.json` | election timeout and barrier-rate sweeps |
| `stats_tests.py` | `stats_tests.json` | Wilcoxon tests, success-threshold check |
| `mismatch.py` | `e8_mismatch.json` | model-mismatch table |
| `mismatch_compass.py` | `e8b_compass.json` | compass-bias sweep |
| `e9_review.py` | `e9_review.json` | component ablation, prediction-bound check, arena-scale runs |
| `e12_calib.py` | `e12_calib.json` | idealized prediction-bound check, compass/slip sweep |
| `e13_footprint.py` | `e13_footprint.json` | contact studies with the 0.142 m circumscribed footprint (`fig_safety`, ablation table, lambda sweep, Table I contact check) |

The original experiments in this table generally use 100 missions (40 for scalability) with common random
numbers across methods, so the tests are paired by mission.

## Figures

| Script | Output |
|---|---|
| `make_figs.py` | `fig_loss`, `fig_safety`, `fig_election`, `fig_traj`, `fig_drift` |
| `make_robot_fig.py` | `fig_robot` (robot, sensor layout, wiring) |
| `make_teaser.py` | `fig_teaser` (robots and leader recovery) |
| `make_cases_fig.py` | `fig_cases` (hardware frames and simulation of the four cases) |
| `make_sim_videos.py` | labelled simulation videos (obstacles, leader failure, pattern switch) |

