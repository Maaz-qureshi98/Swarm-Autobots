# Swarm Autobots: Pattern Formation Control for Robot Teams

[Additional simulation studies and reproduction instructions](access_revision/EXTENSION.md) · [Results by seed](access_revision/extension-results.txt)

Across three new seeds, both prediction ratios ranked all six operating conditions correctly. In a separate 240-mission comparison, the potential field met the combined mission criterion 192 times with recovery and 34 times without recovery. Both variants remained contact-free in 231 missions, counting all missions regardless of arrival.


Four tracked robots form a triangle or a Y, respond to an obstacle and carry water during a coordinated patrol. We use the physical trials to document formation geometry. A separate simulation study asks when predicting the leader’s motion improves slot tracking and how obstacle response affects the team’s ability to finish in formation.

[Hardware demonstration](https://youtu.be/-lVYkj_FrYI) · [65-second research overview](media/formation-control.mp4) · [Experiment notes](docs/hardware.md) · [Reproduce the results](docs/reproduce.md)

[![Hardware experiments and corresponding simulated patterns](sim/figs/fig_cases.png)](https://youtu.be/-lVYkj_FrYI)

The upper panels show the four physical tasks. Spacing arrows mark targets. The lower panels show separate simulations with larger offsets.

## Physical experiments

Maaz Qureshi conducted five trials per case with the original Autobots Swarm Algorithm (ASA). The followers replayed leader commands and stopped for close frontal obstacles. All 20 trials were reported complete with no inter-robot collisions.

The GM25-370 drive motors supplied Hall encoder readings for estimating travel. For an A-to-B check, the experimenter used a scale on the marked floor grid to measure the displacement of the same chassis center between its starting and ending positions. Cases 3 and 4 each covered more than 3.05 m.

A 50 cm reference grid was marked on 18 × 24 in chart sheets. The experimenter measured straight-line distances between chassis centers with a graduated scale. The values below are **manual measurements from trial 5** of each case. They describe sampled configurations. The original trial-level records are unavailable.

| Case | Task | Target spacing (cm) | Trial 5 spacing (cm) | Absolute deviation (cm) | Spacing deviation (%) |
|---|---|---:|---:|---:| ---: |
| 1 | Three followers form a triangle under a teleoperated leader | 30 | ≈30 | ≤5 | ≤16.7 |
| 2 | Static Y with rotation and obstacle response | 30 / 60 | 31 / 58 | 1 / 2 | 3.3 / 3.3 |
| 3 | Moving Y around a moving obstacle | 30 / 60 | 28 / 54–55 | 2 / 5–6 | 6.7 / 8.3–10.0 |
| 4 | Loaded Y during patrol | 30 / 60 | 31 / 55 | 1 / 5 | 3.3 / 8.3 |

For the Y, the first distance runs from Alpha to Beta-1. The second runs from Beta-1 to a rear follower. In Case 1, Alpha was on a separate table and the triangle consisted of the three floor robots. Drift was checked separately from a marked reference position to the chassis center. Spacing alone cannot establish path drift or bearing error.

Percentages use the target spacing as the denominator. The original summaries do not list paired encoder and grid distances for each segment.

Each 20 × 20 cm T101 robot uses an ESP32, two encoder motors, a magnetometer, a forward ultrasonic sensor and two infrared sensors. In Case 4, **each robot carried 500 mL of water** (2 L across four robots). Flame detection activated its water pump through a relay. See the [hardware and measurement procedure](docs/hardware.md).

## Controller and simulation results

The subsequent geometric controller assigns each follower an offset in the leader’s frame. We implemented this controller in C++ and Python and evaluated it in simulation. The physical ASA trials did not test predictive tracking, the obstacle-law comparison or autonomous leader replacement.

| Study | Finding |
|---|---|
| Leader prediction, E2 | Across 42 conditions, the ratio of reference lag to heading drift ranked gains from constant-twist prediction with Spearman correlation 0.857. Median error reductions were 1.1% for ratios below 0.3 and 24.1% for finite ratios of at least 1. |
| Operating conditions, E3 | Across 48 conditions varying speed, update rate, route length and curvature, the correlation was 0.976. A simpler ratio gave comparable rankings. Close spacing and long outages limited the benefit. |
| Obstacle response, E1b | With common recovery logic, a potential field succeeded on 982 of 1,200 paired missions (81.8%) and the range filter on 708 (59.0%). The difference was 22.8 percentage points (95% paired bootstrap interval 20.1–25.4). |

The combined success criterion requires goal attainment, no contact throughout the mission and maximum final follower slot error below 0.50 m. Temporary departures from formation are possible. The largest difference was in missed goals, with 30 for the potential field and 206 for the filter.

## Run the checks

From the repository root with Python 3 and NumPy installed, run the following commands.

```bash
python3 check.py .
make test
```

[check.py](check.py) reads the archived missions without rerunning the simulator. It reproduces the ranking checks, paired interval, outcome counts, threshold sensitivity and conditional leader recovery times. See [expected output](access_revision/expected-results.txt) and [reproduction instructions](docs/reproduce.md) for details.

- [Physical platform](docs/hardware.md) and [measurement protocol](docs/hardware_evaluation.md)
- [Controller architecture](docs/architecture.md), [firmware](firmware/README.md) and [ROS 2](docs/ros2.md)
- [Initial protocol](access_revision/PROTOCOL.md), [follow-up protocol](access_revision/PROTOCOL_v2.md) and [mission records](access_revision/results)
- [Simulator](sim) and [earlier exploratory studies](reproducibility)

## Manuscript and license

Maaz Qureshi, Saleem Aslam and George Shaker. “Swarm Autobots: Pattern Formation Control for Robot Teams.” Manuscript prepared for IEEE Access.

Code is released under the [MIT License](LICENSE). Photographs and CAD renders are © the authors.
