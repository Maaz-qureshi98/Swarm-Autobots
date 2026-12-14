<div align="center">

# Swarm Autobots

**Pattern Formation Control for Robot Teams**

*Decentralized formation control for low-cost robot teams over lossy ESP-NOW, from simulation to hardware (SIM-to-REAL)*

[![Publication](https://img.shields.io/badge/Publication-Under%20Preparation-lightgrey.svg)](#publication)
[![Video](https://img.shields.io/badge/YouTube-Demo%20Video-FF0000.svg?logo=youtube)](https://youtu.be/-lVYkj_FrYI)
[![CI](https://github.com/Maaz-qureshi98/Swarm-Autobots/actions/workflows/ci.yml/badge.svg)](https://github.com/Maaz-qureshi98/Swarm-Autobots/actions/workflows/ci.yml)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg?logo=ros)](https://docs.ros.org/en/jazzy/)
[![ESP32](https://img.shields.io/badge/ESP32-ESP--NOW-E7352C.svg?logo=espressif&logoColor=white)](firmware)
[![Python 3](https://img.shields.io/badge/Python-3-3776AB.svg?logo=python&logoColor=white)](requirements.txt)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

### **[▶ Watch the demo video on YouTube](https://youtu.be/-lVYkj_FrYI)**

<a href="https://youtu.be/-lVYkj_FrYI"><img src="media/demo.gif" width="49%" alt="Swarm Autobots hardware demo (click to watch on YouTube)"></a>
<a href="https://youtu.be/-lVYkj_FrYI"><img src="media/demo2.gif" width="49%" alt="Swarm Autobots demo 2 (click to watch on YouTube)"></a>

<sub>Click a GIF to watch the full video on YouTube.</sub>

</div>

> [!NOTE]
> **Publication under preparation.** Paper and citation details will be added here once the work is published.

---

## Overview

Four tracked robots, each with a single ESP32, encoders, a magnetometer, one
ultrasonic and two infrared rangers, hold triangle and Y formations while
talking only over unacknowledged ESP-NOW broadcast. Every robot runs the same
code. Roles come from a heartbeat election, so any robot can take over as
leader and the swarm can switch patterns on command.

This repository contains the simulator and the swarm algorithms, all
experiment scripts with their raw results, the figure scripts, the ESP32
firmware agent, and the ROS 2 middleware packages.

## Method

| Component | Idea | Where |
|---|---|---|
| Leader prediction | Followers propagate the last leader packet along a constant-twist arc, so slot error grows as O(τ²) in packet age instead of O(τ) | `sim/core.py: predict_leader` |
| Look-ahead tracking | Feedback-linearized control of a point 0.1 m ahead of each follower | `sim/core.py: lpsi_control` |
| Pacing and planning | The leader slows down when a follower reports a large error; A* inflates obstacles by the formation half-width | `sim/core.py: astar_path`, `SwarmSim` |
| Range-based speed filter | Sampled-data speed restriction on raw range readings: `v <= λh / (T cos β)`. Exact for a compact reflector that stays the detected return through the step; an extended plane normal to travel needs `λh cos β / T` instead, so this form is permissive there. Not a control barrier function, despite the legacy `cbf_` name | `sim/core.py: cbf_filter` |
| Deadlock recovery | Rotate toward the slot side, then advance, when the filter blocks a follower | `sim/core.py: control_step` |
| Heartbeat election | Election ordered by a fixed per-robot rank (assigned in MAC order in simulation, a fixed id in firmware), with a 0.2 s per-rank backoff; the leader's state frame is the heartbeat | `sim/core.py`, `ros2_ws/.../agent.py` |
| Slot persistence | After a leader change, robots keep their slots relative to the new leader's slot | same |
| Pattern switching | Pattern ID carried in the heartbeat | same |

## Main results

Hardware (about 2.4 × 2.4 m arena gridded with 22 × 28 in chart sheets). Only
the original grid-localization firmware (ASA) ran on the robots; the swarm
layer below (prediction, election, pattern switching) was evaluated in
simulation only.

| Case | Task | Evidence |
|---|---|---|
| 1 Triangle | Alpha teleoperated from a table | video |
| 2 Static Y | rotation and obstacle response only | video; geometry measured from the video |
| 3 Dynamic Y | avoids a hand-held moving obstacle | video |
| 4 Dynamic Y + fire mission | pump-and-tank payload, approach to a candle flame | video |

Repeat counts and timings were not logged. Case 2 geometry, measured from the
published video (`access_revision/video_measure/`): rear pair 0.89 m apart
(0.87–0.92), Alpha–Beta-1 0.44–0.55 m depending on sheet orientation.

![Hardware cases](sim/figs/fig_cases.png)

Simulation (26,160 missions with ground truth):

* The predictor cuts **onboard estimated** slot error by 41% (triangle) and 36% (Y) at 60% packet loss compared with a zero-order hold. The **ground-truth** reduction depends on localization quality: 3-5% under the nominal datasheet error model, and 25-35% in the tested low-error settings (0.25-0.5° compass-bias spread, linear slip in [0.99, 1]). Without packet loss the ground-truth difference is under 2% and its confidence interval includes zero.
* Under loss the swarm degrades less than a consensus baseline (Ren 2007) that sends 2.5 to 4.2 times more radio traffic: 0.170 m vs 0.191 m ground-truth RMSE at 60% loss (triangle).
* With unmapped obstacles and a conservative 0.142 m footprint (it encloses the 20 cm square chassis), the range filter keeps 76-93% of missions contact-free against 0-7% without it, and deadlock recovery is what drives completion. Remaining contacts are side contacts in the blind sectors between the range rays.
* Given the **same** recovery layer, a tuned potential field completes 17-31 percentage points **more** missions than the range filter (best gain k = 0.15 for one and two obstacles, k = 0.10 for three; margins +17.0 / +25.0 / +30.5 points, 95% intervals [11.5, 22.5], [17.0, 33.0], [22.0, 38.5]). The gain was selected on the same missions used to evaluate it, so those margins are conditional on that selection. An earlier sweep stopping at k = 0.06 did not bracket the optimum and understated the baseline. What dominates completion for both laws is whether a recovery layer exists at all.
* Substituting `cos β` for its reciprocal in the range filter raises contact-free rates by 3.0 / 5.5 / 15.0 points for one / two / three obstacles, at held rates this comparison cannot separate, and roughly halves accumulated contact time. Simulation only: the ESP32 firmware still ships the reciprocal form that ran on the robots.
* Recovery after leader loss takes 1.65 s (no loss) to 1.95 s (60% loss); pattern switches take 1.40 to 1.69 s.
* Every open-arena mission with up to 20 robots completes.
* Ablation: removing any component worsens at least one measured outcome; the speed filter and recovery matter most for completion.
* Constant-twist prediction error grows as τ^1.92 against τ^1.00 for a zero-order hold, as predicted.
* Error-model sensitivity: the nominal datasheet model produces larger median deviations than the recorded
  floor-grid checkpoints, which motivates testing low-error settings (0.25–0.5° compass-bias spread, 1–2% slip)
  alongside it. No single setting reproduces both the spacing and the slot checkpoints, the simulated and measured
  statistics use different sampling protocols, and bias and slip are not separately identifiable from two sampled
  values. This is a sensitivity analysis, not a calibrated hardware model. See `reproducibility/`.
* Dead-reckoning drift (about 3% of distance) dominates ground-truth error. A model-mismatch study shows the
  conclusions hold under wider slip, double motor lag and triple sensor noise, and that compass bias is what limits
  ground truth: 0.11 m slot error and 100% success at 1 degree of bias, about 0.5 m at 6 degrees.

Implementation checks:

* `firmware/swarm_agent/SwarmAgent.h`: C++ port of the agent, identical to the Python agent, with prediction and in ZOH mode,
  over 15,716 closed-loop steps (differences below 1e-13), cross-compiles for the ESP32 in 5.9 kB code and 4.8 kB RAM.
* `tools/`: overhead-camera ArUco ground truth for hardware trials (self-test: 0.5 mm mean error), see
  [docs/hardware_evaluation.md](docs/hardware_evaluation.md).
* `.github/workflows/ci.yml`: configured to run all tests and to build and launch the ROS 2 packages on ROS 2 Jazzy on every push (see the Actions tab).

## Repository layout

```
sim/                 simulator, swarm algorithms, experiments, figure scripts
  core.py            robot, sensor and ESP-NOW channel models + all controllers
  runner.py          batched missions and metrics against ground truth
  experiments.py     main experiments (E1 to E7)
  e9_review.py       component ablation, prediction-bound check
  e12_calib.py       compass-bias and slip sweep (simulation)
  make_sim_videos.py labelled simulation videos
  make_cases_fig.py  hardware frames and simulation of the four cases
  sensitivity.py     election timeout and speed-filter rate sweeps
  make_figs.py       all result figures + results/stats.json
  make_robot_fig.py  robot photo and sensor layout figure
  make_teaser.py     robots and leader-recovery figure
  results/           raw results (JSON)
  figs/, figs_hw/    generated figures, hardware photos
ros2_ws/src/         ROS 2 packages (middleware layer)
  swarm_autobots_msgs/  LeaderState (20 B frame), FollowerStatus (4 B), Ranges
  swarm_autobots/       portable agent, ROS 2 nodes, launch file, tests
firmware/            C++ swarm agent for the ESP32, equivalence test, ESP-NOW loss test
tools/               overhead-camera ground truth (ArUco) and hardware metrics
docs/                architecture, reproduction guide, hardware, ROS 2 notes
media/               demo GIFs, teaser and CAD renders
```

## Quick start

```bash
git clone https://github.com/Maaz-qureshi98/Swarm-Autobots.git
cd Swarm-Autobots
pip install -r requirements.txt

# redraw every figure from the stored results (seconds)
make figs
```

To rerun the experiments from scratch (about 30 to 60 minutes on two cores):

```bash
make experiments    # writes sim/results/*.json
make figs
```

Details, including which script produces which table and figure, are in
[docs/reproduce.md](docs/reproduce.md).

## ROS 2

```bash
cd ros2_ws && colcon build && source install/setup.bash
ros2 launch swarm_autobots swarm_sim.launch.py num_robots:=4 formation:=Y loss:=0.2
ros2 topic pub --once /swarm/formation_cmd std_msgs/String "data: triangle"
```

The agent (`swarm_autobots/agent.py`) has no ROS dependency, so the same logic
runs in a ROS 2 node, in the tests, and in a C port on the ESP32. See
[docs/ros2.md](docs/ros2.md). The tests run without ROS:

```bash
python3 ros2_ws/src/swarm_autobots/test/test_agent_closed_loop.py
python3 ros2_ws/src/swarm_autobots/test/test_ros_graph.py
```

## Hardware

T101 tracked chassis (20 × 20 cm), two GM25-370 Hall-encoder motors, L298N
driver, 38-pin ESP32, HC-SR04 ultrasonic, two Sharp 2Y0A21 IR rangers, GY-271
magnetometer, flame sensor with relay and 5 V pump, 12 V 4200 mAh LiPo (motor driver fed directly, 5 V logic from two LM2596 buck converters in parallel). Robot
mass 1.26 kg, or 1.65 kg with a full 350 ml tank. Bill of materials and wiring
notes are in [docs/hardware.md](docs/hardware.md).

<table>
  <tr>
    <td align="center" width="30%"><img src="sim/figs_hw/robot_top.jpg" width="100%"><br><sub>Robot (top view)</sub></td>
    <td align="center" width="70%"><img src="media/cad_swarm.png" width="100%"><br><sub>CAD model of the four-robot swarm</sub></td>
  </tr>
</table>

## Publication

The paper describing this work is **under preparation**. Citation details will be added here once it is published. Until then, if you use this code, please link to this repository.

## License

Code is released under the MIT License (see [LICENSE](LICENSE)). Photos and CAD
renders are © the authors.
