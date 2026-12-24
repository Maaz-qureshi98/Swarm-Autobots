# Hardware

The four robots shared the same tracked platform. Alpha served as leader, with Beta-1, Beta-2 and Beta-3 as followers. In the physical experiments, a change of leader required operator intervention.

## Bill of materials (per robot)

| Part | Model | Notes |
|---|---|---|
| Chassis | T101 tracked chassis | 20 × 20 cm |
| Motors | 2 x GM25-370 with Hall encoders | |
| Motor driver | L298N | |
| Controller | ESP32, 38-pin | dual core, 240 MHz, 520 KB SRAM |
| Front ranger | HC-SR04 ultrasonic | 0.02 to 2 m, on the heading |
| Side rangers | 2 x Sharp 2Y0A21 IR | 10 to 80 cm, at +/-60 deg |
| Heading | GY-271 magnetometer | |
| Fire payload | flame sensor, relay, 5 V pump, 500 mL water bottle | Case 4 only |
| Power | 12 V, 4200 mAh battery | L298N motor supply and regulated 5 V logic |

## Sensor geometry

All three rangers are mounted radially, 0.10 m from the robot center. The
range filter in `sim/core.py: cbf_filter` assumes this geometry. The Sharp
sensor output folds back below 10 cm, so a very close object can read as far;
only the ultrasonic ranger covers that zone, and only on the heading.

## Formations used in the trials

Hardware spacings are chassis-center distances. Slot offsets in the
leader frame (x forward, y left), in meters, are the center positions used in
`sim/core.py: formation`.

| Pattern | Hardware and simulation geometry | Slot offsets |
|---|---|---|
| Triangle | Hardware: teleoperated, Alpha on a table controlled by the operator, three Betas on the floor (approximately 30 cm apart in trial 5). Simulation: leader 0.5 m ahead of the Beta triangle | (0,0), (-0.5,0), (-1,-0.5), (-1,0.5) |
| Y | Hardware targets (front and rear branches) 30 and 60 cm | (0,0), (-0.5,0), (-1.3,-0.5), (-1.3,0.5) |

CAD renders are in `media/`. The thermal camera and servo shown in the CAD
model were never fitted.

## Results

The GM25-370 drive motors supplied Hall encoder readings for estimating travel. For an A-to-B check, the experimenter used a scale on the marked floor grid to measure the displacement of the same chassis center between its starting and ending positions. Cases 3 and 4 each covered more than 3.05 m.

Only the original grid-localization firmware (ASA) ran on the robots, in four
cases recorded on video: teleoperated triangle, static Y, dynamic Y around a
moving obstacle, and dynamic Y with the pump payload approaching a candle
flame. The predictive controller, election and switching were tested in simulation. The floor used 18 × 24 in sheets with a separate 50 cm reference grid.

Maaz Qureshi conducted five trials per case. Spacings below are manual chassis-center distances from the fifth trial of each case, measured with a scale against the marked grid. They are not averages across runs. The original trial-level logs are unavailable.

| Case | Front / rear spacing (cm) | Absolute differences from 30 / 60 cm |
|---|---|---|
| Static Y | 31 / 58 | 1 / 2 |
| Moving Y | 28 / 54–55 | 2 / 5–6 |
| Loaded Y, patrol | 31 / 55 | 1 / 5 |

Front denotes Alpha to Beta-1. Rear denotes Beta-1 to a rear follower. In the triangle the three floor robots were approximately 30 cm apart. Marker-to-center displacement is distinct from spacing error. Each robot began Case 4 with 500 mL of water, for a team total of 2 L. Flame detection activated each robot’s pump through its relay. The demonstration illustrates the tasks.

## Task observations

The reported trial durations were approximately 5, 5, 3 and 2 minutes for Cases 1 through 4. All five trials per case were reported complete without inter-robot collisions. In Cases 3 and 4, the team traveled more than 3.05 m. In Case 4, the reported detection distance was about 80 cm, the final approach distance was about 8–15 cm and extinguishing took approximately 10 seconds.

The triangle target was 30 cm per side, with reported deviations up to 5 cm. See the [manual measurement procedure](hardware_evaluation.md) for reference points and interpretation.
