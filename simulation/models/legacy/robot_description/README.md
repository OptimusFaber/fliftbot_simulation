# Описание Flifltbot

Ресурсы ROS 2 / Gazebo Classic внутри основного пакета `flifltbot`:

1. `flifltbot` — the warehouse handler / pallet-stacker model;
2. `wooden_pallet_0_8x1_2` — a movable 0.8 x 1.2 x 0.15 m wooden pallet.

The robot keeps the previous visual design. This revision fixes the physical details
that matter for LiDAR and pallet manipulation.

## LiDARs

There are two planar LiDARs:

- `/flifltbot/scan_front`
- `/flifltbot/scan_rear`

Both are:

- rigidly fixed to `base_link`;
- scanner center exactly **0.10 m above the floor**;
- roll = 0, pitch = 0, so the scan plane is parallel to the floor;
- 10 Hz;
- 720 samples over 360 degrees;
- 0.05–30 m range.

The LiDARs are mounted low on the front-left and front-right corners of the chassis.
Their mount blocks are part of the chassis collision/visual assembly, so they cannot
float independently of the robot.

## Upper assembly

The mast columns and top sensor housing are all part of the main chassis link. The
columns run continuously into a cross-member that overlaps the top housing, so the
previously floating top piece is now physically attached to the corpus.

## Active forks

The forks are attached to `fork_carriage`, which is driven by the prismatic joint:

```text
fork_lift_joint
axis = (0, 0, 1)
range = 0.0 ... 0.80 m
```

Both forks are fixed to the carriage, therefore they move together vertically.

A custom ROS 2 Gazebo plugin provides a position controller:

```bash
ros2 topic pub /flifltbot/fork_height/command std_msgs/msg/Float64 "{data: 0.25}"
```

The command is the **lift displacement in metres from the lowest position**.
Current fork height can be monitored with:

```bash
ros2 topic echo /flifltbot/fork_height/state
```

The initial fork top is approximately **95 mm above the floor**, which is below the
150 mm pallet deck and leaves a 5 mm clearance to the bottom of the pallet deck.
The robot can therefore drive the forks into the pallet openings and then raise them.

### Pallet compatibility check

The pallet is:

- width: **0.80 m**;
- length: **1.20 m**;
- height: **0.15 m**;
- three longitudinal runners: **100 mm / 145 mm / 100 mm** wide.

The robot fork centers are approximately ±0.1825 m and each fork is 0.165 m wide.
The gaps between the three pallet runners are therefore large enough for the two
forks to pass through without intersecting the runners.

The fork length is 1.14 m versus the 1.20 m pallet length, so the forks do not extend
beyond the pallet when inserted almost completely. This is intentional for a stable
pickup simulation.

## Pallet

The pallet is a dynamic model, mass **25 kg**, with:

- seven wooden top deck boards;
- three longitudinal support runners;
- a simplified collision deck for robust contact;
- high-friction contact surfaces for manipulation tests.

The 3 runner widths are interpreted as widths across the 0.80 m pallet width. Their
outer edges are at ±0.40 m, giving exactly 0.80 m total width.

## Robot mass

Nominal curb mass is **450 kg**, excluding payload. This is an engineering estimate,
not a manufacturer specification. The mass is distributed over chassis, carriage,
forks, wheels, rollers and LiDARs.

## Dimensions retained from the supplied drawing

- fork length: 1.14 m
- fork width: 0.165 m
- inner fork gap: 0.20 m
- outer fork width: 0.53 m
- chassis width: 0.824 m
- overall width including guards/sensors: about 1.00 m
- wheel diameter: 0.17 m
- nominal wheelbase: 1.40 m

## Run

```bash
./fliftbot_simulation/scripts/simulator/build.sh
source install/setup.bash
ros2 launch flifltbot spawn_flifltbot.launch.py
```

The default launch starts both the robot and a pallet approximately 2 m in front of
it. The pallet can be disabled simply by removing the `spawn_pallet` action from the
launch file if a robot-only world is desired.

Drive example:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.2}, angular: {z: 0.0}}"
```

Then raise the forks:

```bash
ros2 topic pub /flifltbot/fork_height/command std_msgs/msg/Float64 \
  "{data: 0.20}"
```
