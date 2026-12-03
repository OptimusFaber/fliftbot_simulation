# fliftbot_sim

[English](README.md) | [Русский](README.ru.md)

Gazebo Fortress simulation for Fliftbot, including the robot model, maps, sensors, teleoperation, replay and synchronized dataset recording.

![Fliftbot geometry rendered from the current Gazebo SDF model](preview/robot_geometry_from_sdf.png)

## Quick start

Supported setup: Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress and system Python 3.10.

```bash
cd WORKSPACE/fliftbot_sim
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
./sim.sh build
source ../install/setup.bash

# Start the measured BS world with the Pandar upper sensor
./sim.sh up bs pandar --headless
```

In another terminal, with the same ROS environment:

```bash
./sim.sh teleop
./sim.sh check
```

`up` starts Gazebo, bridges and controllers together. It waits for clock, odometry, camera, lower LiDAR and wheel odometry topics before reporting ready. Ctrl+C stops the processes it started. `--duration SECONDS` exits after that many wall-clock seconds once the system is ready.

## Maps

| Launch name | Scene |
|---|---|
| `bs` | Current measured BS map with 84 markers |
| `bs_new` | BS Hybrid v2 map with a winding machine |
| `bs_legacy` | Previous BS reconstruction from video |
| `bs_new_workcell` | Measured BS variant with a production workcell |
| `warehouse` | OpenRobotics warehouse |
| `room` | Measured room; `real_room` is a compatibility alias |
| `tver_agro` | Tver Agro map with measured ceiling markers |
| `test_polygon` | Test area |

The `bs_new` world runs separately from the measured `bs` map and contains the new BS Hybrid v2 geometry.

![BS simulation world](simulation/maps/bs/preview_v6.png)

More map previews and metadata are in the [map catalog](simulation/maps/README.md).

## Record a simulation run

```bash
# WHEEL_HZ CAMERA_HZ [OUTPUT_DIR [DURATION_S]]
./sim.sh record 20 10 /tmp/sim_run 10
```

By default, recordings go to `../ros-data/recordings/sim/YYYYMMDD/HHMMSS_<lidar>_<scene>`. A run contains LiDAR scans, camera frames/video, timestamps, wheel data, calibration and `recording_manifest.json`. Duration is measured in simulation time; ground-truth `/odom` is stored separately.

Set `ROS_DATA_ROOT` to change the data root. Runtime logs and the active profile are stored under `$ROS_DATA_ROOT/.runtime/`.

## Related packages

- [`fliftbot_map_build`](../fliftbot_map_build/README.md) converts recordings into maps and deploy bundles.
- [`fliftbot_lidar_nav`](../fliftbot_lidar_nav/README.md) validates bundles and localizes against a map.
- [End-to-end simulation → mapping → localization guide](../fliftbot_lidar_nav/docs/pipeline.md)
- The full Russian README is available at [README.ru.md](README.ru.md).
