# CONCERT navigation with ROS 2 and Nav2

[Simulation guide](docs/simulation.md) · [Configuration](concert_navigation/config) · [Behavior tree](concert_navigation/behavior_tree/behavior.xml) · [Contributing](CONTRIBUTING.md) · [Apache 2.0](LICENSE)

`concert_navigation` brings up navigation for CONCERT's omnidirectional base. It combines front and rear LiDAR data, odometry and a map with a Nav2 stack configured for lateral motion. Use it to build a 2D map, navigate while mapping, or return to a saved map with AMCL.

The package contains launch files, parameters and a behavior tree. The robot model, simulator, sensor processing and localization live in [companion repositories](concert.repos). You can inspect and test the configuration here without a robot.

## How a goal reaches the base

```mermaid
flowchart TD
    L[Front and rear LiDAR] -->|/scan| M[SLAM Toolbox or AMCL]
    L -->|/scan| C[Global and local costmaps]
    M -->|map to odom transform| C
    O[Odometry] -->|odom to base_link_projected| C
    G[NavigateToPose] --> P[SmacPlanner2D]
    C --> P
    P --> S[SimpleSmoother]
    S --> F[MPPI · Omni]
    C --> F
    F -->|cmd_vel_nav| V[Velocity smoother]
    R[Recovery behaviors] -->|cmd_vel_nav| V
    V -->|cmd_vel_smoothed| X[Collision monitor]
    L -->|/scan| X
    X -->|omnisteering/cmd_vel| B[Base]
```

The [behavior tree](concert_navigation/behavior_tree/behavior.xml) requests replanning at 1 Hz. The [controller](concert_navigation/config/controller.yaml) follows the smoothed path at 20 Hz. Recovery actions include clearing costmaps, spinning, waiting and backing up. The [collision monitor](concert_navigation/config/collision_monitor.yaml) applies stop, slowdown and approach rules to the velocity stream.

## Try it without ROS

From the repository root, use Python 3 and PyYAML (`python3-yaml` on Ubuntu).

```bash
python3 -m unittest discover -s tests -v
```

These checks compare plugin IDs, coordinate frames, footprints, velocity topics and launch arguments across the configuration files. They use stand-ins for ROS launch objects. They cannot establish runtime performance or safe operation on hardware.

## Choose a launch file

For an existing, sourced CONCERT simulation with odometry and scan fusion **not yet running**, start here.

```bash
ros2 launch concert_navigation robot_bringup_map_nav.launch.py use_sim_time:=true map_nav:=false
```

| Workflow | Launch file | What it starts |
| --- | --- | --- |
| Map in 2D | [robot_bringup_map_nav.launch.py](concert_navigation/launch/robot_bringup_map_nav.launch.py) | Odometry, scan fusion, SLAM and map saver. Set `map_nav:=false` to leave Nav2 off. |
| Navigate while mapping | [robot_bringup_map_nav.launch.py](concert_navigation/launch/robot_bringup_map_nav.launch.py) | Same stack with Nav2 enabled by default. Supply goals yourself. |
| Navigate on a saved map | [robot_bringup_amcl_nav.launch.py](concert_navigation/launch/robot_bringup_amcl_nav.launch.py) | Odometry, scan fusion, map server, AMCL and Nav2. Pass `map_file:=/absolute/path/to/map.yaml`. |
| Supply your own sensors | [master_mapping_slam_saver.launch.py](concert_navigation/launch/master_mapping_slam_saver.launch.py) | SLAM Toolbox and map saver only. |
| Supply your own localization | [path_planner.launch.py](concert_navigation/launch/path_planner.launch.py) | Seven Nav2 servers and the lifecycle manager. Requires map, transforms, odometry and scan. |
| Map in 3D | [robot_bringup_rtab_map.launch.py](concert_navigation/launch/robot_bringup_rtab_map.launch.py) | Odometry, LiDAR processing, cloud merger and RTAB-Map. **Read the [database warning](docs/simulation.md#3d-mapping) before launch.** |

Each top-level launch defaults to `USE_SIM_TIME` or `true` if unset. Use one top-level workflow at a time. Follow the [simulation guide](docs/simulation.md) for workspace setup, map export, localization, cancellation and diagnostics.

> [!WARNING]
> Use an isolated simulation first. The planner permits unknown space and the smoothing action has its collision check disabled. Recovery behaviors can move the base. The collision monitor depends on fresh scans and valid transforms. Hardware operation requires independent stop mechanisms and validation for the actual robot.

## Maintenance and reuse

[Valerio Passamano](https://github.com/JVALPASS) maintains this package. See the [contribution guide](CONTRIBUTING.md) to reproduce an issue or propose a change. If you use it in a study, record the Git revision, companion package revisions and the configuration you changed.

This repository is licensed under the [Apache License 2.0](LICENSE). Companion repositories, robot assets and container images have their own licensing terms.
