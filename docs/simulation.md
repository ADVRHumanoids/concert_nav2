# Mapping and navigation in simulation

This guide assumes a Linux workstation with ROS 2, Nav2, colcon and the CONCERT simulation stack. Keep the simulation on a ROS domain isolated from physical robots. Start each command in a separate terminal with the same ROS environment unless noted.

## Prepare a workspace

If your lab workspace already contains the companion packages, use that workspace and skip the import. Avoid installing multiple copies of a package into one overlay.

For a new source checkout, source your ROS 2 and XBot2 underlays, install `vcstool`, then run the following in a fresh directory.

```bash
mkdir -p ~/concert_ws/src
cd ~/concert_ws
git clone https://github.com/ADVRHumanoids/concert_nav2.git src/concert_nav2
vcs import src < src/concert_nav2/concert.repos
colcon list
```

[concert.repos](../concert.repos) pins the companion revisions used to check launch file names and arguments. These revisions have not been tested together in Gazebo. The manifest covers direct CONCERT sources. Additional system and lab packages must be available separately.

| Source | Used for |
| --- | --- |
| [iit-concert-ros-pkg](https://github.com/ADVRHumanoids/iit-concert-ros-pkg) | `concert_odometry_ros2`, `concert_gazebo` and `concert_examples`. Requires the matching robot model, base estimation and XBot2 setup. |
| [perception_utils_ros2](https://github.com/ADVRHumanoids/perception_utils_ros2) | Point cloud conversion, scan fusion and cloud merging |
| [concert_mapping](https://github.com/ADVRHumanoids/concert_mapping) | SLAM Toolbox, map saver and optional RTAB-Map launch files |
| [concert_localization](https://github.com/ADVRHumanoids/concert_localization) | AMCL, map server and localization lifecycle manager |

Review the [package dependencies](../concert_navigation/package.xml). In the workspace root, check for missing dependencies and resolve them for your ROS distribution. Some lab packages may lack rosdep keys. Check for local source packages and sourced underlays before proceeding.

```bash
rosdep check --from-paths src --ignore-src
colcon build --symlink-install --packages-up-to concert_navigation concert_gazebo concert_examples
source install/setup.bash
python3 src/concert_nav2/tools/check_workspace.py --mode slam --gazebo
```

Source `~/concert_ws/install/setup.bash` in each new terminal. If your workspace uses another location, adjust the examples. The checker verifies package discovery and launch paths without starting any nodes.

### Optional development container

The [Dockerfile](../Dockerfile) extends a floating XBot2 Noble development image. It installs ROS packages and leaves workspace setup to you. The [Compose service](../docker-compose.yml) uses privileged mode, host networking, X11 and an NVIDIA GPU. Use a trusted, isolated development workstation with those prerequisites. The service mounts the repository's `data/` directory at `/home/user/data`. Keep workspaces there if you need persistence.

```bash
# From the repository root on the host
docker compose build dev
docker compose run --rm dev
```

## Start the simulated robot

The Gazebo models live in the source checkout at the pinned revision. Extend the resource path before starting Gazebo. The default world is empty, so use a world with visible geometry for mapping.

```bash
cd ~/concert_ws
export GZ_SIM_RESOURCE_PATH="$PWD/src/iit-concert-ros-pkg/concert_gazebo/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
world="$(ros2 pkg prefix --share concert_gazebo)/world/small_warehouse.sdf"
ros2 launch concert_gazebo modular.launch.py velodyne:=true use_sim_time:=true world_file:="$world"
```

Confirm the simulation clock is advancing with `ros2 topic hz /clock`. Start RViz with `rviz2 --ros-args -p use_sim_time:=true` and add Map, LaserScan and TF displays. Use `map` as the fixed frame once mapping or localization is running.

## Create and save a 2D map

```bash
ros2 launch concert_navigation robot_bringup_map_nav.launch.py use_sim_time:=true map_nav:=false
```

This starts odometry, LiDAR processing, SLAM Toolbox and a map saver server. To also start Nav2, use `map_nav:=true` **instead**. Move the simulated base with your existing simulation controls. Confirm the walls and free space in RViz agree with the simulated world.

The server does not automatically write a map. In another terminal choose a fresh output name, then export the occupancy grid.

```bash
mkdir -p "$HOME/maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/myworld" --ros-args -p use_sim_time:=true
cat "$HOME/maps/myworld.yaml"
```

Keep the YAML file together with the image it references. Stop the mapping launch with Ctrl+C and wait for its nodes to exit before switching to AMCL. Leave Gazebo running.

## Localize and navigate

```bash
cd ~/concert_ws
python3 src/concert_nav2/tools/check_workspace.py --mode amcl --map "$HOME/maps/myworld.yaml"
ros2 launch concert_navigation robot_bringup_amcl_nav.launch.py use_sim_time:=true map_file:="$HOME/maps/myworld.yaml"
```

The launcher prefers `amcl_localization.launch.py` and also supports older workspaces with `localization.launch.py`. If the historic `concert_mapping/maps/map_test/my_map.yaml` is absent, `map_file` is required. Always select the map that matches the current world.

1. In RViz, use **2D Pose Estimate** to place the robot at its known starting pose. Check the scan against mapped obstacles.
2. Run the checks below. Confirm the transforms are current and the navigation servers are active.
3. In an isolated simulation, select a nearby goal in visible free space using a `NavigateToPose` client. This configuration enables single-pose navigation.
4. To cancel, use the client's cancel control for that goal. Verify the action status and that the simulated base has stopped. Sending an empty goal requests another pose. Goal cancellation cannot replace an emergency stop.

## Check the running stack

```bash
ros2 topic hz /scan
ros2 topic hz /base_link/odom
ros2 run tf2_ros tf2_echo map base_link_projected
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
ros2 topic info /omnisteering/cmd_vel --verbose
```

Stop each streaming diagnostic with Ctrl+C before starting the next one.

| Symptom | First check |
| --- | --- |
| No map update | Confirm `/clock` advances, `/scan` is populated and `odom` reaches `base_link_projected`. |
| Jumps in pose or duplicate transforms | Check that only one localization source owns `map → odom`. Avoid duplicate odometry launches. |
| No action server | Check the lifecycle manager logs, then the planner, controller and navigator states. |
| Planner succeeds but the base stays still | Inspect `cmd_vel_nav`, `cmd_vel_smoothed`, `collision_monitor_state` and `omnisteering/cmd_vel` in order. Check scan freshness and footprint availability. Keep the monitor enabled. |
| Package found but launch file missing | Check `ros2 pkg prefix --share PACKAGE` and which overlay was sourced last. Rebuild and source the matching companion package. |

## 3D mapping

> [!WARNING]
> The pinned [RTAB-Map launcher](https://github.com/ADVRHumanoids/concert_mapping/blob/f9bbbc2e553c3879b51c33e6ff601d314f7d52e3/launch/rtab_vlp16.launch.py) passes `-d`, which can delete the previous database at startup. Inspect your installed launcher and back up any existing database before using `robot_bringup_rtab_map.launch.py`. Use an isolated environment with disposable storage for first tests.

This separate workflow runs odometry, scan conversion, cloud fusion and RTAB-Map. Check `ros2 topic info /merged_cloud --verbose` for competing publishers and confirm that the cloud is in the expected frame. It does not start the 2D Nav2 stack. The companion package also provides `pointcloud_to_pcd.launch.py` and `pcd_to_pointcloud.launch.py`. Check their file paths and topic defaults before use.

## Existing lab installations

The original hardware notes referred to the lab's EtherCAT master, XBot2 core and GUI server on the vision board. Follow the current lab operating procedure for those systems. The [historical setup notes](https://github.com/ADVRHumanoids/concert_nav2/blob/bd2e763510558c486b1a36bb908ff469952fa555/README.md#launch-ethercat-mster-to-communicate-with-the-board-on-the-real-robot) record workstation-specific paths and aliases. The old goal cancellation example there is incorrect.
