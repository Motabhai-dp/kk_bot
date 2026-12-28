# kk_bot

A three-wheeled holonomic robot, simulated in Gazebo and driven field-centric with a gamepad or keyboard.

Tested with ROS 2 Humble on Ubuntu 22.04.

## What has been built

1. Fixed the mesh paths and missing model paths, so the robot and worlds load on any machine.
2. Gamepad control: `joy_node` + `teleop_twist_joy` + field-to-robot coordinate conversion.
3. 2D LiDAR on the robot (`description/main_core_scaled.xacro`).
4. Mapping with `slam_toolbox`, saved as `.pgm` + `.yaml`.
5. Localisation on the saved map with AMCL.
6. Wheel odometry for the 120 degree base, corrected by the LiDAR.
7. Drift monitor with true, corrected and wheel-only paths in RViz.
8. Indoor world with walls, furniture, columns and a loop to follow.
9. Autonomous A-to-B navigation with Nav2, plus a random-goal test.

## Setup

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-rviz2 ros-humble-joy ros-humble-teleop-twist-joy ros-humble-teleop-twist-keyboard \
  ros-humble-joint-state-publisher ros-humble-slam-toolbox ros-humble-nav2-map-server \
  ros-humble-nav2-amcl ros-humble-nav2-lifecycle-manager

mkdir -p ~/kk_ws/src
git clone https://github.com/Motabhai-dp/kk_bot.git ~/kk_ws/src/kk_bot
```

The default world, `indoor.world`, is a 24 x 20 m indoor space with interior walls, furniture, columns and a 16 x 8 m yellow loop to follow. The older `mod_race_2.world` needs the `construction_cone` model:

```bash
mkdir -p ~/.gazebo/models
curl -L http://models.gazebosim.org/construction_cone/model.tar.gz | tar -xz -C ~/.gazebo/models
```

Build:

```bash
cd ~/kk_ws
source /opt/ros/humble/setup.bash
colcon build
```

## Step by step

Run this first in **every** terminal:

```bash
source /opt/ros/humble/setup.bash && source ~/kk_ws/install/setup.bash
```

### 0. Clear old processes and build

```bash
pkill -f 'ros2 launch kk_bot'
pkill -f 'gzserver|gzclient|rviz2|joy_node|drift_monitor'
cd ~/kk_ws && colcon build
```

`pkill` stops every matching process on the machine; unsaved mapping is lost.

### 1. Make the map

| Terminal | Command |
| --- | --- |
| 1: simulation (wait for the robot) | `ros2 launch kk_bot sim.launch.py` |
| 2: controller | `ros2 launch kk_bot my_holo_control.py` |
| 3: mapping | `ros2 launch kk_bot mapping.launch.py` |
| 4: RViz | `rviz2 -d ~/kk_ws/src/kk_bot/config/nav.rviz --ros-args -p use_sim_time:=true` |

Hold **R1** and drive one slow lap of the yellow loop. With mapping still running, save the map in terminal 5:

```bash
mkdir -p ~/kk_maps
ros2 run nav2_map_server map_saver_cli -f ~/kk_maps/big_map --ros-args -p use_sim_time:=true
```

Saving under an existing name overwrites it. A map only matches the world it was made in.

A successful save prints `Map saved successfully`. `Failed to spin map subscription` means no `/map` arrived: check that mapping (terminal 3) is still running and the simulation is up, then save again. `ros2 topic info /map` should show `Publisher count: 1`.

### 2. Localise on the map

Press Ctrl+C in terminals 1 and 3 (keep the controller; restart RViz if you like). Then:

| Terminal | Command |
| --- | --- |
| 1: simulation again | `ros2 launch kk_bot sim.launch.py` |
| 3: localisation | `ros2 launch kk_bot localization.launch.py map:=$HOME/kk_maps/big_map.yaml` |
| 5: drift monitor | `ros2 run kk_bot drift_monitor.py` |

If the robot is not at the start point, set it with **2D Pose Estimate** in RViz.

### 3. Check

```bash
ros2 topic hz /scan                                   # LiDAR
ros2 topic echo /localized_odom --field pose.pose     # corrected position
ros2 topic echo /wheel_odom --field pose.pose         # wheels only
```

In RViz: green = true path, blue = LiDAR-corrected, orange = wheels only. The comparison is valid only if mapping began at the start point.

To use another world, add `world:=/full/path/to/file.world` to the simulation command.

## Autonomous navigation (Nav2)

With the simulation running and a saved map of the current world (stop mapping and `localization.launch.py` first; this starts localisation itself):

```bash
ros2 launch kk_bot navigation.launch.py map:=$HOME/kk_maps/big_map.yaml
rviz2 -d ~/kk_ws/src/kk_bot/config/nav.rviz --ros-args -p use_sim_time:=true
```

In RViz, click **2D Goal Pose** and drag on the destination. Do not hold **R1** while it drives. Restart the simulation before this step so the robot starts where the map begins, or set it with **2D Pose Estimate**.

Random A-to-B test (the number is how many trips):

```bash
ros2 run kk_bot random_goals.py 3
```

Goals are drawn from free space at least 0.8 m from walls. Settings are in `config/nav2.yaml`.

## Controls

Hold **R1** (button 5) while moving the sticks.

| Input | Action | Max |
| --- | --- | --- |
| Left stick | Move | 0.5 m/s |
| Right stick, left/right | Turn | 1.0 rad/s |

Button numbers differ between controllers. If R1 does nothing, find your button with `ros2 topic echo /joy --field buttons` and set `enable_button` in `launch/my_holo_control.py`, then rebuild.

### Keyboard

With the controller launch running (it provides `field_centric_node`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_raw
```

Use the shifted keys (`J`, `L` and so on) to strafe.

## How it works

A 360 degree LiDAR (0.10 to 8 m, 7 Hz, 429 points per turn, matching the hardware LiDAR) publishes `/scan`; its rays are visible in Gazebo.

### Wheel odometry

`wheel_odometry.py` (started by `sim.launch.py`) computes odometry from the three wheel speeds on `/wheel_states` and publishes `/wheel_odom` and the `odom` to `base_footprint` transform. AMCL corrects its drift with the LiDAR; the corrected pose is on `/localized_odom`.

Gazebo's wheels do not turn, so encoder speeds are simulated from the true motion, with per-wheel scale error and noise (`wheel_scale_error`, `wheel_noise`). On hardware set `simulate_encoders:=false`, publish real speeds, and calibrate `wheel_radius` and `base_radius`. `/odom` is Gazebo's ground truth.

## Results

Measured in simulation, in test runs. Sizes are in metres, X x Y. A 2D LiDAR does not measure height.

### Robot position: actual vs perceived

Error from Gazebo's true position.

| Source | World / LiDAR | Mode | At lap end | Average | Worst |
| --- | --- | --- | --- | --- | --- |
| Wheel odometry only | Small, 12 m | Localisation | 168 cm | - | 168 cm |
| Wheel + LiDAR | Small, 12 m | Localisation | 6.3 cm | 3.7 cm | 7.0 cm |
| Wheel odometry only | Big, 8 m | Mapping | 91 cm | - | - |
| Wheel + LiDAR | Big, 8 m | Mapping | 2.2 cm | 7.5 cm | 13.1 cm |
| LiDAR only | - | - | not measured | not measured | not measured |

Nav2 goals (last random run, wheel + LiDAR): finished within 1 to 11 cm of the goal.

### Objects: actual vs seen by LiDAR

From the saved `big_map`. Offset is the difference in centre position.

| Object | Actual size | Seen size | Offset |
| --- | --- | --- | --- |
| Island | 8.00 x 3.20 | 8.05 x 3.30 | 7 cm |
| Cabinet | 1.80 x 3.60 | 1.85 x 3.75 | 7 cm |
| Desk | 3.20 x 1.80 | 3.40 x 1.90 | 2 cm |
| Shelf | 6.00 x 1.40 | 6.20 x 1.50 | 2 cm |
| Sofa | 2.00 x 4.40 | 2.05 x 4.55 | 9 cm |
| Crate | 1.40 x 1.40 | 1.45 x 1.50 | 4 cm |
| Partition north | 0.40 x 4.00 | 0.60 x 4.05 | 5 cm |
| Partition south | 0.40 x 2.80 | 0.60 x 2.90 | 2 cm |
| Pillar A | 0.80 x 0.80 | 0.80 x 0.90 | 10 cm |
| Pillar B | 0.80 x 0.80 | 0.85 x 0.90 | 10 cm |
| Alcove east | 2.50 x 0.20 | 2.35 x 0.40 | 4 cm |
| Alcove west | 2.50 x 0.20 | 2.40 x 0.30 | 17 cm |
| Room NW wall | 0.20 x 2.80 | 0.40 x 2.85 | 5 cm |
| South stub | 0.20 x 2.40 | 0.40 x 2.50 | 2 cm |
| Corner A | 2.40 x 0.20 | 2.40 x 0.25 | 10 cm |
| Corner B | 0.20 x 1.40 | 0.40 x 0.10 | partly seen |
| Box west | 1.00 x 1.00 | 1.05 x 1.10 | 7 cm |
| Bench east | 1.40 x 0.60 | 1.55 x 0.65 | 2 cm |
| Stack A | 1.20 x 1.20 | 1.20 x 0.10 | one face only |
| Stack B | 1.60 x 0.80 | 1.65 x 0.80 | 4 cm |
| Locker | 0.80 x 1.40 | 0.85 x 1.50 | 10 cm |
| Column 1 | 0.60 x 0.60 | 0.60 x 0.60 | 10 cm |
| Column 2 | 0.80 x 0.80 | 0.90 x 0.75 | 7 cm |
| Column 3 | 0.50 x 0.50 | 0.60 x 0.50 | 9 cm |
| Column 4 | 1.00 x 1.00 | 0.90 x 1.05 | 7 cm |
| Column 5 | 0.60 x 0.60 | 0.60 x 0.65 | 10 cm |
| Table legs (4) | 0.15 x 0.15 | 0.15-0.20 x 0.25 | 7-10 cm |

### Outer walls

| Wall | Actual length | Seen length |
| --- | --- | --- |
| South | 24.4 | 23.55 |
| North | 24.4 | 21.75 |
| West | 20.0 | 12.95 |
| East | 20.0 | 16.25 |

Seen length is the extent recorded on the map.

### Map accuracy

The saved `big_map` compared with the world file.

| Metric | Value |
| --- | --- |
| Mean distance of mapped wall pixels from the true surface | 5.1 cm |
| RMSE | 6.4 cm |
| 95th percentile | 12.5 cm |
| Pixels within 10 cm | 86.2% |

## Node graph

Autonomous navigation mode (internal Nav2 topics left out):

```
gazebo ──/scan (lidar_plugin)──────────► amcl, local_costmap, global_costmap
   │
   └────/odom (ground truth)───────────► wheel_odometry
                                           │ /wheel_states (simulated, loops back)
                                           ├─/wheel_odom ──► bt_navigator, velocity_smoother
                                           ├─TF odom→base_footprint
                                           └─/localized_odom

map_server ──/map──► amcl, global_costmap
amcl ──TF map→odom, /amcl_pose

RViz ──/goal_pose──► bt_navigator
                        │ (actions)
                        ├─► planner_server ──/plan──► controller_server
                        ├─► smoother_server
                        └─► behavior_server ──/cmd_vel──► gazebo
controller_server ──/cmd_vel_nav──► velocity_smoother ──/cmd_vel──► gazebo
```

Joystick mode:

```
joy_node ──/joy──► teleop_twist_joy ──/cmd_vel_raw──► field_centric_node (+ /odom) ──/cmd_vel──► gazebo
```

In mapping mode `slam_toolbox` replaces `map_server` and `amcl`: it reads `/scan` and publishes `/map` and TF `map→odom`.

## Topics

| Topic | Publisher | What it carries |
| --- | --- | --- |
| `/scan` | `lidar_plugin` | LiDAR scan |
| `/odom` | Gazebo planar move | True pose |
| `/wheel_states` | `wheel_odometry` | Simulated wheel speeds |
| `/wheel_odom` | `wheel_odometry` | Wheel-only odometry |
| `/localized_odom` | `wheel_odometry` | Position corrected on the map |
| `/map` | `map_server` or `slam_toolbox` | Occupancy grid |
| `/amcl_pose` | `amcl` | Position estimate with uncertainty |
| `/goal_pose` | RViz | Destination |
| `/plan` | `planner_server` | Planned path |
| `/cmd_vel_nav` | `controller_server` | Velocity before smoothing |
| `/cmd_vel` | Nav2 or `field_centric_node` | Velocity to the robot |
| `/cmd_vel_raw` | teleop | Stick input, world frame |
| `/joy` | `joy_node` | Controller input |
| `/joint_states` | `joint_state_publisher` | Wheel joints |
| `/robot_description` | `robot_state_publisher` | Robot model |
| `/tf`, `/tf_static` | several | Coordinate frames |
| `/path_true`, `/path_estimated`, `/path_wheel` | `drift_monitor` | Paths for comparison |

For the live graph, with the system running: `ros2 topic list -t`, `ros2 node list` or `rqt_graph`.

## Note

`launch/holonomic_controller.py` is not installed or used by the launch files. It needs the `hb_interfaces` and `linkattacher_msgs` packages, which are not in this repo.
