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

## Topics

`/wheel_states` → `wheel_odometry` → `/wheel_odom` → AMCL (+ `/scan`) → `/localized_odom`

`/cmd_vel_raw` (field frame) → `field_centric_node`, using `/odom` → `/cmd_vel` (robot frame) → Gazebo planar move plugin.

## Note

`launch/holonomic_controller.py` is not installed or used by the launch files. It needs the `hb_interfaces` and `linkattacher_msgs` packages, which are not in this repo.
