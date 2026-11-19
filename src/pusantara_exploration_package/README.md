# PUSANTARA autonomous frontier exploration (ROS 2 Humble)

This is an add-on ROS 2 Python package. It assumes SLAM publishes `/map`, TF provides `map -> base_link`, and Nav2 exposes `navigate_to_pose`. It sends no `/cmd_vel` or motor commands. Nav2 remains responsible for path planning and obstacle avoidance; the existing `cmd_vel_bridge` and `motion_manager` remain in the drive chain.

## Build

```bash
cd ~/vectra_ws
mkdir -p src/pusantara_exploration
# Copy the contents of this package into src/pusantara_exploration
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select pusantara_exploration
source install/setup.bash
```

## Start stack for mapping exploration

Terminal 1: robot hardware (existing)

```bash
source /opt/ros/humble/setup.bash
source ~/vectra_ws/install/setup.bash
export ROS_DOMAIN_ID=1   # use the domain configured for the robot on every terminal
ros2 launch pusantara_bringup robot.launch.py
```

Terminal 2: SLAM mapping (existing config)

```bash
source /opt/ros/humble/setup.bash
source ~/vectra_ws/install/setup.bash
export ROS_DOMAIN_ID=1
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/home/orin_nano/vectra_ws/config/slam.yaml
```

Terminal 3: Nav2 in mapping mode

Nav2's standard static-map localization launch is not suitable while SLAM is creating a new map. The current repository launch starts `map_server` + AMCL and requires an existing saved map. Use Nav2 SLAM bringup (if installed) instead, or create a dedicated mapping Nav2 launch that starts planner/controller/behavior/BT navigator and lifecycle manager but excludes map_server and AMCL. Do not run AMCL and slam_toolbox as competing `map -> odom` publishers.

Terminal 4: launch this package (disabled initially)

```bash
ros2 launch pusantara_exploration explore.launch.py start_on_launch:=false
```

Inspect topics and transforms, clear the area, place an operator within reach of the emergency stop, then enable:

```bash
ros2 topic pub --once /exploration/enable std_msgs/msg/Bool "{data: true}"
```

Pause:

```bash
ros2 topic pub --once /exploration/enable std_msgs/msg/Bool "{data: false}"
```

Status:

```bash
ros2 topic echo /exploration/status
```

Save the resulting SLAM map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/vectra_ws/maps/explored_area
```

## Safety / assumptions

- Verify `/scan`, `/map`, `/odom`, TF `map -> odom -> base_link`, and the single `/cmd_vel` publisher before enabling motors.
- The map subscriber uses transient-local QoS to receive the latest full OccupancyGrid from slam_toolbox.
- Tune `robot_radius` to the measured maximum footprint radius. Keep the footprint/costmap inflation consistent.
- The robot's existing motion manager is retained, but its current stop distance is 0.15 m; verify/update safety distances for the real chassis before any autonomous test.
- First test with drive wheels lifted or low-speed and an accessible physical e-stop, then in a small empty enclosure.
