# PUSANTARA Control Center V2

A new compact PyQt5 ROS 2 control interface for the PUSANTARA robot. It is separate from `pusantara_admin` and the earlier Control Center package.

## Features
- Compact 1024x600-friendly interface: NODES, NAVIGATION, LOGS.
- Discovers ROS 2 executables only from packages under `~/vectra_ws/src`.
- Individual `ros2 run` start controls, with duplicate prevention for processes launched by this application.
- Launch-file discovery for workspace packages.
- Process PID display and app-owned process shutdown (SIGINT, then TERM/KILL fallback).
- Per-process stdout/stderr log capture.
- Optional parameter inspection for a running ROS node.
- Nav2 launch with selectable map YAML and params YAML.
- RViz2 with SetInitialPose and 2D Goal Pose tools.
- Save current localized pose as Home or a named waypoint; send a saved waypoint to Nav2.
- Waypoints persist at `~/.ros/pusantara_control_center_v2/waypoints.json`.

## Install on Jetson (ROS 2 Humble)
Copy this package folder into `~/vectra_ws/src/` so that `package.xml` is at:
`~/vectra_ws/src/pusantara_control_center_v2/package.xml`

Install dependencies:
```bash
sudo apt update
sudo apt install -y python3-pyqt5 python3-psutil ros-humble-rviz2
```

Build:
```bash
cd ~/vectra_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select pusantara_control_center_v2
source install/setup.bash
```

Run (use same ROS environment/domain as the robot):
```bash
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run pusantara_control_center_v2 control_center_v2
```

If your workspace is not `~/vectra_ws`, set `PUSANTARA_WS=/path/to/workspace` before launching.

## Navigation workflow
1. Start robot bringup and required sensors/TF using your existing launch setup.
2. In NAVIGATION, select a valid map YAML and Nav2 params YAML, then START NAV2.
3. Open RVIZ2. Use **2D Pose Estimate / SetInitialPose** to set the robot's initial pose in the map.
4. Use **2D Goal Pose** in RViz for a one-off manual goal.
5. Once `/amcl_pose` is publishing, press **SET CURRENT POSE AS HOME** or save a named waypoint.
6. Select a saved destination and press **GO**. Nav2's `navigate_to_pose` action receives the goal.

## Important behavior and limitations
- Duplicate prevention is for processes launched through this application. The app does not silently kill processes started in other terminals.
- The process manager tracks the command process group it created. Stopping a launch file sends SIGINT to that process group, allowing ROS launch to shut down its child processes.
- The optional pose bridge subscribes to `/amcl_pose` and `/odom`. `/amcl_pose` is preferred for map-frame waypoints. `/odom` is shown as a fallback and requires confirmation because odom coordinates may not be map coordinates.
- RViz and Nav2 are launched as separate managed processes/windows, not embedded in the Qt window.
- Parameter inspection reads live parameters. Node-specific parameter names are discovered at runtime; use the Arguments field to pass supported ROS parameters at startup.
- Colour detector defaults to `colour:=red`; confirm its other parameter names using live parameter inspection before overriding them.
- No runtime test against your Jetson hardware is claimed. Validate navigation with the robot safely supported/clear of obstacles before sending goals.
- This is not a safety-rated emergency stop. Use the robot's physical stop/power isolation for emergencies.
