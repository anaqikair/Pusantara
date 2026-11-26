# PUSANTARA Control Center

A new standalone PyQt5 ROS 2 Humble package. It does not import or launch the
legacy `pusantara_admin.admin_console`.

## Architecture

- `ui/main_window.py`: Overview, Navigation, Exploration, Subsystems, ROS Nodes,
  and Processes & Logs screens.
- `core/ros_bridge.py`: ROS graph discovery, `/exploration/enable`,
  `/exploration/status`, Nav2 `navigate_to_pose`, and `/initialpose`.
- `core/process_manager.py`: subprocess lifecycle for process groups created by
  this app only, with per-process logs.
- `core/workspace.py`: repository launch profiles and live executable discovery.
- `rviz/control_center.rviz`: map, robot model, TF, LiDAR, paths, initial-pose
  and goal tools.

## Repository integration

Profiles are grounded in the current repository:
- `pusantara_bringup/robot.launch.py`
- `pusantara_navigation/navigation.launch.py`
- `pusantara_navigation/navigation_slam.launch.py`
- `pusantara_exploration/explore.launch.py`
- `pusantara_exploration/frontier_explorer`

Exploration controls: `/exploration/enable` (`std_msgs/Bool`) and status
`/exploration/status` (`std_msgs/String`). The explorer uses Nav2's
`navigate_to_pose` action. Navigation goals use `nav2_msgs/action/NavigateToPose`.
Initial pose publishes `geometry_msgs/PoseWithCovarianceStamped` to `/initialpose`.

## Install on Jetson

```bash
sudo apt update
sudo apt install -y python3-pyqt5 python3-psutil ros-humble-rviz2
cd ~/vectra_ws
# Copy this package directory into ~/vectra_ws/src/pusantara_control_center
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select pusantara_control_center
source install/setup.bash
ros2 run pusantara_control_center control_center
```

Run from a terminal with the same ROS_DOMAIN_ID, RMW_IMPLEMENTATION,
CycloneDDS settings and workspace overlay as your robot.

## Operating sequence

1. Start Robot hardware bringup.
2. For saved-map localization, start Navigation (saved map / AMCL).
3. Open RViz map. Use 2D Pose Estimate and 2D Goal Pose tools.
4. For SLAM, run SLAM Toolbox and Navigation (SLAM map source), not saved-map
   AMCL/map_server at the same time.
5. Launch Frontier exploration after a valid `/map` and Nav2 action server exist.
   It starts disabled (`start_on_launch:=false`); use Enable/Pause buttons.

RViz is launched in its own managed window, not embedded into Qt. The Qt
navigation tab also offers coordinate-based goals and initial-pose publishing.

## Process ownership and safety

The GUI never uses `pkill`, `killall`, or process-name matching. It signals only
process groups that it started: SIGINT, then SIGTERM, then SIGKILL after timeout.
Other ROS nodes remain untouched and are observable only. A GUI stop button is
not a safety-rated emergency stop; retain an independent hardware safety path.

## Boundaries of this core version

- No camera/LiDAR visualizer, teleoperation, motor command publisher, or E-stop.
- Sensor freshness/IMU calibration checks are planned for a later pass.
- The SLAM profile assumes `~/vectra_ws/config/slam.yaml`; change it in
  `core/workspace.py` if needed.
- Starting a profile while equivalent nodes are already running externally may
  create duplicates; inspect the ROS graph first.
