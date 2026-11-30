# PUSANTARA RViz Waypoint Mission

This is a self-contained ROS 2 Humble companion package for the existing
`pusantara_navigation_interface`. It does not overwrite your existing package.
It listens to RViz2 `Publish Point` clicks on `/clicked_point`, stores points
in order, and sends one Nav2 `NavigateToPose` action at a time.

## 1. Install

Copy `pusantara_rviz_waypoints` into `~/vectra_ws/src/`:

```bash
cd ~/vectra_ws
colcon build --symlink-install --packages-select pusantara_rviz_waypoints
source install/setup.bash
```

Dependencies expected from your ROS 2 Humble installation:
`rclpy`, `geometry_msgs`, `nav2_msgs`, `action_msgs`, and Tkinter.

## 2. Configure RViz2

- Set **Global Options -> Fixed Frame** to `map`.
- Add/select the **Publish Point** tool.
- Its topic must be `/clicked_point`.
- Do not use `2D Goal Pose` to collect points; that tool submits a navigation goal.

The provided `config/rviz_waypoint_tools.yaml` is a reference snippet. Merge the
PublishPoint tool into your existing RViz config rather than replacing your
whole RViz config.

## 3. Run

Terminal 1: start your normal Nav2 launch/interface and wait until Nav2 is active.

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
source ~/vectra_ws/install/setup.bash
ros2 run pusantara_rviz_waypoints waypoint_interface
```

Open the Waypoint Mission window. In RViz choose **Publish Point** and click
the map. Every click is appended to the ordered list and saved automatically
to `~/.ros/pusantara_waypoints.json`.

Press **START MISSION** to navigate through the list in order. The next goal
is sent only after the previous goal reports `SUCCEEDED`. Use **CANCEL MISSION**
to cancel the active Nav2 goal and stop the sequence.

## 4. Verify the topic

```bash
ros2 topic info /clicked_point
ros2 topic echo /clicked_point
ros2 action info /navigate_to_pose
```

## Safety / frame notes

- Points are accepted only when their message frame is `map`. Set RViz Fixed
  Frame to `map` before clicking.
- This package uses yaw=0 for points because RViz Publish Point publishes a
  position, not a desired heading. If heading control is needed, add an
  orientation-selection step in the UI.
- Keep a physical emergency stop available. A successful Nav2 action result
  does not replace obstacle-clearance or safety checks.
- Test first with the robot raised or in a clear, low-speed area.
- The companion window runs alongside the existing navigation interface; it
  does not modify its current manual coordinate entry or single-goal behavior.
