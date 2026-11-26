# Pusantara RViz2 panel

Build with ROS 2 Humble and RViz2 development dependencies:

```bash
sudo apt install ros-humble-rviz-common ros-humble-pluginlib
cd ~/vectra_ws
colcon build --symlink-install --packages-select pusantara_navigation_rviz_panel
source install/setup.bash
```

In RViz2, open **Panels → Add New Panel**, then select `PusantaraNavigationPanel`.

The panel publishes `std_msgs/msg/Bool` to `/exploration/enable`; `true` enables and `false` disables. It does not launch or terminate processes. Use the desktop app's managed process controls for that.
