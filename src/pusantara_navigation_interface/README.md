# Pusantara Navigation Interface (ROS 2 Humble)

Complete replacement package for `src/pusantara_navigation_interface`.

## Fixes in this build

- Expands `~` and environment variables **after** ROS launch argument prefixes, e.g. `params_file:=~/...`.
- Builds the Nav2 command with explicit absolute `map:=...` and `params_file:=...` arguments, matching the known-working manual launch command.
- Validates the selected map and Nav2 parameter file before starting.
- Apply Map starts Nav2 when stopped, and asks before restarting it when already running.
- Captures each managed launch process stdout/stderr in `~/.ros/pusantara/<process>.log`.
- Preserves the System, Maps & RViz, Waypoints, Exploration, and map-save functions.

## Install on the Jetson

Stop the currently running Navigation Interface and stop the Nav2 launch started by it. Keep your existing package backup outside `src`.

Extract this package so the result is:

`~/vectra_ws/src/pusantara_navigation_interface/`

Then build:

```bash
source /opt/ros/humble/setup.bash
cd ~/vectra_ws
colcon build --symlink-install --packages-select pusantara_navigation_interface
source ~/vectra_ws/install/setup.bash
ros2 run pusantara_navigation_interface navigation_interface
```

## Required config paths

`config/interface.yaml` defaults to:

- workspace: `~/vectra_ws`
- maps: `~/vectra_ws/maps`
- Nav2 parameters: `~/vectra_ws/src/pusantara_navigation/config/nav2_params.yaml`

The interface expands these paths to absolute paths before passing them to ROS 2 launch. If your Nav2 parameters file lives elsewhere, change `navigation_params_file` in `config/interface.yaml`.

## Diagnostics

When Nav2 is launched from this interface, inspect:

```bash
tail -n 150 ~/.ros/pusantara/navigation.log
```

Check lifecycle state:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /behavior_server
```

Expected state for all six managed nodes is `active [3]`.

**Important:** This package correction fixes the confirmed launch-argument path bug and the Apply Map behavior. The Nav2 lifecycle configuration itself is in `pusantara_navigation/launch/navigation.launch.py` and `config/nav2_params.yaml`; if Nav2 still fails activation, use the captured log to diagnose the remaining Nav2 configuration error rather than repeatedly activating nodes manually.
