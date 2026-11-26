"""Launch profiles and dynamic executable discovery for the sourced ROS overlay."""
import subprocess
from pathlib import Path

PROFILES = {
    "Robot hardware bringup": ["ros2","launch","pusantara_bringup","robot.launch.py"],
    "Navigation (saved map / AMCL)": ["ros2","launch","pusantara_navigation","navigation.launch.py"],
    "Navigation (SLAM map source)": ["ros2","launch","pusantara_navigation","navigation_slam.launch.py"],
    "Frontier exploration": ["ros2","launch","pusantara_exploration","explore.launch.py","start_on_launch:=false"],
    "SLAM Toolbox": ["ros2","launch","slam_toolbox","online_async_launch.py",
        "slam_params_file:="+str(Path.home()/"vectra_ws"/"config"/"slam.yaml")],
}

def discover_executables(env=None):
    try:
        r = subprocess.run(["ros2","pkg","executables"], text=True,
            capture_output=True, timeout=10, env=env, check=False)
        pairs = []
        for line in r.stdout.splitlines():
            bits = line.split()
            if len(bits) >= 2:
                pairs.append((bits[0], bits[1]))
        return sorted(set(pairs)), r.stderr.strip()
    except Exception as exc:
        return [], str(exc)

def rviz_config():
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory("pusantara_control_center")) /
                "rviz" / "control_center.rviz")
