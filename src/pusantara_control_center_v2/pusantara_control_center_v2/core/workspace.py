import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from dataclasses import dataclass

@dataclass
class Executable:
    package: str
    executable: str
    category: str

CATEGORY_RULES = [
    ("Navigation", ("navigation", "exploration", "slam", "map", "nav2", "tf2")),
    ("Sensors", ("lidar", "laser", "imu", "odometry", "bno055", "camera", "esp32", "dht")),
    ("AI / Vision", ("yolo", "colour", "color", "mold", "apriltag", "person_follower")),
    ("Robot Control", ("serial", "motion", "cmd_vel", "bridge", "bringup")),
    ("Interaction", ("tts", "speech", "qwen", "visitor", "face")),
    ("Demos & Apps", ("quiz", "batik", "heritage", "keris", "cavecare", "admin", "demo")),
]

def category_for(package, executable):
    haystack = (package + " " + executable).lower()
    for category, terms in CATEGORY_RULES:
        if any(term in haystack for term in terms):
            return category
    return "Demos & Apps"

def workspace_root():
    return Path(os.environ.get("PUSANTARA_WS", str(Path.home() / "vectra_ws"))).expanduser()

def discover_workspace_packages():
    src = workspace_root() / "src"
    packages = set()
    if not src.exists():
        return packages
    for manifest in src.glob("*/package.xml"):
        try:
            root = ET.parse(str(manifest)).getroot()
            name = root.findtext("name")
            if name:
                packages.add(name.strip())
        except Exception:
            continue
    return packages

def discover_executables():
    own = discover_workspace_packages()
    found = []
    if not own:
        return found
    try:
        import subprocess
        result = subprocess.run(
            ["ros2", "pkg", "executables"],
            capture_output=True, text=True, timeout=12,
            env=os.environ.copy()
        )
        for line in result.stdout.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0] in own:
                found.append(Executable(parts[0], parts[1], category_for(parts[0], parts[1])))
    except Exception:
        pass
    return sorted(found, key=lambda x: (x.category.lower(), x.package, x.executable))

def launch_files():
    result = []
    src = workspace_root() / "src"
    if not src.exists():
        return result
    for path in src.glob("*/launch/*.launch.py"):
        pkg = path.parent.parent.name
        if pkg in discover_workspace_packages():
            result.append((pkg, path.name, str(path)))
    return sorted(result)
