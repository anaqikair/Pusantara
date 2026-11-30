"""JSON waypoint persistence with atomic writes."""
import json
import os
import tempfile


class WaypointManager:
    def __init__(self, path):
        self.path = os.path.expanduser(os.path.expandvars(path))
        self.waypoints = []
        self.load()

    def load(self):
        if not os.path.isfile(self.path):
            self.waypoints = []
            return self.waypoints
        with open(self.path, "r", encoding="utf-8") as stream:
            data = json.load(stream)
        if not isinstance(data, list):
            raise ValueError("Waypoint JSON root must be a list")
        for item in data:
            self._validate(item)
        self.waypoints = data
        return self.waypoints

    @staticmethod
    def _validate(item):
        if not isinstance(item, dict) or not all(
            key in item for key in ("name", "x", "y", "yaw")
        ):
            raise ValueError("Each waypoint requires name, x, y, yaw")
        for key in ("x", "y", "yaw"):
            if not isinstance(item[key], (int, float)):
                raise ValueError(f"Waypoint {key} must be numeric")

    def add(self, name, x, y, yaw):
        item = {"name": str(name), "x": float(x), "y": float(y), "yaw": float(yaw)}
        self._validate(item)
        self.waypoints.append(item)
        self.save()

    def remove(self, index):
        del self.waypoints[index]
        self.save()

    def save(self):
        directory = os.path.dirname(self.path)
        os.makedirs(directory, exist_ok=True)
        fd, temp_path = tempfile.mkstemp(
            prefix=".waypoints-", suffix=".json", dir=directory
        )
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(self.waypoints, stream, indent=2)
                stream.write("\n")
            os.replace(temp_path, self.path)
        except Exception:
            try:
                os.unlink(temp_path)
            except OSError:
                pass
            raise
