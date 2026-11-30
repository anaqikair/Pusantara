"""Tkinter desktop control centre for Pusantara navigation (ROS 2 Humble)."""
import os
import re
import subprocess
import threading
import tkinter as tk
from tkinter import ttk, messagebox

import yaml

from .process_manager import ProcessManager
from .waypoint_manager import WaypointManager
from .map_manager import MapManager
from .map_manager import MapValidationError
from .ros_interface import RosWorker


def default_share_dir():
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory("pusantara_navigation_interface")


def default_config_path():
    return os.path.join(default_share_dir(), "config", "interface.yaml")


class NavigationInterface:
    def __init__(self, root):
        self.root = root
        root.title("Pusantara | Navigation Control")
        root.geometry("1080x740")
        root.minsize(920, 640)
        with open(default_config_path(), "r", encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream) or {}

        self.maps = MapManager(self.config.get("maps_directory", "~/vectra_ws/maps"))
        self.selected_map_path = None
        self.selected_map_info = None
        self.process_manager = ProcessManager(
            self.config["processes"], self.config.get("workspace", "~/vectra_ws")
        )
        self.waypoints = WaypointManager(self.config["waypoint_file"])
        self.ros = None
        try:
            self.ros = RosWorker()
            ros_status = "ROS 2 connected"
        except Exception as exc:
            ros_status = f"ROS 2 unavailable: {exc}"

        self.status_var = tk.StringVar(value=ros_status)
        self.map_details_var = tk.StringVar(value="No map selected")
        self._build_ui()
        self.refresh_waypoints()
        self.refresh_maps()
        self.refresh_processes()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self):
        header = ttk.Frame(self.root, padding=12)
        header.pack(fill="x")
        ttk.Label(
            header, text="PUSANTARA NAVIGATION",
            font=("TkDefaultFont", 17, "bold")
        ).pack(side="left")
        ttk.Label(header, textvariable=self.status_var).pack(side="right")

        tabs = ttk.Notebook(self.root)
        tabs.pack(fill="both", expand=True, padx=12, pady=8)
        self.system_tab = ttk.Frame(tabs, padding=12)
        self.map_tab = ttk.Frame(tabs, padding=12)
        self.waypoint_tab = ttk.Frame(tabs, padding=12)
        self.explore_tab = ttk.Frame(tabs, padding=12)
        tabs.add(self.system_tab, text="System")
        tabs.add(self.map_tab, text="Maps & RViz")
        tabs.add(self.waypoint_tab, text="Waypoints")
        tabs.add(self.explore_tab, text="Exploration")
        self._build_system_tab()
        self._build_map_tab()
        self._build_waypoint_tab()
        self._build_explore_tab()
        ttk.Label(
            self.root, textvariable=self.status_var, relief="sunken",
            anchor="w", padding=5
        ).pack(fill="x", side="bottom")

    def _build_system_tab(self):
        ttk.Label(
            self.system_tab, text="Managed ROS launch processes",
            font=("TkDefaultFont", 12, "bold")
        ).pack(anchor="w")
        self.process_rows = {}
        for key, item in self.config["processes"].items():
            row = ttk.Frame(self.system_tab, padding=6)
            row.pack(fill="x")
            ttk.Label(row, text=item.get("label", key), width=25).pack(side="left")
            state = tk.StringVar(value="Stopped")
            self.process_rows[key] = state
            ttk.Label(row, textvariable=state, width=22).pack(side="left")
            ttk.Button(
                row, text="Start", command=lambda k=key: self.start_process(k)
            ).pack(side="left", padx=3)
            ttk.Button(
                row, text="Stop", command=lambda k=key: self.stop_process(k)
            ).pack(side="left", padx=3)
        ttk.Button(
            self.system_tab, text="Stop all managed processes",
            command=self.stop_all
        ).pack(anchor="e", pady=12)
        ttk.Label(
            self.system_tab,
            text=("Each process is tracked by PID and process group. Stop sends "
                  "SIGINT first, then escalates only to that process group."),
            wraplength=900
        ).pack(anchor="w", pady=12)

    def _build_map_tab(self):
        ttk.Label(
            self.map_tab, text="Select a Nav2 map (ROS map_server YAML)"
        ).pack(anchor="w")
        map_row = ttk.Frame(self.map_tab)
        map_row.pack(fill="x", pady=5)
        self.map_var = tk.StringVar()
        self.map_combo = ttk.Combobox(
            map_row, textvariable=self.map_var, state="readonly"
        )
        self.map_combo.pack(side="left", fill="x", expand=True)
        self.map_combo.bind("<<ComboboxSelected>>", self.on_map_selected)
        ttk.Button(map_row, text="Refresh", command=self.refresh_maps).pack(
            side="left", padx=4
        )
        ttk.Button(
            map_row, text="Validate selected map",
            command=self.validate_selected_map
        ).pack(side="left")
        ttk.Label(
            self.map_tab, textvariable=self.map_details_var,
            justify="left", wraplength=950
        ).pack(anchor="w", pady=8)

        action_row = ttk.Frame(self.map_tab)
        action_row.pack(fill="x", pady=3)
        ttk.Button(
            action_row, text="Apply map to Nav2",
            command=self.update_nav_map
        ).pack(side="left")
        ttk.Button(
            action_row, text="Open maps folder",
            command=self.open_maps_folder
        ).pack(side="left", padx=6)
        ttk.Button(
            action_row, text="Open RViz2", command=self.open_rviz
        ).pack(side="left")
        ttk.Label(
            self.map_tab,
            text=("Applying a map starts Nav2 if it is stopped. If Nav2 is already "
                  "running, you will be asked before it is restarted. The chosen "
                  "YAML path is passed to navigation.launch.py as map:=..."),
            wraplength=950
        ).pack(anchor="w", pady=10)

        ttk.Separator(self.map_tab).pack(fill="x", pady=12)
        ttk.Label(
            self.map_tab,
            text="Save the currently published /map (SLAM or map_server)"
        ).pack(anchor="w")
        self.save_name = tk.StringVar(value="pusantara_map")
        save_row = ttk.Frame(self.map_tab)
        save_row.pack(anchor="w", pady=5)
        ttk.Entry(save_row, textvariable=self.save_name, width=35).pack(side="left")
        ttk.Button(save_row, text="Save map", command=self.save_map).pack(
            side="left", padx=6
        )
        ttk.Label(
            self.map_tab, text=f"Map directory: {self.maps.maps_directory}",
            wraplength=950
        ).pack(anchor="w", pady=5)

    def _build_waypoint_tab(self):
        left = ttk.Frame(self.waypoint_tab)
        left.pack(side="left", fill="both", expand=True)
        self.waypoint_list = tk.Listbox(left, height=18)
        self.waypoint_list.pack(fill="both", expand=True)
        controls = ttk.Frame(self.waypoint_tab, padding=(14, 0))
        controls.pack(side="right", fill="y")
        self.wp_name = tk.StringVar(value="Waypoint 1")
        self.wp_x = tk.StringVar(value="0.0")
        self.wp_y = tk.StringVar(value="0.0")
        self.wp_yaw = tk.StringVar(value="0.0")
        for label, var in [
            ("Name", self.wp_name), ("X (m)", self.wp_x),
            ("Y (m)", self.wp_y), ("Yaw (rad)", self.wp_yaw)
        ]:
            ttk.Label(controls, text=label).pack(anchor="w")
            ttk.Entry(controls, textvariable=var, width=22).pack(
                anchor="w", pady=(0, 7)
            )
        ttk.Button(
            controls, text="Add waypoint", command=self.add_waypoint
        ).pack(fill="x", pady=3)
        ttk.Button(
            controls, text="Remove selected", command=self.remove_waypoint
        ).pack(fill="x", pady=3)
        ttk.Button(
            controls, text="Send selected goal", command=self.send_selected_goal
        ).pack(fill="x", pady=3)
        ttk.Button(
            controls, text="Send all in order", command=self.send_waypoint_sequence
        ).pack(fill="x", pady=3)
        ttk.Label(
            controls, text=f"JSON: {self.waypoints.path}", wraplength=210
        ).pack(anchor="w", pady=12)

    def _build_explore_tab(self):
        ttk.Label(
            self.explore_tab, text="Exploration control",
            font=("TkDefaultFont", 13, "bold")
        ).pack(anchor="w")
        ttk.Label(
            self.explore_tab,
            text=("Start the configured exploration launch process from the "
                  "System tab, then enable or disable exploration here.")
        ).pack(anchor="w", pady=8)
        ttk.Button(
            self.explore_tab, text="Enable exploration",
            command=lambda: self.set_exploration(True)
        ).pack(anchor="w", pady=5)
        ttk.Button(
            self.explore_tab, text="Disable exploration",
            command=lambda: self.set_exploration(False)
        ).pack(anchor="w", pady=5)

    def _process_substitutions(self, key):
        if key == "navigation":
            if not self.selected_map_path and not self.validate_selected_map():
                raise RuntimeError("Select and validate a map before starting Nav2.")
            params_config = self.config.get(
                "navigation_params_file",
                "~/vectra_ws/src/pusantara_navigation/config/nav2_params.yaml"
            )
            params_file = os.path.realpath(
                os.path.expandvars(os.path.expanduser(params_config))
            )
            if not os.path.isfile(params_file):
                raise RuntimeError(
                    "Nav2 parameter file does not exist:\n" + params_file +
                    "\nSet navigation_params_file in config/interface.yaml."
                )
            return {"map_yaml": os.path.realpath(self.selected_map_path),
                    "params_file": params_file}
        if key == "slam":
            params_config = self.config.get("slam_params_file", "~/vectra_ws/config/slam.yaml")
            params_file = os.path.realpath(
                os.path.expandvars(os.path.expanduser(params_config))
            )
            if not os.path.isfile(params_file):
                raise RuntimeError("SLAM parameter file does not exist:\n" + params_file)
            return {"slam_params": params_file}
        if key == "rviz":
            configured = self.config.get("rviz_config", "").strip()
            rviz_config = (
                os.path.expandvars(os.path.expanduser(configured))
                if configured else os.path.join(
                    default_share_dir(), "config", "pusantara_navigation.rviz"
                )
            )
            if not os.path.isfile(rviz_config):
                raise RuntimeError(f"RViz config file does not exist: {rviz_config}")
            return {"rviz_config": rviz_config}
        return {}

    def start_process(self, key):
        try:
            self.process_manager.start(key, self._process_substitutions(key))
            self.status_var.set(f"Started {key}")
        except Exception as exc:
            messagebox.showerror("Start failed", str(exc))
        self.refresh_processes(schedule=False)

    def stop_process(self, key):
        try:
            self.process_manager.stop(key)
            self.status_var.set(f"Stopped {key}")
        except Exception as exc:
            messagebox.showerror("Stop failed", str(exc))
        self.refresh_processes(schedule=False)

    def stop_all(self):
        try:
            self.process_manager.stop_all()
            self.status_var.set("All managed processes stopped")
        except Exception as exc:
            messagebox.showerror("Stop failed", str(exc))
        self.refresh_processes(schedule=False)

    def refresh_processes(self, schedule=True):
        for key, info in self.process_manager.status().items():
            state = "Running" if info["running"] else "Stopped"
            if not info["running"] and info["exit_code"] not in (None, 0):
                state = f"Exited ({info['exit_code']})"
            self.process_rows[key].set(state)
        if schedule:
            self.root.after(1200, self.refresh_processes)

    def refresh_maps(self):
        paths = self.maps.discover()
        self.map_combo["values"] = paths
        if self.map_var.get() not in paths:
            self.map_var.set(paths[0] if paths else "")
        if paths:
            self.validate_selected_map(show_error=False)
        else:
            self.selected_map_path = None
            self.selected_map_info = None
            self.map_details_var.set(
                f"No .yaml/.yml maps found in {self.maps.maps_directory}"
            )

    def on_map_selected(self, _event=None):
        self.validate_selected_map(show_error=False)

    def validate_selected_map(self, show_error=True):
        path = self.map_var.get().strip()
        if not path:
            self.selected_map_path = None
            self.selected_map_info = None
            self.map_details_var.set("No map selected. Choose a map YAML file first.")
            return False
        try:
            info = self.maps.inspect(path)
            self.selected_map_path = info["yaml"]
            self.selected_map_info = info
            self.map_details_var.set(
                f"VALID MAP\nYAML: {info['yaml']}\nImage: {info['image']}\n"
                f"Resolution: {info['resolution']} m/cell | "
                f"Origin: {info['origin']} | Mode: {info['mode']}"
            )
            return True
        except MapValidationError as exc:
            self.selected_map_path = None
            self.selected_map_info = None
            self.map_details_var.set(f"INVALID MAP\n{exc}")
            if show_error:
                messagebox.showerror("Map validation failed", str(exc))
            return False

    def update_nav_map(self):
        """Start Nav2 with the selected map or restart its managed launch."""
        if not self.validate_selected_map():
            return

        nav = self.process_manager.processes.get("navigation")
        if nav is None:
            messagebox.showerror(
                "Map apply failed",
                "No 'navigation' process is configured in config/interface.yaml."
            )
            return

        if nav.running:
            if not messagebox.askyesno(
                "Restart Nav2?",
                "Nav2 is running. Stop and restart it with the selected map?"
            ):
                return
            try:
                self.process_manager.stop("navigation")
            except Exception as exc:
                messagebox.showerror("Could not stop Nav2", str(exc))
                self.refresh_processes(schedule=False)
                return

        try:
            substitutions = self._process_substitutions("navigation")
            self.process_manager.start("navigation", substitutions)
            log_path = os.path.join(
                os.path.expanduser("~"), ".ros", "pusantara", "navigation.log"
            )
            self.status_var.set(
                f"Nav2 launched with {os.path.basename(self.selected_map_path)}"
            )
            messagebox.showinfo(
                "Nav2 launch started",
                "Selected map was passed to navigation.launch.py:\n\n"
                f"{self.selected_map_path}\n\n"
                "Parameter file:\n"
                f"{substitutions['params_file']}\n\n"
                "Launch output log:\n"
                f"{log_path}\n\n"
                "A started launch process does not guarantee all lifecycle nodes "
                "are active. Verify with ros2 lifecycle get /map_server and "
                "ros2 lifecycle get /controller_server."
            )
        except Exception as exc:
            self.status_var.set("Failed to start Nav2")
            messagebox.showerror("Map apply failed", str(exc))
        self.refresh_processes(schedule=False)

    def open_maps_folder(self):
        subprocess.Popen(
            ["xdg-open", str(self.maps.maps_directory)], start_new_session=True
        )

    def open_rviz(self):
        self.start_process("rviz")

    def save_map(self):
        name = self.save_name.get().strip()
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            messagebox.showwarning(
                "Invalid map name",
                "Use only letters, numbers, underscore, and hyphen."
            )
            return
        target = str(self.maps.maps_directory / name)
        if os.path.exists(target + ".yaml") or os.path.exists(target + ".pgm"):
            if not messagebox.askyesno(
                "Overwrite map?", f"A map named {name} already exists. Overwrite it?"
            ):
                return

        def worker():
            try:
                result = subprocess.run(
                    ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", target],
                    capture_output=True, text=True, timeout=120, check=False
                )
                if result.returncode != 0:
                    detail = (
                        result.stderr or result.stdout
                        or "map_saver_cli returned a non-zero exit code"
                    ).strip()
                    raise RuntimeError(detail)
                yaml_file = target + ".yaml"
                if not os.path.isfile(yaml_file):
                    raise RuntimeError(
                        "map_saver_cli exited successfully but did not create YAML."
                    )
                self.root.after(0, lambda: self._map_saved(yaml_file))
            except Exception as exc:
                self.root.after(
                    0, lambda e=str(exc): messagebox.showerror("Map save failed", e)
                )

        self.status_var.set("Saving map from /map ...")
        threading.Thread(target=worker, daemon=True).start()

    def _map_saved(self, yaml_file):
        self.refresh_maps()
        self.map_var.set(yaml_file)
        self.validate_selected_map(show_error=False)
        self.status_var.set(f"Map saved: {yaml_file}")

    def add_waypoint(self):
        try:
            self.waypoints.add(
                self.wp_name.get(), float(self.wp_x.get()),
                float(self.wp_y.get()), float(self.wp_yaw.get())
            )
            self.refresh_waypoints()
        except Exception as exc:
            messagebox.showerror("Waypoint error", str(exc))

    def remove_waypoint(self):
        selected = self.waypoint_list.curselection()
        if selected:
            self.waypoints.remove(selected[0])
            self.refresh_waypoints()

    def refresh_waypoints(self):
        self.waypoint_list.delete(0, tk.END)
        for i, wp in enumerate(self.waypoints.waypoints):
            self.waypoint_list.insert(
                tk.END,
                f"{i + 1}. {wp['name']}  x={wp['x']:.2f} "
                f"y={wp['y']:.2f} yaw={wp['yaw']:.2f}"
            )

    def _send_goal(self, wp):
        if not self.ros:
            messagebox.showerror(
                "ROS unavailable", "The ROS 2 node did not initialize."
            )
            return
        try:
            self.ros.node.send_goal(wp["x"], wp["y"], wp["yaw"])
            self.status_var.set(f"Goal submitted: {wp['name']}")
        except Exception as exc:
            messagebox.showerror("Goal failed", str(exc))

    def send_selected_goal(self):
        selected = self.waypoint_list.curselection()
        if selected:
            self._send_goal(self.waypoints.waypoints[selected[0]])

    def send_waypoint_sequence(self):
        messagebox.showinfo(
            "Waypoint sequence",
            "Sequential execution is not enabled in this build. "
            "Send individual waypoints to avoid overlapping Nav2 goals."
        )

    def set_exploration(self, enabled):
        if not self.ros:
            messagebox.showerror(
                "ROS unavailable", "The ROS 2 node did not initialize."
            )
            return
        try:
            self.ros.node.set_exploration(enabled)
            self.status_var.set(
                "Exploration enable requested" if enabled
                else "Exploration disable requested"
            )
        except Exception as exc:
            messagebox.showerror("Exploration command failed", str(exc))

    def on_close(self):
        if messagebox.askyesno(
            "Exit", "Stop all processes started by this interface and exit?"
        ):
            self.stop_all()
            if self.ros:
                self.ros.close()
            self.root.destroy()


def main():
    root = tk.Tk()
    try:
        NavigationInterface(root)
    except Exception as exc:
        messagebox.showerror("Navigation interface failed", str(exc))
        raise
    root.mainloop()


if __name__ == "__main__":
    main()
