import json
import os
import threading
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
from pathlib import Path

import rclpy
from .ros_node import WaypointNode


class WaypointInterface:
    def __init__(self, root):
        self.root = root
        self.root.title("PUSANTARA | RViz Waypoint Mission")
        self.root.geometry("760x540")
        self.root.minsize(640, 440)
        self.waypoints = []
        self.path = Path.home() / ".ros" / "pusantara_waypoints.json"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._load()
        self._build()
        self.node = WaypointNode(self._point_received, self._status_received, self._mission_done)
        self.spin_thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.spin_thread.start()
        self._refresh()

    def _build(self):
        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="RVIZ WAYPOINT MISSION", font=("TkDefaultFont", 16, "bold")).pack(anchor="w")
        ttk.Label(outer, text="In RViz2 choose Publish Point, then click the map to append ordered waypoints.").pack(anchor="w", pady=(4, 10))
        self.listbox = tk.Listbox(outer, height=15)
        self.listbox.pack(fill="both", expand=True)
        row = ttk.Frame(outer)
        row.pack(fill="x", pady=8)
        ttk.Button(row, text="Rename", command=self.rename).pack(side="left", padx=3)
        ttk.Button(row, text="Remove", command=self.remove).pack(side="left", padx=3)
        ttk.Button(row, text="Move up", command=lambda: self.move(-1)).pack(side="left", padx=3)
        ttk.Button(row, text="Move down", command=lambda: self.move(1)).pack(side="left", padx=3)
        ttk.Button(row, text="Clear all", command=self.clear).pack(side="left", padx=3)
        runrow = ttk.Frame(outer)
        runrow.pack(fill="x")
        self.start_btn = ttk.Button(runrow, text="START MISSION", command=self.start)
        self.start_btn.pack(side="left", padx=3)
        self.cancel_btn = ttk.Button(runrow, text="CANCEL MISSION", command=self.cancel, state="disabled")
        self.cancel_btn.pack(side="left", padx=3)
        self.status = tk.StringVar(value="Waiting for RViz /clicked_point…")
        ttk.Label(outer, textvariable=self.status, relief="sunken", padding=6).pack(fill="x", pady=(10, 0))
        ttk.Label(outer, text=f"Saved automatically: {self.path}", wraplength=700).pack(anchor="w", pady=5)

    def _load(self):
        try:
            data = json.loads(self.path.read_text())
            if isinstance(data, list):
                self.waypoints = data
        except (OSError, ValueError):
            self.waypoints = []

    def _save(self):
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.waypoints, indent=2))
        tmp.replace(self.path)

    def _refresh(self):
        self.listbox.delete(0, tk.END)
        for i, wp in enumerate(self.waypoints, 1):
            self.listbox.insert(tk.END, f"{i:02d}. {wp['name']}    x={wp['x']:.2f} m   y={wp['y']:.2f} m")

    def _point_received(self, point):
        def add():
            number = len(self.waypoints) + 1
            point["name"] = f"Waypoint {number}"
            self.waypoints.append(point)
            self._save()
            self._refresh()
            self.status.set(f"Added {point['name']} from RViz.")
        self.root.after(0, add)

    def _status_received(self, text):
        self.root.after(0, lambda: self.status.set(text))

    def _mission_done(self, success, text):
        def update():
            self.start_btn.configure(state="normal")
            self.cancel_btn.configure(state="disabled")
        self.root.after(0, update)

    def rename(self):
        sel = self.listbox.curselection()
        if not sel: return
        i = sel[0]
        name = simpledialog.askstring("Rename waypoint", "Name:", initialvalue=self.waypoints[i]["name"], parent=self.root)
        if name and name.strip():
            self.waypoints[i]["name"] = name.strip()
            self._save()
            self._refresh()
            self.listbox.selection_set(i)

    def remove(self):
        sel = self.listbox.curselection()
        if not sel: return
        self.waypoints.pop(sel[0])
        self._save()
        self._refresh()

    def move(self, offset):
        sel = self.listbox.curselection()
        if not sel: return
        i, j = sel[0], sel[0] + offset
        if not 0 <= j < len(self.waypoints): return
        self.waypoints[i], self.waypoints[j] = self.waypoints[j], self.waypoints[i]
        self._save()
        self._refresh()
        self.listbox.selection_set(j)

    def clear(self):
        if not self.waypoints: return
        if messagebox.askyesno("Clear waypoints", "Delete all saved waypoints?"):
            self.waypoints.clear()
            self._save()
            self._refresh()

    def start(self):
        try:
            self.node.start_sequence(self.waypoints)
            self.start_btn.configure(state="disabled")
            self.cancel_btn.configure(state="normal")
        except Exception as exc:
            messagebox.showerror("Cannot start mission", str(exc))

    def cancel(self):
        self.node.cancel_sequence()

    def close(self):
        try:
            self.node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
        except Exception:
            pass
        self.root.destroy()


def main():
    rclpy.init(args=None)
    root = tk.Tk()
    app = WaypointInterface(root)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()
