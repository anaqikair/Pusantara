import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose


class WaypointNode(Node):
    """Collect RViz PublishPoint messages and execute NavigateToPose goals serially."""

    def __init__(self, on_point, on_status, on_mission_done):
        super().__init__("pusantara_rviz_waypoint_interface")
        self.on_point = on_point
        self.on_status = on_status
        self.on_mission_done = on_mission_done
        self.create_subscription(PointStamped, "/clicked_point", self._point_cb, 10)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._lock = threading.Lock()
        self._queue = []
        self._running = False
        self._cancel_requested = False
        self._active_handle = None

    def _point_cb(self, msg):
        frame = msg.header.frame_id or "map"
        if frame != "map":
            self.on_status(f"Ignored clicked point in '{frame}' frame; set RViz Fixed Frame to map.")
            return
        point = {"x": float(msg.point.x), "y": float(msg.point.y), "yaw": 0.0}
        self.on_point(point)

    def start_sequence(self, waypoints):
        with self._lock:
            if self._running:
                raise RuntimeError("A waypoint mission is already running.")
            if not waypoints:
                raise RuntimeError("Add at least one waypoint first.")
            self._queue = [dict(w) for w in waypoints]
            self._running = True
            self._cancel_requested = False
        self.on_status(f"Mission started: {len(self._queue)} waypoint(s).")
        if not self.client.wait_for_server(timeout_sec=3.0):
            with self._lock:
                self._running = False
            raise RuntimeError("/navigate_to_pose action server is unavailable. Start Nav2 first.")
        self._send_next(0)

    def _send_next(self, index):
        with self._lock:
            if self._cancel_requested:
                self._finish(False, "Mission cancelled.")
                return
            if index >= len(self._queue):
                self._finish(True, "All waypoints reached.")
                return
            wp = self._queue[index]

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp["x"]
        pose.pose.position.y = wp["y"]
        pose.pose.orientation.z = math.sin(wp.get("yaw", 0.0) / 2.0)
        pose.pose.orientation.w = math.cos(wp.get("yaw", 0.0) / 2.0)
        goal.pose = pose
        self.on_status(f"Navigating to waypoint {index + 1}/{len(self._queue)}: {wp.get('name', 'Waypoint')}")
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda f, i=index: self._goal_response(f, i))

    def _goal_response(self, future, index):
        try:
            handle = future.result()
        except Exception as exc:
            self._finish(False, f"Could not submit goal: {exc}")
            return
        if not handle.accepted:
            self._finish(False, f"Nav2 rejected waypoint {index + 1}.")
            return
        self._active_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda f, i=index: self._goal_result(f, i))

    def _goal_result(self, future, index):
        try:
            result = future.result()
        except Exception as exc:
            self._finish(False, f"Goal result error: {exc}")
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self._finish(False, f"Waypoint {index + 1} did not succeed (Nav2 status {result.status}).")
            return
        self._send_next(index + 1)

    def cancel_sequence(self):
        with self._lock:
            self._cancel_requested = True
            handle = self._active_handle
        if handle is not None:
            handle.cancel_goal_async()
        else:
            self._finish(False, "Mission cancelled.")

    def _finish(self, success, message):
        with self._lock:
            if not self._running:
                return
            self._running = False
            self._active_handle = None
            self._queue = []
        self.on_status(message)
        self.on_mission_done(success, message)
