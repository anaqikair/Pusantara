"""ROS graph and robot-level controls, spun outside the Qt GUI thread."""
import math, threading
from PyQt5.QtCore import QObject, pyqtSignal

class RosBridge(QObject):
    graph_updated = pyqtSignal(dict)
    exploration_status = pyqtSignal(str)
    nav_status = pyqtSignal(str)
    ros_error = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.rclpy = self.node = self.executor = self.thread = None
        self.goal_handle = None
        self.lock = threading.RLock()

    def start(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.executors import MultiThreadedExecutor
            from std_msgs.msg import Bool, String
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            self.rclpy = rclpy
            if not rclpy.ok():
                rclpy.init(args=None)
            owner = self

            class BridgeNode(Node):
                def __init__(self):
                    super().__init__("pusantara_control_center")
                    self.explore_pub = self.create_publisher(Bool, "/exploration/enable", 10)
                    self.initial_pose_pub = self.create_publisher(
                        PoseWithCovarianceStamped, "/initialpose", 10)
                    self.create_subscription(String, "/exploration/status",
                        lambda m: owner.exploration_status.emit(m.data), 10)
                    self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
                    self.create_timer(2.0, self.publish_graph)
                def publish_graph(self):
                    try:
                        nodes = sorted(
                            (ns.rstrip("/") + "/" + name).replace("//", "/")
                            for name, ns in self.get_node_names_and_namespaces())
                        topics = sorted(
                            [{"name": n, "types": t} for n, t in self.get_topic_names_and_types()],
                            key=lambda x: x["name"])
                        owner.graph_updated.emit({"connected": True, "nodes": nodes, "topics": topics})
                    except Exception as exc:
                        owner.ros_error.emit(str(exc))
            self.node = BridgeNode()
            self.executor = MultiThreadedExecutor(num_threads=2)
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            return True
        except Exception as exc:
            self.ros_error.emit(str(exc))
            return False

    def set_exploration(self, enabled):
        if not self.node:
            self.ros_error.emit("ROS is not connected")
            return
        from std_msgs.msg import Bool
        msg = Bool()
        msg.data = bool(enabled)
        self.node.explore_pub.publish(msg)

    def set_initial_pose(self, x, y, yaw):
        if not self.node:
            self.ros_error.emit("ROS is not connected")
            return
        from geometry_msgs.msg import PoseWithCovarianceStamped
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(yaw)/2)
        msg.pose.pose.orientation.w = math.cos(float(yaw)/2)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.node.initial_pose_pub.publish(msg)

    def send_goal(self, x, y, yaw):
        if not self.node:
            self.nav_status.emit("ROS is not connected")
            return
        client = self.node.nav_client
        if not client.server_is_ready() and not client.wait_for_server(timeout_sec=0.1):
            self.nav_status.emit("Nav2 navigate_to_pose action server unavailable")
            return
        from nav2_msgs.action import NavigateToPose
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw)/2)
        goal.pose.pose.orientation.w = math.cos(float(yaw)/2)
        self.nav_status.emit("Sending goal…")
        future = client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.nav_status.emit("Goal rejected")
                return
            with self.lock:
                self.goal_handle = handle
            self.nav_status.emit("Goal accepted — navigating")
            handle.get_result_async().add_done_callback(self._goal_result)
        except Exception as exc:
            self.nav_status.emit(f"Navigation error: {exc}")

    def _goal_result(self, future):
        try:
            result = future.result()
            self.nav_status.emit({2:"Goal canceled",4:"Goal succeeded",5:"Goal aborted"}.get(
                result.status, f"Navigation finished (status {result.status})"))
        except Exception as exc:
            self.nav_status.emit(f"Navigation result error: {exc}")
        finally:
            with self.lock:
                self.goal_handle = None

    def cancel_goal(self):
        with self.lock:
            handle = self.goal_handle
        if handle is None:
            self.nav_status.emit("No goal sent by this Control Center")
        else:
            handle.cancel_goal_async()
            self.nav_status.emit("Cancel requested")

    def close(self):
        if self.executor:
            try:
                self.executor.shutdown(timeout_sec=2)
                self.node.destroy_node()
                if self.rclpy.ok():
                    self.rclpy.shutdown()
            except Exception:
                pass
            if self.thread:
                self.thread.join(timeout=2)
