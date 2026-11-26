import threading
import math

class RosBridge:
    """Optional ROS API bridge for pose capture and Nav2 waypoint goals."""
    def __init__(self, status_callback=None, pose_callback=None):
        self.status_callback = status_callback
        self.pose_callback = pose_callback
        self.node = None
        self.executor = None
        self.thread = None
        self.action_client = None
        self.rclpy = None
        self.ready = False

    def start(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.executors import SingleThreadedExecutor
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from nav_msgs.msg import Odometry
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            self.rclpy = rclpy
            if not rclpy.ok():
                rclpy.init(args=None)
            bridge = self

            class PoseNode(Node):
                def __init__(self):
                    super().__init__('pusantara_control_center_v2')
                    self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
                    self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
                    self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
                def amcl_cb(self, msg):
                    bridge._pose(msg.pose.pose.position.x, msg.pose.pose.position.y,
                                 msg.pose.pose.orientation.z, msg.pose.pose.orientation.w, 'amcl')
                def odom_cb(self, msg):
                    if bridge.latest_pose is None or bridge.latest_pose[3] != 'amcl':
                        p = msg.pose.pose
                        bridge._pose(p.position.x, p.position.y, p.orientation.z, p.orientation.w, 'odom')

            self.latest_pose = None
            self.node = PoseNode()
            self.action_client = self.node.action
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            self.ready = True
            self._status("ROS pose bridge connected; waiting for /amcl_pose or /odom")
            return True
        except Exception as exc:
            self._status(f"ROS bridge unavailable: {exc}")
            return False

    def _status(self, message):
        if self.status_callback:
            self.status_callback(message)

    def _pose(self, x, y, z, w, source):
        yaw = math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)
        self.latest_pose = (float(x), float(y), float(yaw), source)
        if self.pose_callback:
            self.pose_callback(self.latest_pose)

    def send_goal(self, x, y, yaw=0.0):
        if not self.ready or self.node is None:
            self._status("Cannot send waypoint: ROS bridge is not connected")
            return False
        from nav2_msgs.action import NavigateToPose
        from geometry_msgs.msg import PoseStamped
        from rclpy.duration import Duration
        if not self.action_client.server_is_ready():
            self._status("Nav2 navigate_to_pose action is not available. Start navigation first.")
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)
        self._status(f"Sending Nav2 goal x={x:.2f}, y={y:.2f}")
        return True

    def _goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self._status("Nav2 rejected the waypoint goal")
                return
            self._status("Waypoint goal accepted by Nav2")
            result = handle.get_result_async()
            result.add_done_callback(lambda f: self._goal_result(f))
        except Exception as exc:
            self._status(f"Goal error: {exc}")

    def _goal_result(self, future):
        try:
            self._status(f"Navigation finished (status {future.result().status})")
        except Exception as exc:
            self._status(f"Navigation result error: {exc}")

    def shutdown(self):
        try:
            if self.executor:
                self.executor.shutdown()
            if self.node:
                self.node.destroy_node()
            if self.rclpy and self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass
