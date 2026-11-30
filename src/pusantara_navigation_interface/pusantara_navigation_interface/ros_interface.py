"""ROS 2 action and exploration interface, spun outside Tk's event loop."""
import math
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool


def yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class NavigationRosNode(Node):
    def __init__(self):
        super().__init__("pusantara_navigation_interface")
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.exploration_pub = self.create_publisher(
            Bool, "/exploration/enable", 10
        )

    def send_goal(self, x, y, yaw, frame="map"):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError(
                "Nav2 action server /navigate_to_pose is not available"
            )
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        q = yaw_quaternion(float(yaw))
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        goal.pose = pose
        return self.nav_client.send_goal_async(goal)

    def set_exploration(self, enabled):
        msg = Bool()
        msg.data = bool(enabled)
        self.exploration_pub.publish(msg)


class RosWorker:
    def __init__(self):
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            rclpy.init(args=None)
        self.node = NavigationRosNode()
        self.executor_thread = threading.Thread(
            target=rclpy.spin, args=(self.node,), daemon=True
        )
        self.executor_thread.start()

    def close(self):
        if self.node:
            self.node.destroy_node()
            self.node = None
        if self._owns_context and rclpy.ok():
            rclpy.shutdown()
        self.executor_thread.join(timeout=2.0)
