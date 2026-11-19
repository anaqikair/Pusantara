#!/usr/bin/env python3
"""Frontier-based autonomous exploration for PUSANTARA (ROS 2 Humble).

Selects reachable unknown-space frontiers from /map and sends goals to Nav2.
It never publishes motor commands or raw Twist messages.
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('status_topic', '/exploration/status')
        self.declare_parameter('start_on_launch', False)
        self.declare_parameter('unknown_value', -1)
        self.declare_parameter('free_max', 25)
        self.declare_parameter('occupied_min', 65)
        self.declare_parameter('min_frontier_size', 5)
        self.declare_parameter('min_goal_distance', 0.65)
        self.declare_parameter('max_goal_distance', 2.5)
        self.declare_parameter('goal_clearance_cells', 2)
        self.declare_parameter('blacklist_radius', 0.65)
        self.declare_parameter('goal_timeout_sec', 90.0)
        self.declare_parameter('replan_period_sec', 2.0)
        self.declare_parameter('robot_radius', 0.25)
        self.declare_parameter('goal_standoff', 0.45)

        self.map_msg = None
        self.exploring = bool(self.get_parameter('start_on_launch').value)
        self.goal_handle = None
        self.goal_in_progress = False
        self.goal_started_at = None
        self.blacklist = []
        self.last_goal_xy = None
        self.last_frontier_xy = None
        self.map_generation_at_goal = 0
        self.map_generation = 0
        self.pending_goal = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(
            OccupancyGrid, str(self.get_parameter('map_topic').value),
            self.map_callback, map_qos)
        self.control_sub = self.create_subscription(
            Bool, '/exploration/enable', self.enable_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), 10)
        self.timer = self.create_timer(
            float(self.get_parameter('replan_period_sec').value), self.tick)
        self.publish_status('READY: wait for a valid map; enable with /exploration/enable')
        self.get_logger().info('Frontier explorer ready. Enable explicitly to move.')

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)

    def enable_callback(self, msg):
        self.exploring = bool(msg.data)
        if not self.exploring:
            self.cancel_goal('Exploration disabled by operator')
            self.publish_status('PAUSED')
        else:
            self.publish_status('EXPLORATION ENABLED')

    def map_callback(self, msg):
        if msg.info.width <= 0 or msg.info.height <= 0:
            return
        if len(msg.data) != msg.info.width * msg.info.height:
            self.get_logger().warn('Ignoring malformed OccupancyGrid')
            return
        self.map_msg = msg
        self.map_generation += 1

    def cancel_goal(self, reason):
        if self.goal_handle is not None and self.goal_in_progress:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'Could not cancel current goal: {exc}')
        self.goal_handle = None
        self.goal_in_progress = False
        self.pending_goal = None
        self.publish_status(reason)

    def tick(self):
        if not self.exploring or self.map_msg is None:
            return
        if self.goal_in_progress:
            if self.goal_started_at is not None:
                elapsed = (self.get_clock().now() - self.goal_started_at).nanoseconds / 1e9
                timeout = float(self.get_parameter('goal_timeout_sec').value)
                if elapsed > timeout:
                    if self.last_goal_xy:
                        self.add_blacklist(*self.last_goal_xy)
                    if self.last_frontier_xy:
                        self.add_blacklist(*self.last_frontier_xy)
                    self.cancel_goal('Goal timeout; blacklisting frontier and replanning')
            return
        candidate, status = self.choose_frontier()
        if candidate is None:
            if status == 'WAITING_TF':
                self.publish_status('WAITING: cannot transform map to base_link')
                return
            self.publish_status('NO FRONTIERS: map explored or no safe reachable frontier')
            self.exploring = False
            return
        self.send_goal(*candidate)

    def choose_frontier(self):
        msg = self.map_msg
        w, h = int(msg.info.width), int(msg.info.height)
        data = msg.data
        free_max = int(self.get_parameter('free_max').value)
        unknown = int(self.get_parameter('unknown_value').value)
        min_size = int(self.get_parameter('min_frontier_size').value)
        resolution = float(msg.info.resolution)
        if resolution <= 0:
            return None, 'NO_RESOLUTION'

        # Frontier cells: known-free cells adjacent to at least one unknown cell.
        frontier = set()
        for y in range(1, h - 1):
            row = y * w
            for x in range(1, w - 1):
                idx = row + x
                if 0 <= data[idx] <= free_max:
                    if any(data[(y + dy) * w + (x + dx)] == unknown
                           for dy in (-1, 0, 1) for dx in (-1, 0, 1)
                           if dx or dy):
                        frontier.add((x, y))
        if not frontier:
            return None, 'NO_FRONTIERS'

        # Group neighbouring frontier cells; keep only meaningful clusters.
        clusters = []
        while frontier:
            seed = frontier.pop()
            q = deque([seed])
            cluster = [seed]
            while q:
                x, y = q.popleft()
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        p = (x + dx, y + dy)
                        if p in frontier:
                            frontier.remove(p)
                            q.append(p)
                            cluster.append(p)
            if len(cluster) >= min_size:
                clusters.append(cluster)
        if not clusters:
            return None, 'NO_FRONTIERS'

        robot = self.robot_cell(msg)
        if robot is None:
            return None, 'WAITING_TF'

        rx, ry = robot
        min_dist = float(self.get_parameter('min_goal_distance').value)
        max_dist = float(self.get_parameter('max_goal_distance').value)
        clearance = int(self.get_parameter('goal_clearance_cells').value)
        radius_cells = max(1, int(math.ceil(
            float(self.get_parameter('robot_radius').value) / resolution)))
        standoff_cells = max(1, int(math.ceil(
            float(self.get_parameter('goal_standoff').value) / resolution)))
        candidates = []
        fallback_candidates = []
        for cluster in clusters:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            ordered = sorted(cluster, key=lambda p: (p[0]-cx)**2 + (p[1]-cy)**2)
            for gx, gy in ordered:
                dist_cells = math.hypot(gx-rx, gy-ry)
                dist_m = dist_cells * resolution
                if dist_m < min_dist:
                    continue
                # Frontier point must not be jammed against an obstacle/wall
                if not self.is_obstacle_free(data, w, h, gx, gy, clearance):
                    continue
                if self.is_blacklisted(gx, gy, resolution):
                    continue
                # Pull goal back into known free space towards robot
                vx, vy = rx-gx, ry-gy
                norm = math.hypot(vx, vy)
                if norm > 1e-6:
                    tx = int(round(gx + vx / norm * standoff_cells))
                    ty = int(round(gy + vy / norm * standoff_cells))
                else:
                    tx, ty = gx, gy
                if not (0 <= tx < w and 0 <= ty < h):
                    tx, ty = gx, gy
                if data[ty*w+tx] < 0 or data[ty*w+tx] > free_max:
                    if 0 <= data[gy*w+gx] <= free_max:
                        tx, ty = gx, gy
                    else:
                        continue
                if not self.is_obstacle_free(data, w, h, tx, ty, radius_cells):
                    continue
                # Ensure the navigation target itself requires actual robot movement
                # and is outside Nav2's xy_goal_tolerance (typically 0.20m).
                target_dist_cells = math.hypot(tx - rx, ty - ry)
                target_dist_m = target_dist_cells * resolution
                if target_dist_m < min_dist:
                    continue
                if self.is_blacklisted(tx, ty, resolution):
                    continue
                score = dist_m - min(len(cluster), 100) * 0.008
                if dist_m <= max_dist:
                    candidates.append((score, tx, ty, gx, gy))
                else:
                    fallback_candidates.append((score, tx, ty, gx, gy))
                break

        chosen = candidates if candidates else fallback_candidates
        if not chosen:
            return None, 'NO_REACHABLE_FRONTIERS'

        _, tx, ty, gx, gy = min(chosen, key=lambda c: c[0])
        wx = msg.info.origin.position.x + (tx + 0.5) * resolution
        wy = msg.info.origin.position.y + (ty + 0.5) * resolution
        fgx = msg.info.origin.position.x + (gx + 0.5) * resolution
        fgy = msg.info.origin.position.y + (gy + 0.5) * resolution
        return (wx, wy, fgx, fgy, rx, ry), 'OK'

    def is_obstacle_free(self, data, w, h, x, y, radius):
        occupied_min = int(self.get_parameter('occupied_min').value)
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx*dx + dy*dy > radius*radius:
                    continue
                xx, yy = x + dx, y + dy
                if 0 <= xx < w and 0 <= yy < h:
                    if data[yy*w+xx] >= occupied_min:
                        return False
        return True

    def robot_cell(self, msg):
        try:
            trans = self.tf_buffer.lookup_transform(
                msg.header.frame_id or 'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5))
            x = trans.transform.translation.x
            y = trans.transform.translation.y
            ox = msg.info.origin.position.x
            oy = msg.info.origin.position.y
            # OccupancyGrid origin yaw is usually zero; handle nonzero origin too.
            q = msg.info.origin.orientation
            yaw = math.atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z))
            dx, dy = x-ox, y-oy
            local_x = math.cos(yaw)*dx + math.sin(yaw)*dy
            local_y = -math.sin(yaw)*dx + math.cos(yaw)*dy
            ix = int(local_x / msg.info.resolution)
            iy = int(local_y / msg.info.resolution)
            if 0 <= ix < msg.info.width and 0 <= iy < msg.info.height:
                return ix, iy
        except Exception:
            return None
        return None

    def is_blacklisted(self, x, y, resolution):
        radius = float(self.get_parameter('blacklist_radius').value) / resolution
        return any(math.hypot(x-bx, y-by) <= radius for bx, by in self.blacklist)

    def add_blacklist(self, x_m, y_m):
        msg = self.map_msg
        if msg is None:
            return
        resolution = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        self.blacklist.append(((x_m-ox)/resolution, (y_m-oy)/resolution))
        self.blacklist = self.blacklist[-100:]

    def send_goal(self, x, y, fgx, fgy, robot_x_cell, robot_y_cell):
        if not self.nav_client.wait_for_server(timeout_sec=0.2):
            self.publish_status('WAITING: Nav2 navigate_to_pose action is unavailable')
            return
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        dx = fgx - x
        dy = fgy - y
        if math.hypot(dx, dy) > 1e-3:
            yaw = math.atan2(dy, dx)
        else:
            yaw = 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = msg
        self.goal_in_progress = True
        self.goal_started_at = self.get_clock().now()
        self.last_goal_xy = (x, y)
        self.last_frontier_xy = (fgx, fgy)
        self.map_generation_at_goal = self.map_generation
        self.publish_status(f'NAVIGATING frontier goal x={x:.2f}, y={y:.2f}')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.goal_in_progress = False
            self.publish_status(f'Goal request failed: {exc}')
            return
        if not handle.accepted:
            self.goal_in_progress = False
            if self.last_goal_xy:
                self.add_blacklist(*self.last_goal_xy)
            if self.last_frontier_xy:
                self.add_blacklist(*self.last_frontier_xy)
            self.publish_status('Nav2 rejected frontier; will replan')
            return
        self.goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        try:
            result = future.result()
            status = result.status
        except Exception as exc:
            status = None
            self.get_logger().error(f'Goal result error: {exc}')
        self.goal_in_progress = False
        self.goal_handle = None
        if self.last_goal_xy:
            self.add_blacklist(*self.last_goal_xy)
        if self.last_frontier_xy:
            self.add_blacklist(*self.last_frontier_xy)
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.publish_status('Frontier reached; scanning updated map')
        else:
            self.publish_status(f'Frontier goal ended with status {status}; replanning')


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.goal_handle is not None and node.goal_in_progress:
            node.goal_handle.cancel_goal_async()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
