"""Bounded frontier exploration using SLAM Toolbox and Nav2."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


class FrontierExplorer(Node):
    """Choose reachable frontiers while keeping goals and paths in a region."""

    def __init__(self):
        super().__init__('aiot_autocar_frontier_explorer')
        self.declare_parameter('region_shape', 'circle')
        self.declare_parameter('region_center_x', 0.0)
        self.declare_parameter('region_center_y', 0.0)
        self.declare_parameter('region_yaw', 0.0)
        self.declare_parameter('radius', 3.0)
        self.declare_parameter('width', 6.0)
        self.declare_parameter('length', 6.0)
        self.declare_parameter('boundary_margin', 0.65)

        self.shape = self.get_parameter('region_shape').value
        self.cx = float(self.get_parameter('region_center_x').value)
        self.cy = float(self.get_parameter('region_center_y').value)
        self.region_yaw = float(self.get_parameter('region_yaw').value)
        self.radius = float(self.get_parameter('radius').value)
        self.width = float(self.get_parameter('width').value)
        self.length = float(self.get_parameter('length').value)
        self.margin = float(self.get_parameter('boundary_margin').value)

        self.grid = None
        self.grid_values = None
        self.active = False
        self.nav_goal_handle = None
        self.stopped = False
        self.busy_planning = False
        self.current_goal_key = None
        self.blacklist = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.path_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_service(Trigger, '/explorer/stop', self.stop_exploration)
        self.create_service(Trigger, '/explorer/resume', self.resume_exploration)
        self.create_timer(1.0, self.explore_tick)
        self.get_logger().info(
            f'Frontier exploration enabled in {self.shape}: center=({self.cx:.2f}, {self.cy:.2f})'
        )

    def on_map(self, msg):
        self.grid = msg
        self.grid_values = np.asarray(msg.data, dtype=np.int16).reshape(
            (msg.info.height, msg.info.width)
        )

    def stop_exploration(self, _request, response):
        self.stopped = True
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
        response.success = True
        response.message = 'Exploration stopped; simulation remains active.'
        self.get_logger().info(response.message)
        return response

    def resume_exploration(self, _request, response):
        self.stopped = False
        response.success = True
        response.message = 'Exploration resumed.'
        self.get_logger().info(response.message)
        return response

    def inside_region(self, x, y, margin=0.0):
        dx, dy = x - self.cx, y - self.cy
        c, s = math.cos(self.region_yaw), math.sin(self.region_yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        if self.shape == 'circle':
            return math.hypot(local_x, local_y) <= self.radius - margin
        return (abs(local_x) <= self.width / 2.0 - margin and
                abs(local_y) <= self.length / 2.0 - margin)

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def explore_tick(self):
        if self.stopped or self.grid is None:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        if not self.inside_region(pose[0], pose[1], self.margin):
            self.get_logger().error('Robot is outside the configured region; stopping exploration.')
            self.stopped = True
            if self.nav_goal_handle is not None:
                self.nav_goal_handle.cancel_goal_async()
            return
        if self.active or self.busy_planning:
            return
        if not self.path_client.server_is_ready() or not self.nav_client.server_is_ready():
            return
        candidate = self.choose_frontier(pose[0], pose[1])
        if candidate is None:
            self.get_logger().info('No reachable frontiers remain inside the selected region.')
            return
        self.current_goal_key = self.key(*candidate)
        self.check_path(candidate, pose)

    @staticmethod
    def key(x, y):
        return round(x / 0.5), round(y / 0.5)

    def choose_frontier(self, robot_x, robot_y):
        info = self.grid.info
        w, h, res = info.width, info.height, info.resolution
        if w < 3 or h < 3 or res <= 0:
            return None
        data = self.grid_values
        if data is None:
            return None
        now = time.monotonic()
        self.blacklist = {key: expiry for key, expiry in self.blacklist.items() if expiry > now}
        buckets = {}
        bucket_size = 0.6
        ox, oy = info.origin.position.x, info.origin.position.y
        if self.shape == 'circle':
            extent_x = extent_y = self.radius
        else:
            c, s = abs(math.cos(self.region_yaw)), abs(math.sin(self.region_yaw))
            extent_x = c * self.width / 2.0 + s * self.length / 2.0
            extent_y = s * self.width / 2.0 + c * self.length / 2.0
        first_col = max(1, int((self.cx - extent_x - ox) / res))
        last_col = min(w - 1, int(math.ceil((self.cx + extent_x - ox) / res)))
        first_row = max(1, int((self.cy - extent_y - oy) / res))
        last_row = min(h - 1, int(math.ceil((self.cy + extent_y - oy) / res)))
        rows = np.arange(first_row, last_row, 2)
        cols = np.arange(first_col, last_col, 2)
        if rows.size == 0 or cols.size == 0:
            return None

        # Frontier detection is vectorized so a large SLAM grid does not spend
        # the Python interpreter walking every cell and each of its neighbors.
        unknown = data < 0
        unknown_neighbor = np.zeros((h, w), dtype=bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr or dc:
                    unknown_neighbor |= np.roll(unknown, (dr, dc), axis=(0, 1))
        sampled = data[np.ix_(rows, cols)]
        frontier_mask = (sampled >= 0) & (sampled <= 25) & unknown_neighbor[np.ix_(rows, cols)]
        rr, cc = np.nonzero(frontier_mask)
        if rr.size == 0:
            return None
        map_rows, map_cols = rows[rr], cols[cc]
        xs = ox + (map_cols + 0.5) * res
        ys = oy + (map_rows + 0.5) * res
        dx, dy = xs - self.cx, ys - self.cy
        c, s = math.cos(self.region_yaw), math.sin(self.region_yaw)
        local_x, local_y = c * dx + s * dy, -s * dx + c * dy
        if self.shape == 'circle':
            inside = local_x * local_x + local_y * local_y <= (self.radius - self.margin) ** 2
        else:
            inside = ((np.abs(local_x) <= self.width / 2.0 - self.margin) &
                      (np.abs(local_y) <= self.length / 2.0 - self.margin))
        for x, y in zip(xs[inside], ys[inside]):
            x, y = float(x), float(y)
            if self.key(x, y) in self.blacklist:
                continue
            bucket = (math.floor(x / bucket_size), math.floor(y / bucket_size))
            if bucket not in buckets or math.hypot(x - robot_x, y - robot_y) < math.hypot(
                    buckets[bucket][0] - robot_x, buckets[bucket][1] - robot_y):
                buckets[bucket] = (x, y)

        candidates = sorted(buckets.values(), key=lambda p: math.hypot(p[0] - robot_x, p[1] - robot_y))
        # Stay a little back from mapped obstacles; Nav2 also checks the
        # footprint and collision costmaps before following the route.
        clearance = max(1, math.ceil(0.40 / res))
        for x, y in candidates:
            col = int((x - ox) / res)
            row = int((y - oy) / res)
            safe = True
            for dr in range(-clearance, clearance + 1):
                for dc in range(-clearance, clearance + 1):
                    rr, cc = row + dr, col + dc
                    if 0 <= rr < h and 0 <= cc < w and data[rr, cc] > 50:
                        safe = False
                        break
                if not safe:
                    break
            if safe:
                return x, y
        return None

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def check_path(self, candidate, robot):
        x, y = candidate
        yaw = math.atan2(y - robot[1], x - robot[0])
        goal_pose = self.make_pose(x, y, yaw)
        path_goal = ComputePathToPose.Goal()
        path_goal.goal = goal_pose
        path_goal.planner_id = 'GridBased'
        path_goal.use_start = False
        self.busy_planning = True
        future = self.path_client.send_goal_async(path_goal)
        future.add_done_callback(lambda f: self.on_path_goal_response(f, goal_pose))

    def on_path_goal_response(self, future, goal_pose):
        if self.stopped:
            self.busy_planning = False
            return
        try:
            handle = future.result()
        except Exception as exc:
            self.busy_planning = False
            self.blacklist[self.current_goal_key] = time.monotonic() + 10.0
            self.get_logger().warning(f'Path request failed: {exc}')
            return
        if not handle.accepted:
            self.busy_planning = False
            self.blacklist[self.current_goal_key] = time.monotonic() + 10.0
            return
        handle.get_result_async().add_done_callback(lambda f: self.on_path_result(f, goal_pose))

    def on_path_result(self, future, goal_pose):
        self.busy_planning = False
        if self.stopped:
            return
        try:
            result = future.result().result
            poses = result.path.poses
        except Exception as exc:
            self.blacklist[self.current_goal_key] = time.monotonic() + 10.0
            self.get_logger().warning(f'Could not read planned path: {exc}')
            return
        if not poses or any(not self.inside_region(
                pose.pose.position.x, pose.pose.position.y, self.margin) for pose in poses):
            self.blacklist[self.current_goal_key] = time.monotonic() + 15.0
            self.get_logger().info('Skipped frontier because its Nav2 path leaves the selected region.')
            return
        goal = NavigateToPose.Goal()
        goal.pose = goal_pose
        self.active = True
        self.nav_client.send_goal_async(goal).add_done_callback(self.on_nav_goal_response)

    def on_nav_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.active = False
            self.blacklist[self.current_goal_key] = time.monotonic() + 10.0
            self.get_logger().warning(f'Navigation goal failed to send: {exc}')
            return
        if self.stopped:
            self.active = False
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.active = False
            self.blacklist[self.current_goal_key] = time.monotonic() + 10.0
            return
        self.nav_goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_nav_result)

    def on_nav_result(self, future):
        self.active = False
        self.nav_goal_handle = None
        if self.current_goal_key is not None:
            self.blacklist[self.current_goal_key] = time.monotonic() + 4.0
        try:
            status = future.result().status
            self.get_logger().info(f'Frontier goal finished with Nav2 status {status}.')
        except Exception as exc:
            self.get_logger().warning(f'Navigation result failed: {exc}')


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
