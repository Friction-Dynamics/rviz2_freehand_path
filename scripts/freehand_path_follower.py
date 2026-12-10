#!/usr/bin/env python3
"""Bridge node that sends /freehand_path (from RViz2 FreehandPathTool) to Nav2.

Supports two modes via the `mode` ROS parameter:
  - "follow_path" (default): Sends the exact drawn Path to Nav2's /follow_path
    action (VectorPursuitController).
  - "navigate_through_poses": Downsamples the Path into waypoints and sends
    them to Nav2's /navigate_through_poses action for obstacle-aware planning.
"""

import math
from typing import List

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateThroughPoses
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def assign_tangent_orientations(poses: List[PoseStamped]) -> List[PoseStamped]:
    """Set each pose's yaw to point toward the next pose along the path."""
    if not poses:
        return []
    out: List[PoseStamped] = []
    n = len(poses)
    has_orientations = any(
        abs(p.pose.orientation.z) > 1e-4 or abs(p.pose.orientation.w - 1.0) > 1e-4
        for p in poses
    )
    for i, src in enumerate(poses):
        p = PoseStamped()
        p.header = src.header
        p.pose.position = src.pose.position
        if has_orientations and i == n - 1:
            p.pose.orientation = src.pose.orientation
            out.append(p)
            continue
        if i < n - 1:
            dx = poses[i + 1].pose.position.x - src.pose.position.x
            dy = poses[i + 1].pose.position.y - src.pose.position.y
            yaw = math.atan2(dy, dx) if (abs(dx) > 1e-6 or abs(dy) > 1e-6) else 0.0
        elif n >= 2:
            dx = src.pose.position.x - poses[i - 1].pose.position.x
            dy = src.pose.position.y - poses[i - 1].pose.position.y
            yaw = math.atan2(dy, dx) if (abs(dx) > 1e-6 or abs(dy) > 1e-6) else 0.0
        else:
            yaw = 0.0
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        out.append(p)
    return out


def downsample_poses(poses: List[PoseStamped], spacing: float) -> List[PoseStamped]:
    """Keep poses separated by at least `spacing` meters, always including the final pose."""
    if len(poses) <= 2 or spacing <= 0.0:
        return poses
    kept = [poses[0]]
    for p in poses[1:-1]:
        dx = p.pose.position.x - kept[-1].pose.position.x
        dy = p.pose.position.y - kept[-1].pose.position.y
        if math.hypot(dx, dy) >= spacing:
            kept.append(p)
    kept.append(poses[-1])
    return kept


class FreehandPathFollower(Node):
    def __init__(self):
        super().__init__('freehand_path_follower')
        self.declare_parameter('path_topic', 'freehand_path')
        self.declare_parameter('mode', 'follow_path')
        self.declare_parameter('controller_id', 'FollowPath')
        self.declare_parameter('goal_checker_id', 'general_goal_checker')
        self.declare_parameter('waypoint_spacing', 0.35)

        self.path_topic = str(self.get_parameter('path_topic').value)
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.controller_id = str(self.get_parameter('controller_id').value)
        self.goal_checker_id = str(self.get_parameter('goal_checker_id').value)
        self.waypoint_spacing = float(self.get_parameter('waypoint_spacing').value)

        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.nav_through_client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses'
        )
        self.active_goal_handle = None

        self.sub_path = self.create_subscription(
            Path, self.path_topic, self._on_path, 10
        )
        self.add_on_set_parameters_callback(self._on_params)
        self.get_logger().info(
            f'Listening on {self.path_topic} (mode={self.mode})'
        )

    def _on_params(self, params):
        for p in params:
            if p.name == 'mode':
                val = str(p.value).strip().lower()
                if val in ('navigate_through_poses', 'follow_path'):
                    self.mode = val
                    self.get_logger().info(f'Switched mode to {self.mode}')
                else:
                    return SetParametersResult(
                        successful=False,
                        reason="mode must be 'navigate_through_poses' or 'follow_path'",
                    )
            elif p.name == 'waypoint_spacing':
                self.waypoint_spacing = float(p.value)
        return SetParametersResult(successful=True)

    def _on_path(self, msg: Path):
        if len(msg.poses) < 2:
            self.get_logger().warn('Received path with < 2 poses; ignoring.')
            return

        if self.active_goal_handle is not None:
            self.get_logger().info('Canceling previous path goal for new freehand path.')
            self.active_goal_handle.cancel_goal_async()
            self.active_goal_handle = None

        oriented_poses = assign_tangent_orientations(list(msg.poses))

        if self.mode == 'navigate_through_poses':
            self._send_navigate_through_poses(oriented_poses)
        else:
            self._send_follow_path(msg, oriented_poses)

    def _send_follow_path(self, src_msg: Path, oriented_poses: List[PoseStamped]):
        if not self.follow_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 /follow_path action server not available.')
            return
        goal = FollowPath.Goal()
        goal.path = Path()
        goal.path.header = src_msg.header
        goal.path.poses = oriented_poses
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id

        self.get_logger().info(
            f'Sending FollowPath goal with {len(oriented_poses)} poses...'
        )
        future = self.follow_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _send_navigate_through_poses(self, oriented_poses: List[PoseStamped]):
        if not self.nav_through_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                'Nav2 /navigate_through_poses action server not available.'
            )
            return
        waypoints = downsample_poses(oriented_poses, self.waypoint_spacing)
        goal = NavigateThroughPoses.Goal()
        goal.poses = waypoints

        self.get_logger().info(
            f'Sending NavigateThroughPoses goal with {len(waypoints)} waypoints...'
        )
        future = self.nav_through_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Path goal rejected by Nav2.')
            return
        self.active_goal_handle = goal_handle
        self.get_logger().info('Path goal accepted by Nav2.')
        goal_handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        status = future.result().status
        self.active_goal_handle = None
        if status == 4:
            self.get_logger().info('Freehand path completed successfully!')
        elif status == 5:
            self.get_logger().info('Freehand path canceled.')
        else:
            self.get_logger().warn(f'Freehand path ended with status={status}')


def main(args=None):
    rclpy.init(args=args)
    node = FreehandPathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
