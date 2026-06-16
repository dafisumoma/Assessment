"""
Greenhouse boustrophedon waypoint mission node.

Sends the TurtleBot3 through five crop-row corridors in an ox-turning
(boustrophedon) pattern: up row 1, down row 2, up row 3, down row 4,
up row 5. Each row has three waypoints (entry, midpoint, exit) and
headland transitions use in-place rotations followed by lateral crossings.

Uses Nav2's NavigateToPose action server asynchronously: goals are sent
one at a time, and the next goal is dispatched only after the current one
succeeds. Failed goals stop the mission (or are skipped when
``continue_on_failure`` is enabled). Progress is published on
``/greenhouse_mission/progress``.
"""

from dataclasses import dataclass
import math
import os
from typing import Any

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from tf_transformations import quaternion_from_euler
import yaml


@dataclass(frozen=True)
class Waypoint:
    """
    Immutable waypoint representing a single navigation goal.

    Stores the waypoint name, the corridor row it belongs to, a semantic
    kind (row_entry, row_mid, row_exit, turn_in_place, headland_cross),
    and the target pose (x, y, yaw in the map frame).
    """

    name: str
    row: int
    kind: str
    x: float
    y: float
    yaw: float


class GreenhouseMission(Node):
    """
    ROS 2 node that sequentially dispatches NavigateToPose goals.

    Loads waypoints from a YAML file and sends them one-by-one to Nav2's
    ``navigate_to_pose`` action server. Each goal is asynchronous: the
    response/result callbacks decide whether to advance to the next
    waypoint or handle failure.

    Parameters declared on this node:
        ``waypoints_file`` (str): path to the waypoint YAML file.
        ``frame_id`` (str): TF frame for goal poses (default ``'map'``).
        ``server_timeout_sec`` (float): seconds to wait for Nav2 action
            server.
        ``continue_on_failure`` (bool): skip failed goals instead of
            stopping.
        ``max_retries`` (int): number of times to retry a failed goal
            before giving up (default 2).
        ``dry_run`` (bool): print waypoints and exit without navigating.
    """

    def __init__(self) -> None:
        """Declare parameters, load waypoints, create publisher and action client."""
        super().__init__('greenhouse_mission')

        default_waypoints_file = os.path.join(
            get_package_share_directory('greenhouse_nav'),
            'config',
            'greenhouse_waypoints.yaml',
        )

        self.declare_parameter('waypoints_file', default_waypoints_file)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('server_timeout_sec', 30.0)
        self.declare_parameter('continue_on_failure', False)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('dry_run', False)

        self.frame_id = self.get_parameter('frame_id').value
        self.server_timeout_sec = float(
            self.get_parameter('server_timeout_sec').value
        )
        self.continue_on_failure = bool(
            self.get_parameter('continue_on_failure').value
        )
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.max_retries = int(self.get_parameter('max_retries').value)
        self._retry_count = 0
        waypoints_file = self.get_parameter('waypoints_file').value

        self.waypoints = self._load_waypoints(str(waypoints_file))
        self.current_index = 0
        self.finished = False

        self.progress_pub = self.create_publisher(
            String,
            'greenhouse_mission/progress',
            10,
        )
        self.action_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
        )

        self.get_logger().info(
            f'Loaded {len(self.waypoints)} waypoints from {waypoints_file}'
        )

    def _load_waypoints(self, path: str) -> list[Waypoint]:
        """
        Parse the waypoint YAML file and return a list of Waypoints.

        Raises ValueError if the file contains no waypoints. Raises
        KeyError if a waypoint entry is missing required pose fields
        (``x``, ``y``, ``yaw``).
        """
        with open(path, 'r', encoding='utf-8') as stream:
            data: dict[str, Any] = yaml.safe_load(stream)

        raw_waypoints = data.get('waypoints', [])
        if not raw_waypoints:
            raise ValueError(f'No waypoints found in {path}')

        waypoints = []
        for index, item in enumerate(raw_waypoints, start=1):
            pose = item.get('pose', {})
            waypoints.append(
                Waypoint(
                    name=str(item.get('name', f'waypoint_{index}')),
                    row=int(item.get('row', 0)),
                    kind=str(item.get('kind', 'row')),
                    x=float(pose['x']),
                    y=float(pose['y']),
                    yaw=float(pose['yaw']),
                )
            )

        return waypoints

    def report_plan(self) -> None:
        """Print all loaded waypoints in order (used in dry-run mode)."""
        for index, waypoint in enumerate(self.waypoints, start=1):
            self.get_logger().info(
                f'Plan {index}/{len(self.waypoints)}: row={waypoint.row} '
                f'kind={waypoint.kind} name={waypoint.name} x={waypoint.x:.2f} '
                f'y={waypoint.y:.2f} yaw={waypoint.yaw:.3f}'
            )

    def wait_for_nav2(self) -> bool:
        """
        Block until the Nav2 NavigateToPose action server is available.

        Returns True if the server appeared within the configured
        ``server_timeout_sec``. On timeout, marks the mission as failed
        and returns False.
        """
        self.get_logger().info('Waiting for Nav2 NavigateToPose action server')
        available = self.action_client.wait_for_server(
            timeout_sec=self.server_timeout_sec
        )
        if not available:
            self._publish_progress(
                'mission_failed: NavigateToPose action server unavailable'
            )
            self.get_logger().error(
                'NavigateToPose action server was not available before timeout'
            )
            self.finished = True
        return available

    def start(self) -> None:
        """Begin the mission: dry-run report or start sending waypoint goals."""
        if self.dry_run:
            self.report_plan()
            self._publish_progress('dry_run_complete')
            self.finished = True
            return

        self._send_next_goal()

    def _send_next_goal(self) -> None:
        """
        Send the current waypoint as an asynchronous NavigateToPose goal.

        Publishes progress before sending. If all waypoints have been
        visited, publishes ``mission_complete`` and sets ``self.finished``.
        """
        if self.current_index >= len(self.waypoints):
            self._publish_progress('mission_complete')
            self.get_logger().info('Greenhouse mission completed')
            self.finished = True
            return

        waypoint = self.waypoints[self.current_index]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._to_pose_stamped(waypoint)

        self._publish_progress(
            f'sending waypoint {self.current_index + 1}/{len(self.waypoints)} '
            f'row={waypoint.row} kind={waypoint.kind} name={waypoint.name}'
        )

        send_future = self.action_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._handle_goal_response)

    def _handle_goal_response(self, future: Any) -> None:
        """
        Handle the action server's accept/reject response for a goal.

        On rejection, triggers ``_handle_failure``. On acceptance, attaches
        ``_handle_result`` to the result future so the node is notified when
        the goal completes.
        """
        goal_handle = future.result()
        waypoint = self.waypoints[self.current_index]

        if not goal_handle.accepted:
            self._handle_failure(f'goal rejected: {waypoint.name}')
            return

        self.get_logger().info(f'Goal accepted: {waypoint.name}')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._handle_result)

    def _handle_result(self, future: Any) -> None:
        """
        Handle the completion of a navigation goal (success or failure).

        On ``STATUS_SUCCEEDED``, advances to the next waypoint and sends it.
        On any other status, calls ``_handle_failure``.
        """
        result = future.result()
        waypoint = self.waypoints[self.current_index]

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self._publish_progress(
                f'reached waypoint {self.current_index + 1}/'
                f'{len(self.waypoints)} row={waypoint.row} '
                f'kind={waypoint.kind} name={waypoint.name}'
            )
            self.current_index += 1
            self._retry_count = 0
            self._send_next_goal()
            return

        status_name = self._status_name(result.status)
        self._handle_failure(f'goal failed: {waypoint.name} status={status_name}')

    def _handle_failure(self, message: str) -> None:
        """
        Retry the current goal, skip it, or stop the mission.

        Retries up to ``max_retries`` times before giving up. If all
        retries are exhausted and ``continue_on_failure`` is True, skips
        to the next waypoint. Otherwise stops the mission cleanly.
        """
        self._publish_progress(message)
        self._retry_count += 1

        if self._retry_count <= self.max_retries:
            self.get_logger().warn(
                f'Retrying waypoint {self.current_index + 1} '
                f'(attempt {self._retry_count}/{self.max_retries})'
            )
            self._send_next_goal()
            return

        if self.continue_on_failure:
            self.get_logger().error(
                f'Max retries ({self.max_retries}) exhausted — skipping to next waypoint'
            )
            self._retry_count = 0
            self.current_index += 1
            self._send_next_goal()
            return

        self.get_logger().error('Max retries exhausted — stopping mission')
        self.finished = True

    def _to_pose_stamped(self, waypoint: Waypoint) -> PoseStamped:
        """
        Convert a Waypoint to a timestamped PoseStamped in ``self.frame_id``.

        Yaw is converted to a quaternion via ``tf_transformations``.
        """
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.position.z = 0.0

        quat = quaternion_from_euler(0.0, 0.0, self._normalize_yaw(waypoint.yaw))
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
        return pose

    def _publish_progress(self, message: str) -> None:
        """Log the message and publish it on ``/greenhouse_mission/progress``."""
        self.get_logger().info(message)
        self.progress_pub.publish(String(data=message))

    @staticmethod
    def _normalize_yaw(yaw: float) -> float:
        """Wrap a yaw angle to the [-pi, pi] range via ``atan2(sin, cos)``."""
        return math.atan2(math.sin(yaw), math.cos(yaw))

    @staticmethod
    def _status_name(status: int) -> str:
        """Map a GoalStatus integer to its human-readable name (e.g. ABORTED)."""
        names = {
            GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
            GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
            GoalStatus.STATUS_EXECUTING: 'EXECUTING',
            GoalStatus.STATUS_CANCELING: 'CANCELING',
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }
        return names.get(status, f'UNRECOGNIZED_{status}')


def main() -> None:
    """
    Initialise ROS, wait for Nav2, start the mission, and spin until done.

    Uses ``spin_once`` in a loop instead of ``rclpy.spin`` because this
    node has no subscriptions -- the action client runs entirely on
    callbacks. The loop exits when the mission finishes or ROS shuts down.
    """
    rclpy.init()
    node = GreenhouseMission()

    try:
        if node.dry_run or node.wait_for_nav2():
            node.start()

        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
