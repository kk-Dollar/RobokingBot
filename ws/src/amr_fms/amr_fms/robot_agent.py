"""RobotAgent: the FMS's handle on ONE robot (one Nav2 stack, in its namespace).

Turns a list of zone-graph nodes into one NavigateThroughPoses goal:
intermediate nodes are via-points (they pin the aisles the FMS chose), the last
node is the destination with its docking heading. Nav2 plans and drives the real
path between them. Reports back to the FMS:
  on_progress(name, nodes_passed)    from action feedback (to release zones behind)
  on_result(name, ok, info)          when the goal ends
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient

IDLE, BUSY, WAITING, RECOVERING = 'IDLE', 'BUSY', 'WAITING', 'RECOVERING'


class RobotAgent:
    MID_LANE_M = 6.0            # lanes longer than this get a mid-lane via-point

    def __init__(self, node, name, ns, graph, start_node, on_result, on_progress=None):
        self.node, self.name, self.graph = node, name, graph
        self.on_result, self.on_progress = on_result, on_progress
        p = f'/{ns}' if ns else ''
        self.client = ActionClient(node, NavigateThroughPoses, f'{p}/navigate_through_poses')
        node.create_subscription(PoseWithCovarianceStamped, f'{p}/amcl_pose', self._on_pose, 10)
        n = graph.nodes[start_node]
        self.pose = (n.x, n.y, n.yaw or 0.0)
        self.state = IDLE
        self.task_id = ''
        self.leg_nodes: list[str] = []
        self._is_node: list[bool] = []
        self._goal = None
        self._seq = 0                # ignores results of goals we already replaced/cancelled

    # ------------------------------------------------------------ pose
    def _on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def nearest_node(self, types=('intersection', 'pickup', 'dropoff', 'parking')) -> str:
        return self.graph.nearest_node(self.pose[0], self.pose[1], types)

    @property
    def driving(self) -> bool:
        return self._goal is not None

    # ------------------------------------------------------------ driving
    def drive(self, nodes: list[str], final_yaw: float | None, from_node: str | None = None) -> None:
        """Drive through nodes (the robot's current node from_node NOT included)."""
        self._seq += 1
        seq = self._seq
        self.leg_nodes = list(nodes)
        if not nodes:
            self.on_result(self.name, True, 'already there')
            return
        if not self.client.server_is_ready():
            self.on_result(self.name, False, 'Nav2 action server not available')
            return
        # Waypoints: every route node, plus the MIDDLE of every long lane. Node via-points
        # alone let Nav2 detour through a parallel aisle between two intersections; the
        # mid-lane point pins the robot to the aisle the FMS reserved (and if that aisle
        # is blocked, Nav2 fails there and the FMS re-routes around it).
        pts = []                                        # (x, y, yaw, is_node)
        prev = self.graph.nodes[from_node or self.nearest_node()]
        for i, nid in enumerate(nodes):
            n = self.graph.nodes[nid]
            if prev is not None and math.hypot(n.x - prev.x, n.y - prev.y) > self.MID_LANE_M:
                pts.append(((prev.x + n.x) / 2, (prev.y + n.y) / 2,
                            math.atan2(n.y - prev.y, n.x - prev.x), False))
            if i + 1 < len(nodes):                      # via-point: face the next node
                nx = self.graph.nodes[nodes[i + 1]]
                yaw = math.atan2(nx.y - n.y, nx.x - n.x)
            else:
                yaw = final_yaw if final_yaw is not None else (n.yaw or 0.0)
            pts.append((n.x, n.y, yaw, True))
            prev = n
        self._is_node = [p[3] for p in pts]
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw, _ in pts:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.node.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(ps)
        self._goal = 'pending'
        fut = self.client.send_goal_async(goal, feedback_callback=lambda fb: self._on_feedback(seq, fb))
        fut.add_done_callback(lambda f: self._on_accepted(seq, f))

    def _on_accepted(self, seq, fut):
        if seq != self._seq:
            return
        handle = fut.result()
        if not handle.accepted:
            self._goal = None
            self.on_result(self.name, False, 'goal rejected by Nav2')
            return
        self._goal = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_done(seq, f))

    def _on_feedback(self, seq, fb):
        if seq != self._seq or not self.on_progress:
            return
        passed_poses = len(self._is_node) - fb.feedback.number_of_poses_remaining
        passed = sum(self._is_node[:max(passed_poses, 0)])   # count only real route nodes
        if passed > 0:
            self.on_progress(self.name, self.leg_nodes[:passed])

    def _on_done(self, seq, fut):
        if seq != self._seq:
            return
        self._goal = None
        status = fut.result().status
        ok = status == GoalStatus.STATUS_SUCCEEDED
        names = {GoalStatus.STATUS_ABORTED: 'aborted', GoalStatus.STATUS_CANCELED: 'canceled'}
        self.on_result(self.name, ok, 'arrived' if ok else f'Nav2 {names.get(status, status)}')

    def cancel(self) -> None:
        self._seq += 1                                  # drop any later callbacks of this goal
        # isinstance, not "in (None, 'pending')": rclpy's goal handle __eq__ crashes on None
        if self._goal is not None and not isinstance(self._goal, str):
            self._goal.cancel_goal_async()
        self._goal = None
