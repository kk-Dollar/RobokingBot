"""FMS node: the fleet manager.

    ros2 launch amr_fms fms.launch.py
    ros2 service call /fms/submit_task amr_interfaces/srv/SubmitTask "{pickup: PK2, dropoff: DP1}"
    ros2 topic echo /fms/fleet_state

Every second (dispatch tick):
  1. expire old lane blocks
  2. finish LOADING / UNLOADING after their handling time
  3. waiting robots try to reserve the next zones again (traffic)
  4. deadlock check on the wait-for graph -> lowest priority robot re-routes
  5. allocate queued tasks to idle robots (ETA + Hungarian)
  6. publish /fms/fleet_state and RViz markers

A robot's job is a PLAN: the zone-graph route from where it is to its target.
It drives the plan in LEGS: as far as its zone reservations reach. Failures:
retry up to max_attempts (blocking the failed lane and re-routing with A*), then
give the task back to the queue (pickup leg) or fail it (load on board).
"""
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from amr_interfaces.msg import FleetState, RobotState, Task as TaskMsg
from amr_interfaces.srv import CancelTask, SubmitTask
from geometry_msgs.msg import Point, Pose2D
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from . import task_manager as tm
from .allocator import Allocator, RobotInfo
from .robot_agent import BUSY, IDLE, RECOVERING, WAITING, RobotAgent
from .traffic_manager import TrafficManager
from .zone_graph import ZoneGraph


NAV2_NOT_READY = ('goal rejected by Nav2', 'Nav2 action server not available')


class Runtime:
    """What the FMS tracks per robot besides the agent itself."""

    def __init__(self, agent):
        self.agent = agent
        self.plan: list[str] = []      # route nodes from current node to target
        self.target = ''               # node the current leg ends at (pickup or drop-off)
        self.leg_end = 0               # index in plan the current leg drives to
        self.target_yaw = None
        self.timer_until = 0.0         # end of loading / unloading
        self.recover_until = 0.0


class FmsNode(Node):
    def __init__(self):
        super().__init__('fms')
        zones = os.path.join(get_package_share_directory('amr_gazebo'), 'config', 'warehouse_zones.yaml')
        p = {
            'zones_file': zones, 'robots': ['robot1'], 'namespaces': [''], 'start_nodes': ['PARK1'],
            'avg_speed': 0.6, 'handling_time_s': 5.0, 'max_attempts': 2, 'block_ttl_s': 120.0,
            'generator_period_s': 0.0, 'generator_seed': 1,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        gp = lambda k: self.get_parameter(k).value  # noqa: E731

        self.graph = ZoneGraph.from_yaml(gp('zones_file'))
        nodes = self.graph.nodes.values()
        pickups = [n.id for n in nodes if n.type == 'pickup']
        dropoffs = [n.id for n in nodes if n.type == 'dropoff']
        self.tasks = tm.TaskManager(pickups, dropoffs, clock=self.now)
        self.alloc = Allocator(self.graph, avg_speed=gp('avg_speed'), handling_s=2 * gp('handling_time_s'))
        self.traffic = TrafficManager.from_graph(self.graph)
        self.generator = tm.TaskGenerator(pickups, dropoffs, seed=gp('generator_seed'))
        self.handling_s, self.max_attempts = gp('handling_time_s'), gp('max_attempts')
        self.block_ttl, self.gen_period = gp('block_ttl_s'), gp('generator_period_s')
        self.blocked: dict[tuple, float] = {}          # (a, b) -> expiry time
        self.next_gen = self.now() + 5.0

        self.robots: dict[str, Runtime] = {}
        for name, ns, start in zip(gp('robots'), gp('namespaces'), gp('start_nodes')):
            agent = RobotAgent(self, name, ns, self.graph, start, self.on_result, self.on_progress)
            self.robots[name] = Runtime(agent)
            self.traffic.request(name, [start])            # it stands there

        self.create_service(SubmitTask, '/fms/submit_task', self.srv_submit)
        self.create_service(CancelTask, '/fms/cancel_task', self.srv_cancel)
        self.state_pub = self.create_publisher(FleetState, '/fms/fleet_state', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/fms/markers', 10)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'FMS up: robots {list(self.robots)}, {len(self.graph.nodes)} zones nodes')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, msg):
        self.get_logger().info(msg)

    # ================================================================ services
    def srv_submit(self, req, res):
        try:
            t = self.tasks.submit(req.pickup, req.dropoff, req.priority)
            res.accepted, res.task_id, res.message = True, t.id, f'{t.id} queued'
            self.log(f'{t.id} submitted: {t.pickup} -> {t.dropoff} (priority {t.priority})')
        except ValueError as e:
            res.accepted, res.message = False, str(e)
        return res

    def srv_cancel(self, req, res):
        try:
            t = self.tasks.get(req.task_id)
            if t.robot:
                self.release_robot(self.robots[t.robot], f'{t.id} cancelled')
            self.tasks.cancel(t.id)
            res.success, res.message = True, f'{t.id} cancelled'
        except (KeyError, ValueError) as e:
            res.success, res.message = False, str(e)
        return res

    # ================================================================ dispatch tick
    def tick(self):
        now = self.now()
        for edge, until in list(self.blocked.items()):          # 1. lane blocks expire
            if now > until:
                self.graph.unblock(*edge)
                del self.blocked[edge]
                self.log(f'lane {edge[0]}-{edge[1]} unblocked (block expired)')

        for name, r in self.robots.items():                      # 2. handling timers
            if r.timer_until and now >= r.timer_until:
                r.timer_until = 0.0
                self.handling_done(name, r)
            if r.agent.state == RECOVERING and now >= r.recover_until:
                r.agent.state = IDLE

        for name, r in self.robots.items():                      # 3. waiting robots retry
            if r.agent.state == WAITING:
                if not r.plan:
                    self.replan(name, r)
                else:
                    self.advance(name, r)

        cycle = self.traffic.find_deadlock()                     # 4. deadlock
        if cycle:
            prio = {n: self.tasks.get(self.robots[n].agent.task_id).priority
                    if self.robots[n].agent.task_id else -1 for n in cycle}
            victim = self.traffic.choose_victim(cycle, prio)
            self.log(f'DEADLOCK {cycle}: {victim} yields and re-routes')
            self.resolve_deadlock(victim, self.robots[victim])

        if self.gen_period > 0 and now >= self.next_gen:         # random task generator
            self.next_gen = now + self.gen_period
            p, d = self.generator.next()
            t = self.tasks.submit(p, d)
            self.log(f'generator: {t.id} {p} -> {d}')

        self.allocate()                                          # 5. allocation
        self.publish()                                           # 6. state + markers

    def allocate(self):
        free = [RobotInfo(n, r.agent.nearest_node())
                for n, r in self.robots.items() if r.agent.state == IDLE and not r.agent.task_id]
        for robot, task_id, eta in self.alloc.assign(free, self.tasks.queued()):
            t = self.tasks.transition(task_id, tm.ASSIGNED, f'assigned to {robot}')
            t.robot, t.eta_s, t.attempts = robot, eta, 0
            r = self.robots[robot]
            r.agent.task_id = task_id
            self.log(f'{task_id} -> {robot} (ETA {eta:.0f} s)')
            self.tasks.transition(task_id, tm.TO_PICKUP, f'{robot} driving to {t.pickup}')
            self.start_leg_to(robot, r, t.pickup)

    # ================================================================ plans and legs
    def start_leg_to(self, name, r, target):
        r.target = target
        r.target_yaw = self.graph.nodes[target].yaw
        self.replan(name, r)

    def replan(self, name, r):
        start = r.agent.nearest_node()
        result = self.graph.astar(start, r.target)
        t = self.tasks.get(r.agent.task_id)
        if result is None:
            r.plan, r.agent.state = [], WAITING
            t.info = f'no open route {start} -> {r.target}, waiting for a lane to reopen'
            return
        r.plan = result[0]
        t.route = list(r.plan)
        self.traffic.release_all(name, keep=[start])
        self.traffic.request(name, [start])
        self.advance(name, r)

    def advance(self, name, r):
        """Reserve as far along the plan as possible and drive there."""
        zones = self.graph.zones_on_path(r.plan)
        granted, blocked_at = self.traffic.request(name, zones)
        last_node = (len(granted) - 1) // 2                 # zones = node, edge, node, ...
        self.traffic.release(name, zones[2 * last_node + 1:len(granted)])   # no dangling lane
        if last_node == 0 and len(r.plan) > 1:
            r.agent.state = WAITING
            self.tasks.get(r.agent.task_id).info = f'{name} waiting for zone {blocked_at}'
            return
        r.leg_end = last_node
        r.agent.state = BUSY
        yaw = r.target_yaw if last_node == len(r.plan) - 1 else None
        r.agent.drive(r.plan[1:last_node + 1], yaw, from_node=r.plan[0])

    def on_progress(self, name, passed):
        """Release the zones behind the robot as it passes via-points."""
        r = self.robots[name]
        k = len(passed)                                     # robot is near plan[k]
        self.traffic.release(name, self.graph.zones_on_path(r.plan)[:2 * k])

    def on_result(self, name, ok, info):
        r = self.robots[name]
        t = self.tasks.get(r.agent.task_id) if r.agent.task_id else None
        if t is None or not t.active:
            return
        if not ok and info in NAV2_NOT_READY:
            # Nav2 not (yet) active: not the lane's fault. Don't count an attempt or block
            # anything, just retry from the dispatch loop.
            r.agent.state = WAITING
            t.info = f'{name}: {info}, retrying'
            return
        if ok:
            done = r.plan[:r.leg_end + 1]
            self.traffic.release(name, self.graph.zones_on_path(done)[:-1])
            r.plan = r.plan[r.leg_end:]
            if len(r.plan) > 1:                             # partial leg: continue
                self.advance(name, r)
            else:
                self.arrived(name, r, t)
        else:
            self.failed(name, r, t, info)

    def arrived(self, name, r, t):
        r.agent.state = BUSY
        r.timer_until = self.now() + self.handling_s
        if t.state == tm.TO_PICKUP:
            self.tasks.transition(t.id, tm.LOADING, f'{name} loading at {t.pickup}')
        elif t.state == tm.TO_DROP:
            self.tasks.transition(t.id, tm.UNLOADING, f'{name} unloading at {t.dropoff}')
        self.log(f'{t.id}: {name} {t.state}')

    def handling_done(self, name, r):
        t = self.tasks.get(r.agent.task_id)
        if t.state == tm.LOADING:
            t.attempts = 0
            self.tasks.transition(t.id, tm.TO_DROP, f'{name} driving to {t.dropoff}')
            self.start_leg_to(name, r, t.dropoff)
        elif t.state == tm.UNLOADING:
            self.tasks.transition(t.id, tm.DONE, f'delivered by {name}')
            self.log(f'{t.id} DONE in {t.finished - t.created:.0f} s')
            r.agent.task_id, r.agent.state, r.plan = '', IDLE, []

    # ================================================================ failures
    def failed(self, name, r, t, info):
        t.attempts += 1
        a, b = self.failed_lane(r)
        if a and b and self.graph.edge(a, b).type != 'station_link':
            self.graph.block(a, b)
            self.blocked[(a, b)] = self.now() + self.block_ttl
            self.log(f'{t.id}: {name} failed ({info}) on lane {a}-{b} -> lane blocked for {self.block_ttl:.0f} s')
        else:
            self.log(f'{t.id}: {name} failed ({info})')
        if t.attempts <= self.max_attempts:
            t.info = f'attempt {t.attempts} failed ({info}), re-routing'
            self.replan(name, r)
            return
        if t.state in (tm.TO_PICKUP, tm.ASSIGNED):
            self.tasks.transition(t.id, tm.QUEUED, f'{name} failed {t.attempts}x, reassigning')
        else:
            self.tasks.transition(t.id, tm.FAILED, f'{name} failed {t.attempts}x with the load on board')
        self.release_robot(r, 'giving up', recover=True)

    def failed_lane(self, r):
        """The plan lane the robot was on when it failed: from its nearest plan node onwards."""
        if len(r.plan) < 2:
            return None, None
        x, y, _ = r.agent.pose
        pts = [self.graph.nodes[n] for n in r.plan]
        i = min(range(len(pts)), key=lambda k: math.hypot(pts[k].x - x, pts[k].y - y))
        for k in range(i, len(r.plan) - 1):            # first real lane ahead (skip station links)
            if self.graph.edge(r.plan[k], r.plan[k + 1]).type != 'station_link':
                return r.plan[k], r.plan[k + 1]
        return (r.plan[i], r.plan[i + 1]) if i + 1 < len(r.plan) else (r.plan[i - 1], r.plan[i])

    def release_robot(self, r, why, recover=False):
        r.agent.cancel()
        name = r.agent.name
        here = r.agent.nearest_node()
        self.traffic.release_all(name, keep=[here])
        self.traffic.request(name, [here])
        r.plan, r.timer_until, r.agent.task_id = [], 0.0, ''
        r.agent.state = RECOVERING if recover else IDLE
        r.recover_until = self.now() + 10.0
        self.log(f'{name} released ({why})')

    def resolve_deadlock(self, name, r):
        """Victim: re-route avoiding the lane it waits for; else give back its reservations ahead."""
        if len(r.plan) >= 2:
            a, b = r.plan[0], r.plan[1]
            self.graph.block(a, b)
            result = self.graph.astar(r.plan[0], r.target)
            self.graph.unblock(a, b)
            if result:
                r.plan = result[0]
                self.traffic.release_all(name, keep=[r.plan[0]])
                self.advance(name, r)
                return
        self.traffic.release_all(name, keep=[r.agent.nearest_node()])

    # ================================================================ publishing
    def publish(self):
        msg = FleetState()
        msg.stamp = self.get_clock().now().to_msg()
        for name, r in self.robots.items():
            s = RobotState(name=name, state=r.agent.state, task_id=r.agent.task_id,
                           current_node=r.agent.nearest_node(), reserved_zones=self.traffic.held(name))
            s.pose = Pose2D(x=r.agent.pose[0], y=r.agent.pose[1], theta=r.agent.pose[2])
            msg.robots.append(s)
        for t in self.tasks.tasks.values():
            m = TaskMsg(id=t.id, pickup=t.pickup, dropoff=t.dropoff, priority=t.priority, state=t.state,
                        robot=t.robot, eta_s=float(t.eta_s), attempts=t.attempts, route=t.route, info=t.info)
            m.created.sec = int(t.created)
            msg.tasks.append(m)
        self.state_pub.publish(msg)
        self.marker_pub.publish(self.markers())

    def markers(self) -> MarkerArray:
        arr, stamp = MarkerArray(), self.get_clock().now().to_msg()

        def mk(ns, mid, mtype, rgba, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp, m.ns, m.id, m.type = 'map', stamp, ns, mid, mtype
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
            return m

        held = {z for z, h in self.traffic.holders.items() if h}
        lanes = mk('lanes', 0, Marker.LINE_LIST, (0.6, 0.6, 0.6, 0.6), 0.05)
        busy = mk('reserved_lanes', 1, Marker.LINE_LIST, (1.0, 0.55, 0.0, 0.9), 0.12)
        blocked = mk('blocked_lanes', 2, Marker.LINE_LIST, (1.0, 0.0, 0.0, 1.0), 0.18)
        for e in self.graph.edges.values():
            a, b = self.graph.nodes[e.a], self.graph.nodes[e.b]
            target = blocked if e.blocked else busy if e.zone in held else lanes
            target.points += [Point(x=a.x, y=a.y, z=0.05), Point(x=b.x, y=b.y, z=0.05)]
        arr.markers += [lanes, busy, blocked]
        colors = {'pickup': (0.1, 0.8, 0.1, 1), 'dropoff': (0.9, 0.1, 0.1, 1),
                  'parking': (0.2, 0.3, 0.9, 1), 'intersection': (0.7, 0.7, 0.7, 1)}
        for i, n in enumerate(self.graph.nodes.values()):
            col = (1.0, 0.55, 0.0, 1) if n.id in held else colors[n.type]
            s = mk('zones', i, Marker.SPHERE, col, 0.35)
            s.pose.position.x, s.pose.position.y = n.x, n.y
            arr.markers.append(s)
            if n.type != 'intersection':
                txt = mk('labels', i, Marker.TEXT_VIEW_FACING, (1, 1, 1, 1), 0.5)
                txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = n.x, n.y + 0.7, 0.3
                txt.text = n.id
                arr.markers.append(txt)
        for i, (name, r) in enumerate(self.robots.items()):
            txt = mk('robot_status', i, Marker.TEXT_VIEW_FACING, (1, 1, 0.2, 1), 0.45)
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = r.agent.pose[0], r.agent.pose[1], 1.4
            t = self.tasks.get(r.agent.task_id) if r.agent.task_id else None
            txt.text = f'{name}: {r.agent.state}' + (f' | {t.id} {t.state} {t.pickup}->{t.dropoff}' if t else '')
            arr.markers.append(txt)
        return arr


def main():
    rclpy.init()
    node = FmsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
