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
        self.home = ''                 # parking node the robot returns to when idle
        self.homing = False            # driving home (no task); can be interrupted by a task
        self.yielding = False          # side-stepping to break a deadlock, then re-plan
        self.idle_since = 0.0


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
        self.dl_logged: dict[tuple, float] = {}        # deadlock cycle -> last time it was logged
        self.next_gen = self.now() + 5.0

        self.robots: dict[str, Runtime] = {}
        for name, ns, start in zip(gp('robots'), gp('namespaces'), gp('start_nodes')):
            agent = RobotAgent(self, name, ns, self.graph, start, self.on_result, self.on_progress)
            self.robots[name] = Runtime(agent)
            self.robots[name].home = start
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
            key = tuple(sorted(cycle))
            if now - self.dl_logged.get(key, -99) > 10.0:         # log a cycle once per 10 s
                self.dl_logged[key] = now
                self.log(f'DEADLOCK {cycle}: asking the robots to move aside, lowest priority first')
            # The lowest-priority robot moves aside if it can; if it has no free neighbour
            # (e.g. it sits in a dead-end station), the next robot in the cycle is asked.
            for victim in self.traffic.victim_order(cycle, prio):
                if self.resolve_deadlock(victim, self.robots[victim]):
                    break

        if self.gen_period > 0 and now >= self.next_gen:         # random task generator
            self.next_gen = now + self.gen_period
            p, d = self.generator.next()
            t = self.tasks.submit(p, d)
            self.log(f'generator: {t.id} {p} -> {d}')

        self.allocate()                                          # 5. allocation
        self.send_idle_home(now)
        self.publish()                                           # 6. state + markers

    def allocate(self):
        free = [RobotInfo(n, r.agent.nearest_node()) for n, r in self.robots.items()
                if not r.agent.task_id and (r.agent.state == IDLE or r.homing)]
        for robot, task_id, eta in self.alloc.assign(free, self.tasks.queued()):
            r = self.robots[robot]
            if r.homing:                                     # a task beats going home
                r.agent.cancel()
                r.homing = False
                here = r.agent.nearest_node()
                self.traffic.release_all(robot, keep=[here])
                self.traffic.request(robot, [here])
            t = self.tasks.transition(task_id, tm.ASSIGNED, f'assigned to {robot}')
            t.robot, t.eta_s, t.attempts = robot, eta, 0
            r = self.robots[robot]
            r.agent.task_id = task_id
            self.log(f'{task_id} -> {robot} (ETA {eta:.0f} s)')
            self.tasks.transition(task_id, tm.TO_PICKUP, f'{robot} driving to {t.pickup}')
            self.start_leg_to(robot, r, t.pickup)

    def send_idle_home(self, now):
        """An idle robot left at a station blocks it: after 5 s idle, drive back to parking."""
        for name, r in self.robots.items():
            if r.agent.state != IDLE or r.agent.task_id or r.homing:
                r.idle_since = now
                continue
            if now - r.idle_since > 5.0 and r.agent.nearest_node() != r.home:
                r.homing = True
                self.log(f'{name} idle -> returning to {r.home}')
                self.start_leg_to(name, r, r.home)

    # ================================================================ plans and legs
    def start_leg_to(self, name, r, target):
        r.target = target
        r.target_yaw = self.graph.nodes[target].yaw
        self.replan(name, r)

    def replan(self, name, r):
        start = r.agent.nearest_node()
        result = self.graph.astar(start, r.target)
        t = self.tasks.get(r.agent.task_id) if r.agent.task_id else None
        if result is None:
            r.plan, r.agent.state = [], WAITING
            if t:
                t.info = f'no open route {start} -> {r.target}, waiting for a lane to reopen'
            return
        r.plan = result[0]
        if t:
            t.route = list(r.plan)
        self.traffic.release_all(name, keep=[start])
        self.traffic.request(name, [start])
        self.advance(name, r)

    HORIZON = 4      # nodes reserved ahead when several robots share the warehouse

    def advance(self, name, r):
        """Reserve as far along the plan as allowed and drive there.

        With several robots only a HORIZON of a few nodes is reserved at a time (and
        extended leg by leg): a robot never locks zones far ahead that it may not reach
        for a long time, e.g. if its Nav2 is not working. One robot reserves the whole route.
        """
        ahead = r.plan if len(self.robots) == 1 else r.plan[:self.HORIZON + 1]
        zones = self.graph.zones_on_path(ahead)
        granted, blocked_at = self.traffic.request(name, zones)
        last_node = (len(granted) - 1) // 2                 # zones = node, edge, node, ...
        self.traffic.release(name, zones[2 * last_node + 1:len(granted)])   # no dangling lane
        if last_node == 0 and len(r.plan) > 1:
            r.agent.state = WAITING
            if r.agent.task_id:
                self.tasks.get(r.agent.task_id).info = f'{name} waiting for zone {blocked_at}'
            return
        r.leg_end = last_node
        r.agent.state = BUSY
        r.agent.drive(r.plan[1:last_node + 1], self.leg_yaw(r, last_node), from_node=r.plan[0])

    def leg_yaw(self, r, end):
        """Heading at a leg's end: the docking heading at the target, otherwise the
        direction of the NEXT lane (so the robot never turns to a default heading
        at an intermediate stop and back again)."""
        if end >= len(r.plan) - 1:
            return r.target_yaw
        a, b = self.graph.nodes[r.plan[end]], self.graph.nodes[r.plan[end + 1]]
        return math.atan2(b.y - a.y, b.x - a.x)

    def on_progress(self, name, passed):
        """Release the zones behind the robot as it passes via-points, and extend its
        reservation ahead while it is still moving (no stop at the end of each leg)."""
        r = self.robots[name]
        k = len(passed)                                     # robot is near plan[k]
        self.traffic.release(name, self.graph.zones_on_path(r.plan)[:2 * k])
        if len(self.robots) == 1 or r.leg_end >= len(r.plan) - 1 or r.leg_end - k > 1:
            return                                          # whole route held, or end not near yet
        end = min(k + self.HORIZON, len(r.plan) - 1)
        zones = self.graph.zones_on_path(r.plan[k:end + 1])
        granted, _ = self.traffic.request(name, zones)
        last = k + (len(granted) - 1) // 2
        self.traffic.release(name, zones[2 * (last - k) + 1:len(granted)])
        if last > r.leg_end:                                # got more: send the longer route now
            r.plan = r.plan[k:]
            r.leg_end = last - k
            r.agent.drive(r.plan[1:r.leg_end + 1], self.leg_yaw(r, r.leg_end), from_node=r.plan[0])

    def on_result(self, name, ok, info):
        r = self.robots[name]
        t = self.tasks.get(r.agent.task_id) if r.agent.task_id else None
        if t is None and not (r.homing or r.yielding):
            return
        if t is not None and not t.active:
            return
        if not ok and info in NAV2_NOT_READY:
            # Nav2 not (yet) active: not the lane's fault. Don't count an attempt or block
            # anything, just retry from the dispatch loop.
            r.agent.state = WAITING
            here = r.plan[0] if r.plan else r.agent.nearest_node()
            self.traffic.release_all(name, keep=[here])   # don't block others meanwhile
            self.traffic.request(name, [here])
            if t:
                t.info = f'{name}: {info}, retrying'
            return
        if ok:
            done = r.plan[:r.leg_end + 1]
            self.traffic.release(name, self.graph.zones_on_path(done)[:-1])
            r.plan = r.plan[r.leg_end:]
            if len(r.plan) > 1:                             # partial leg: continue
                self.advance(name, r)
            elif r.yielding:                                # side-step done: plan again
                r.yielding = False
                self.replan(name, r)
            elif t is None:                                 # arrived home
                r.homing, r.agent.state = False, IDLE
                self.log(f'{name} parked at {r.home}')
            else:
                self.arrived(name, r, t)
        elif t is None:                                     # homing failed: just stay idle
            r.homing, r.yielding, r.agent.state, r.plan = False, False, IDLE, []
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

    def resolve_deadlock(self, name, r) -> bool:
        """Try to make `name` give way. True if it moved or re-routed, False if it cannot."""
        if len(r.plan) >= 2:                      # 1) another route that avoids the lane it waits for
            a, b = r.plan[0], r.plan[1]
            self.graph.block(a, b)
            result = self.graph.astar(r.plan[0], r.target)
            self.graph.unblock(a, b)
            if result:
                self.log(f'{name} re-routes to break the deadlock')
                r.plan = result[0]
                self.traffic.release_all(name, keep=[r.plan[0]])
                self.advance(name, r)
                return True
        # 2) no other route: SIDE-STEP to a free neighbouring node, releasing the zone the
        # others need, then re-plan from there.
        here = r.agent.nearest_node()
        wanted = {z for o, z in self.traffic.waiting_for.items() if o != name}
        for nb in sorted(self.graph.neighbours[here], key=lambda n: self.graph.nodes[n].type != 'intersection'):
            lane = self.graph.edge(here, nb)
            if (self.graph.is_open(here, nb) and nb not in wanted and lane.zone not in wanted
                    and self.traffic.free_for(name, nb) and self.traffic.free_for(name, lane.zone)):
                self.log(f'{name} side-steps {here} -> {nb} to break the deadlock')
                r.agent.cancel()
                r.plan, r.yielding = [here, nb], True
                self.traffic.release_all(name, keep=[here])
                self.advance(name, r)
                return True
        return False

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
        palette = [(0.1, 0.6, 1.0, 0.9), (1.0, 0.3, 0.8, 0.9), (0.2, 0.9, 0.4, 0.9), (1.0, 0.9, 0.1, 0.9)]
        for i, (name, r) in enumerate(self.robots.items()):
            body = mk('robots', i, Marker.CUBE, palette[i % len(palette)], 1.0)
            body.scale.y, body.scale.z = 0.8, 0.35
            body.pose.position.x, body.pose.position.y = r.agent.pose[0], r.agent.pose[1]
            body.pose.position.z = 0.2
            half = r.agent.pose[2] / 2
            body.pose.orientation.z, body.pose.orientation.w = math.sin(half), math.cos(half)
            arr.markers.append(body)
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
