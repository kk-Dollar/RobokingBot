"""Task allocation: which robot does which task.

Cost of giving task T to robot R = estimated time to complete it (ETA):
    route R -> pickup -> dropoff (A* on the zone graph)
    time = length / avg_speed + turn_penalty * turns + handling (load + unload) + R's remaining work

Assignment: the Hungarian algorithm (scipy linear_sum_assignment) picks the
robot<->task matching with the smallest TOTAL ETA. Greedy "nearest robot first"
can be globally worse: robot A takes the task robot B was perfect for. With one
robot it reduces to "the queue's next task".

Priorities: only the first N queued tasks (N = free robots, queue already sorted
by priority then age) are offered, so urgent / old tasks are never skipped.
"""
import math
from dataclasses import dataclass

from scipy.optimize import linear_sum_assignment

from .zone_graph import ZoneGraph

UNREACHABLE = 1e9


@dataclass
class RobotInfo:
    name: str
    node: str                  # zone-graph node the robot is at (or nearest to)
    remaining_s: float = 0.0   # work it still has to finish before it is free


class Allocator:
    def __init__(self, graph: ZoneGraph, avg_speed=0.6, turn_penalty_s=3.0, handling_s=10.0):
        self.graph = graph
        self.avg_speed = avg_speed            # m/s, average incl. slowing at turns and docks
        self.turn_penalty_s = turn_penalty_s  # rotate in place at an intersection
        self.handling_s = handling_s          # load + unload

    def turns(self, path: list[str], min_angle_deg=30.0) -> int:
        """Number of direction changes along a route (each costs a rotate-in-place)."""
        n = 0
        for a, b, c in zip(path, path[1:], path[2:]):
            na, nb, nc = (self.graph.nodes[k] for k in (a, b, c))
            h1 = math.atan2(nb.y - na.y, nb.x - na.x)
            h2 = math.atan2(nc.y - nb.y, nc.x - nb.x)
            d = abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
            n += math.degrees(d) > min_angle_deg
        return n

    def travel_time(self, path: list[str]) -> float:
        return self.graph.path_length(path) / self.avg_speed + self.turns(path) * self.turn_penalty_s

    def eta(self, robot: RobotInfo, pickup: str, dropoff: str) -> float:
        leg1 = self.graph.astar(robot.node, pickup)
        leg2 = self.graph.astar(pickup, dropoff)
        if leg1 is None or leg2 is None:
            return UNREACHABLE
        return (robot.remaining_s + self.travel_time(leg1[0]) + self.travel_time(leg2[0])
                + self.handling_s)

    def assign(self, robots: list[RobotInfo], tasks: list) -> list[tuple[str, str, float]]:
        """Match free robots to queued tasks (tasks already in priority order).

        Returns [(robot_name, task_id, eta_s)], unreachable pairs left out.
        """
        if not robots or not tasks:
            return []
        offered = tasks[:len(robots)]
        cost = [[self.eta(r, t.pickup, t.dropoff) for t in offered] for r in robots]
        rows, cols = linear_sum_assignment(cost)
        return [(robots[i].name, offered[j].id, cost[i][j])
                for i, j in zip(rows, cols) if cost[i][j] < UNREACHABLE]
