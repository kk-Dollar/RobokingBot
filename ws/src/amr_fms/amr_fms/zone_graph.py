"""Zone graph: the FMS's topological map of the warehouse.

Nodes are intersections and stations; edges are lane segments. Every node and
edge is also a *traffic zone* with a capacity (1 = only one robot at a time,
e.g. the narrow aisle). The graph is generated together with the Gazebo world
by amr_gazebo/tools/make_warehouse.py, so both always match.

The graph only decides WHICH zones a robot passes through. Nav2 still plans the
metric path inside each leg, so no path is predefined.

Pure Python (no ROS), so it can be unit-tested directly:
    cd ws/src/amr_fms && python3 -m pytest test/test_zone_graph.py -v
"""
import heapq
import math
from dataclasses import dataclass, field

import yaml


@dataclass
class Node:
    id: str
    x: float
    y: float
    type: str                 # intersection | pickup | dropoff | parking
    capacity: int = 1
    yaw: float | None = None  # docking heading for stations


@dataclass
class Edge:
    a: str
    b: str
    type: str                 # aisle | narrow_aisle | corridor | cross_aisle | transfer | station_link
    capacity: int
    zone: str                 # traffic-zone id, e.g. "Z_C_A2__E_A2"
    length: float = 0.0
    blocked: bool = False     # set by the FMS after a navigation failure


@dataclass
class ZoneGraph:
    nodes: dict[str, Node] = field(default_factory=dict)
    edges: dict[frozenset, Edge] = field(default_factory=dict)       # {a, b} -> Edge
    neighbours: dict[str, list[str]] = field(default_factory=dict)  # adjacency list

    # ------------------------------------------------------------ loading
    @classmethod
    def from_yaml(cls, path: str) -> 'ZoneGraph':
        with open(path) as f:
            data = yaml.safe_load(f)
        g = cls()
        for nid, n in data['nodes'].items():
            g.nodes[nid] = Node(id=nid, x=float(n['x']), y=float(n['y']), type=n['type'],
                                capacity=int(n.get('capacity', 1)), yaw=n.get('yaw'))
            g.neighbours[nid] = []
        for e in data['edges']:
            a, b = e['from'], e['to']
            edge = Edge(a=a, b=b, type=e['type'], capacity=int(e['capacity']), zone=e['zone'],
                        length=g.distance(a, b))
            g.edges[frozenset((a, b))] = edge
            g.neighbours[a].append(b)      # lanes are two-way: add both directions
            g.neighbours[b].append(a)
        return g

    # ------------------------------------------------------------ helpers
    def distance(self, a: str, b: str) -> float:
        """Straight-line distance between two nodes (m)."""
        na, nb = self.nodes[a], self.nodes[b]
        return math.hypot(na.x - nb.x, na.y - nb.y)

    def edge(self, a: str, b: str) -> Edge:
        return self.edges[frozenset((a, b))]

    def is_open(self, a: str, b: str) -> bool:
        return not self.edge(a, b).blocked

    def block(self, a: str, b: str) -> None:
        """Mark a lane segment as blocked (A* must route around it)."""
        self.edge(a, b).blocked = True

    def unblock(self, a: str, b: str) -> None:
        self.edge(a, b).blocked = False

    def path_length(self, path: list[str]) -> float:
        return sum(self.edge(a, b).length for a, b in zip(path, path[1:]))

    def nearest_node(self, x: float, y: float, types: tuple[str, ...] = ('intersection',)) -> str:
        """Closest node of the given types to a map position (where is the robot?)."""
        return min((n for n in self.nodes.values() if n.type in types),
                   key=lambda n: math.hypot(n.x - x, n.y - y)).id

    def zones_on_path(self, path: list[str]) -> list[str]:
        """Traffic zones a route passes through, in order: node, edge, node, edge, ..."""
        zones = []
        for i, nid in enumerate(path):
            zones.append(nid)
            if i + 1 < len(path):
                zones.append(self.edge(nid, path[i + 1]).zone)
        return zones

    # ------------------------------------------------------------ routing
    def astar(self, start: str, goal: str) -> tuple[list[str], float] | None:
        """Shortest route from start to goal over OPEN edges.

        Returns (path, length): path is the list of node ids from start to goal
        (both included), length is the sum of edge lengths in metres.
        Returns None if the goal cannot be reached (e.g. every route blocked).
        Raises KeyError if start or goal is not a node.

        A*: always expand the node with the smallest f = g + h, where
          g = real distance travelled from start (sum of lane lengths)
          h = straight-line distance to the goal. It never overestimates the
              real remaining distance ("admissible"), so the result is optimal.
        After the call, self.last_expanded lists the nodes expanded, in order
        (handy to show how few nodes A* needs compared with Dijkstra).
        """
        def h(n: str) -> float:
            return self.distance(n, goal)

        self.nodes[start], self.nodes[goal]          # KeyError for unknown nodes

        g_cost = {start: 0.0}                        # best known distance start -> node
        came_from: dict[str, str] = {}               # node -> previous node on that best route
        open_heap = [(h(start), start)]              # (f, node), smallest f popped first
        closed: set[str] = set()                     # nodes already expanded
        self.last_expanded = []

        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in closed:                    # stale heap entry (a better one was handled)
                continue
            closed.add(current)
            self.last_expanded.append(current)

            if current == goal:                      # goal POPPED -> its g is final and optimal
                path = [goal]
                while path[-1] != start:             # walk the "came_from" links back to start
                    path.append(came_from[path[-1]])
                return path[::-1], g_cost[goal]

            for nb in self.neighbours[current]:
                if nb in closed or not self.is_open(current, nb):
                    continue                         # done already, or lane blocked
                new_g = g_cost[current] + self.edge(current, nb).length
                if new_g < g_cost.get(nb, math.inf):  # found a shorter route to nb
                    g_cost[nb] = new_g
                    came_from[nb] = current
                    heapq.heappush(open_heap, (new_g + h(nb), nb))

        return None                                  # heap empty: goal unreachable
