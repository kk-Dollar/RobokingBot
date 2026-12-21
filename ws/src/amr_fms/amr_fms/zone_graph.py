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
import heapq  # noqa: F401  (used by your A* implementation)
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

        YOUR TURN: implement A* here (~25 lines). Step by step:

          1. Check start and goal exist:   self.nodes[start], self.nodes[goal]
          2. g_cost = {start: 0.0}         real distance from start to each node
             came_from = {}                to rebuild the path at the end
          3. open_heap = [(f, start)]      priority queue ordered by f = g + h
             h(n) = self.distance(n, goal) straight line: never overestimates,
                                           so A* stays optimal ("admissible")
          4. Loop while open_heap is not empty:
               f, current = heapq.heappop(open_heap)
               if current == goal: rebuild the path by walking came_from
                                   back to start, reverse it, return (path, g_cost[goal])
               for nb in self.neighbours[current]:
                   skip it if not self.is_open(current, nb)
                   new_g = g_cost[current] + self.edge(current, nb).length
                   if nb not in g_cost or new_g < g_cost[nb]:
                       remember it (g_cost, came_from) and push (new_g + h(nb), nb)
          5. Heap empty and goal never reached: return None

        Tests that check your implementation: test/test_zone_graph.py
        """
        raise NotImplementedError('A* is yours to write - see the steps above')

