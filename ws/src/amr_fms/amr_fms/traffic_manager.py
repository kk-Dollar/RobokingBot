"""Traffic management: zone reservations and deadlock detection.

Every zone (intersection node or lane edge) has a capacity: the narrow aisle and
intersections take 1 robot, wide aisles / corridors 2. A robot must RESERVE the
zones ahead of it before entering them and RELEASES them once it has passed.

request(): reserve the route's zones in order, as far as possible. The first full
zone stops the grant: the robot drives to the end of what it holds and WAITS there.

Deadlock: robots waiting for each other in a circle (r1 waits for a zone r2 holds,
r2 waits for one r1 holds). Detected as a cycle in the WAIT-FOR GRAPH
(edge r1 -> r2 = "r1 waits for r2"). Resolved by making the lowest-priority robot
in the cycle the victim: it gives up its plan and re-routes (or backs off).
"""


class TrafficManager:
    def __init__(self, capacities: dict[str, int]):
        self.capacity = dict(capacities)          # zone id -> max robots
        self.holders: dict[str, set[str]] = {}    # zone id -> robots holding it
        self.waiting_for: dict[str, str] = {}     # robot -> zone it is waiting for
        self.wait_seq: dict[str, int] = {}        # robot -> when it started waiting (FIFO order)
        self._seq = 0

    @classmethod
    def from_graph(cls, graph) -> 'TrafficManager':
        caps = {n.id: n.capacity for n in graph.nodes.values()}
        caps.update({e.zone: e.capacity for e in graph.edges.values()})
        return cls(caps)

    # ------------------------------------------------------------ reservations
    def free_for(self, robot: str, zone: str) -> bool:
        """Can `robot` have `zone` now? Capacity, plus FIFO fairness: a robot that has been
        waiting for the zone goes first. Without this, a robot that just stepped aside to let
        another pass would immediately re-take the zone it left (a livelock)."""
        h = self.holders.get(zone, set())
        if robot in h:
            return True
        if len(h) >= self.capacity.get(zone, 1):
            return False
        mine = self.wait_seq.get(robot, float('inf'))
        return not any(w != robot and z == zone and self.wait_seq.get(w, float('inf')) < mine
                       for w, z in self.waiting_for.items())

    def _wait(self, robot: str, zone: str) -> None:
        if self.waiting_for.get(robot) != zone:
            self._seq += 1
            self.waiting_for[robot] = zone
            self.wait_seq[robot] = self._seq

    def _stop_waiting(self, robot: str) -> None:
        self.waiting_for.pop(robot, None)
        self.wait_seq.pop(robot, None)

    def request(self, robot: str, zones: list[str]) -> tuple[list[str], str | None]:
        """Reserve zones in order until one is full.

        Returns (granted zones, the zone it is blocked at or None if all granted).
        """
        granted = []
        for z in zones:
            if not self.free_for(robot, z):
                self._wait(robot, z)
                return granted, z
            self.holders.setdefault(z, set()).add(robot)
            granted.append(z)
        self._stop_waiting(robot)
        return granted, None

    def release(self, robot: str, zones) -> None:
        for z in zones:
            self.holders.get(z, set()).discard(robot)

    def release_all(self, robot: str, keep=()) -> None:
        keep = set(keep)
        for z, h in self.holders.items():
            if z not in keep:
                h.discard(robot)
        self._stop_waiting(robot)

    def held(self, robot: str) -> list[str]:
        return sorted(z for z, h in self.holders.items() if robot in h)

    # ------------------------------------------------------------ deadlocks
    def wait_for_graph(self) -> dict[str, set[str]]:
        """robot -> robots it waits for (the holders of the zone it wants)."""
        return {r: self.holders.get(z, set()) - {r} for r, z in self.waiting_for.items()}

    def find_deadlock(self) -> list[str] | None:
        """A cycle in the wait-for graph (depth-first search), or None."""
        graph = self.wait_for_graph()
        state = {}                                 # robot -> 1 visiting, 2 done

        def dfs(r, stack):
            state[r] = 1
            stack.append(r)
            for nxt in sorted(graph.get(r, ())):
                if state.get(nxt) == 1:            # back edge -> cycle
                    return stack[stack.index(nxt):]
                if nxt not in state:
                    cyc = dfs(nxt, stack)
                    if cyc:
                        return cyc
            stack.pop()
            state[r] = 2
            return None

        for r in sorted(graph):
            if r not in state:
                cyc = dfs(r, [])
                if cyc:
                    return cyc
        return None

    @staticmethod
    def choose_victim(cycle: list[str], priority: dict[str, int]) -> str:
        """Lowest task priority yields; ties broken by name (deterministic)."""
        return min(cycle, key=lambda r: (priority.get(r, 0), r))

    @staticmethod
    def victim_order(cycle: list[str], priority: dict[str, int]) -> list[str]:
        """All robots of a deadlock cycle, in the order they should be asked to move aside:
        lowest task priority first. The first one that can actually move aside does."""
        return sorted(cycle, key=lambda r: (priority.get(r, 0), r))
