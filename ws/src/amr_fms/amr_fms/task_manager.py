"""Tasks, the task state machine, the task queue and a random task generator.

Pure Python (no ROS). Time comes from an injectable clock so tests are exact.

State machine (only these transitions are legal):

    QUEUED -> ASSIGNED -> TO_PICKUP -> LOADING -> TO_DROP -> UNLOADING -> DONE
      ^          |            |
      +----------+------------+   back to QUEUED = reassign to another robot
    any non-final state -> CANCELLED;  active states -> FAILED

Queue order: higher priority first, then oldest first (FIFO), so no task starves.
"""
import itertools
import random
import time
from dataclasses import dataclass, field

QUEUED, ASSIGNED, TO_PICKUP, LOADING = 'QUEUED', 'ASSIGNED', 'TO_PICKUP', 'LOADING'
TO_DROP, UNLOADING, DONE = 'TO_DROP', 'UNLOADING', 'DONE'
FAILED, CANCELLED = 'FAILED', 'CANCELLED'
FINAL = {DONE, FAILED, CANCELLED}

TRANSITIONS = {
    QUEUED: {ASSIGNED, CANCELLED},
    ASSIGNED: {TO_PICKUP, QUEUED, FAILED, CANCELLED},
    TO_PICKUP: {LOADING, QUEUED, FAILED, CANCELLED},      # QUEUED: give it to another robot
    LOADING: {TO_DROP, FAILED, CANCELLED},
    TO_DROP: {UNLOADING, FAILED, CANCELLED},              # load is on board: no reassign
    UNLOADING: {DONE, FAILED},
    DONE: set(), FAILED: set(), CANCELLED: set(),
}


@dataclass
class Task:
    id: str
    pickup: str
    dropoff: str
    priority: int = 0
    created: float = 0.0
    state: str = QUEUED
    robot: str = ''
    attempts: int = 0                      # navigation attempts on the current leg
    route: list[str] = field(default_factory=list)
    info: str = ''
    eta_s: float = 0.0
    history: list[tuple[float, str, str]] = field(default_factory=list)   # (time, state, info)
    finished: float = 0.0

    @property
    def active(self) -> bool:
        return self.state not in FINAL


class TaskManager:
    def __init__(self, pickups, dropoffs, clock=time.time):
        self.pickups, self.dropoffs = set(pickups), set(dropoffs)
        self.clock = clock
        self.tasks: dict[str, Task] = {}
        self._ids = itertools.count(1)

    def submit(self, pickup: str, dropoff: str, priority: int = 0) -> Task:
        if pickup not in self.pickups:
            raise ValueError(f'unknown pickup station {pickup!r} (valid: {sorted(self.pickups)})')
        if dropoff not in self.dropoffs:
            raise ValueError(f'unknown drop-off station {dropoff!r} (valid: {sorted(self.dropoffs)})')
        t = Task(id=f'T{next(self._ids):04d}', pickup=pickup, dropoff=dropoff,
                 priority=int(priority), created=self.clock())
        t.history.append((t.created, QUEUED, 'submitted'))
        self.tasks[t.id] = t
        return t

    def get(self, task_id: str) -> Task:
        return self.tasks[task_id]

    def transition(self, task_id: str, new_state: str, info: str = '') -> Task:
        t = self.tasks[task_id]
        if new_state not in TRANSITIONS[t.state]:
            raise ValueError(f'{task_id}: illegal transition {t.state} -> {new_state}')
        t.state, t.info = new_state, info
        now = self.clock()
        t.history.append((now, new_state, info))
        if new_state == QUEUED:
            t.robot, t.attempts, t.route = '', 0, []
        if new_state in FINAL:
            t.finished = now
        return t

    def cancel(self, task_id: str) -> Task:
        return self.transition(task_id, CANCELLED, 'cancelled by request')

    def queued(self) -> list[Task]:
        """Waiting tasks in dispatch order: priority (high first), then age (old first)."""
        return sorted((t for t in self.tasks.values() if t.state == QUEUED),
                      key=lambda t: (-t.priority, t.created, t.id))

    def active(self) -> list[Task]:
        return [t for t in self.tasks.values() if t.active]

    def stats(self) -> dict:
        counts = {s: 0 for s in TRANSITIONS}
        for t in self.tasks.values():
            counts[t.state] += 1
        done = [t.finished - t.created for t in self.tasks.values() if t.state == DONE]
        counts['avg_completion_s'] = round(sum(done) / len(done), 1) if done else 0.0
        return counts


class TaskGenerator:
    """Random transport jobs: a pickup station -> a drop-off station."""

    def __init__(self, pickups, dropoffs, seed=None):
        self.pickups, self.dropoffs = sorted(pickups), sorted(dropoffs)
        self.rng = random.Random(seed)

    def next(self) -> tuple[str, str]:
        return self.rng.choice(self.pickups), self.rng.choice(self.dropoffs)
