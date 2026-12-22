"""Unit tests: task manager, allocator, traffic manager (no ROS needed).

    cd ~/RobokingBot/ws/src/amr_fms && python3 -m pytest test/ -v
"""
import os

import pytest

from amr_fms import task_manager as tm
from amr_fms.allocator import Allocator, RobotInfo, UNREACHABLE
from amr_fms.traffic_manager import TrafficManager
from amr_fms.zone_graph import ZoneGraph

ZONES = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_gazebo', 'config',
                     'warehouse_zones.yaml')
PK, DP = ['PK1', 'PK2', 'PK3'], ['DP1', 'DP2', 'DP3']


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 1.0
        return self.t


@pytest.fixture
def g():
    return ZoneGraph.from_yaml(ZONES)


@pytest.fixture
def mgr():
    return tm.TaskManager(PK, DP, clock=Clock())


# ------------------------------------------------------------------ task manager
def test_full_lifecycle(mgr):
    t = mgr.submit('PK1', 'DP2')
    for s in (tm.ASSIGNED, tm.TO_PICKUP, tm.LOADING, tm.TO_DROP, tm.UNLOADING, tm.DONE):
        mgr.transition(t.id, s)
    assert t.state == tm.DONE and not t.active
    assert [h[1] for h in t.history] == [tm.QUEUED, tm.ASSIGNED, tm.TO_PICKUP, tm.LOADING,
                                         tm.TO_DROP, tm.UNLOADING, tm.DONE]
    assert mgr.stats()['DONE'] == 1 and mgr.stats()['avg_completion_s'] > 0


def test_illegal_transitions_rejected(mgr):
    t = mgr.submit('PK1', 'DP2')
    with pytest.raises(ValueError):
        mgr.transition(t.id, tm.LOADING)              # cannot skip ahead
    for s in (tm.ASSIGNED, tm.TO_PICKUP, tm.LOADING, tm.TO_DROP):
        mgr.transition(t.id, s)
    with pytest.raises(ValueError):
        mgr.transition(t.id, tm.QUEUED)               # load on board: no reassign
    mgr.transition(t.id, tm.UNLOADING)
    mgr.transition(t.id, tm.DONE)
    with pytest.raises(ValueError):
        mgr.cancel(t.id)                              # final state


def test_reassign_resets_robot(mgr):
    t = mgr.submit('PK1', 'DP2')
    mgr.transition(t.id, tm.ASSIGNED)
    t.robot, t.attempts = 'robot1', 2
    mgr.transition(t.id, tm.TO_PICKUP)
    mgr.transition(t.id, tm.QUEUED, 'robot1 failed')
    assert t.robot == '' and t.attempts == 0


def test_unknown_station_rejected(mgr):
    with pytest.raises(ValueError):
        mgr.submit('DP1', 'DP2')
    with pytest.raises(ValueError):
        mgr.submit('PK1', 'PK2')


def test_queue_priority_then_fifo(mgr):
    a = mgr.submit('PK1', 'DP1')
    b = mgr.submit('PK2', 'DP2', priority=5)
    c = mgr.submit('PK3', 'DP3')
    assert [t.id for t in mgr.queued()] == [b.id, a.id, c.id]


def test_generator_valid_and_reproducible():
    g1, g2 = tm.TaskGenerator(PK, DP, seed=7), tm.TaskGenerator(PK, DP, seed=7)
    jobs = [g1.next() for _ in range(20)]
    assert jobs == [g2.next() for _ in range(20)]
    assert all(p in PK and d in DP for p, d in jobs)


# ------------------------------------------------------------------ allocator
def test_turn_count(g):
    alloc = Allocator(g)
    assert alloc.turns(['PK2', 'W_A2', 'C_A2', 'E_A2', 'DP2']) == 0
    assert alloc.turns(['PK2', 'W_A2', 'W_A1', 'C_A1']) == 2


def test_eta_grows_with_distance(g):
    alloc = Allocator(g)
    near = alloc.eta(RobotInfo('r', 'W_A2'), 'PK2', 'DP2')
    far = alloc.eta(RobotInfo('r', 'E_N'), 'PK2', 'DP2')
    busy = alloc.eta(RobotInfo('r', 'W_A2', remaining_s=60), 'PK2', 'DP2')
    assert near < far and busy == pytest.approx(near + 60)


def test_eta_unreachable(g):
    g.block('PK2', 'W_A2')
    assert Allocator(g).eta(RobotInfo('r', 'W_A2'), 'PK2', 'DP2') == UNREACHABLE


def test_hungarian_beats_greedy(g, mgr):
    """Greedy would give robot A (west) the first task; Hungarian matches each robot to
    the task at its own end of the warehouse -> lower total ETA."""
    t1 = mgr.submit('PK1', 'DP1')          # west pickup
    t2 = mgr.submit('PK3', 'DP3')          # west pickup too, but robot B is near PK3
    alloc = Allocator(g)
    robots = [RobotInfo('A', 'W_S'), RobotInfo('B', 'W_N')]
    result = {r: t for r, t, _ in alloc.assign(robots, mgr.queued())}
    assert result == {'A': t1.id, 'B': t2.id}


def test_assign_respects_queue_order(g, mgr):
    low = mgr.submit('PK1', 'DP1')
    high = mgr.submit('PK3', 'DP3', priority=9)
    out = Allocator(g).assign([RobotInfo('A', 'W_S')], mgr.queued())
    assert out[0][1] == high.id and out[0][1] != low.id


# ------------------------------------------------------------------ traffic manager
def test_narrow_aisle_single_robot(g):
    tr = TrafficManager.from_graph(g)
    aisle = g.edge('W_A2', 'C_A2').zone
    assert tr.request('r1', ['W_A2', aisle, 'C_A2']) == (['W_A2', aisle, 'C_A2'], None)
    granted, blocked = tr.request('r2', ['W_A1', 'W_A2', aisle])
    assert granted == ['W_A1'] and blocked == 'W_A2'      # waits before the intersection
    tr.release('r1', ['W_A2', aisle])
    assert tr.request('r2', ['W_A2', aisle])[1] is None


def test_wide_aisle_holds_two(g):
    tr = TrafficManager.from_graph(g)
    aisle = g.edge('W_A1', 'C_A1').zone
    assert tr.request('r1', [aisle])[1] is None
    assert tr.request('r2', [aisle])[1] is None
    assert tr.request('r3', [aisle])[1] == aisle


def test_deadlock_detected_and_victim(g):
    tr = TrafficManager.from_graph(g)
    tr.request('r1', ['C_A2'])
    tr.request('r2', ['E_A2'])
    tr.request('r1', ['E_A2'])            # r1 waits for r2
    assert tr.find_deadlock() is None
    tr.request('r2', ['C_A2'])            # r2 waits for r1 -> cycle
    cycle = tr.find_deadlock()
    assert set(cycle) == {'r1', 'r2'}
    assert tr.choose_victim(cycle, {'r1': 5, 'r2': 0}) == 'r2'
    tr.release_all('r2')
    assert tr.find_deadlock() is None


def test_three_robot_cycle(g):
    tr = TrafficManager.from_graph(g)
    for r, z in (('a', 'W_A1'), ('b', 'C_A1'), ('c', 'E_A1')):
        tr.request(r, [z])
    for r, z in (('a', 'C_A1'), ('b', 'E_A1'), ('c', 'W_A1')):
        tr.request(r, [z])
    assert set(tr.find_deadlock()) == {'a', 'b', 'c'}


# ------------------------------------------------------------------ fairness + dead-end swap
def test_waiting_robot_gets_a_freed_zone_first(g):
    tr = TrafficManager.from_graph(g)
    tr.request('b', ['E_A2'])
    assert tr.request('a', ['E_A2'])[1] == 'E_A2'          # a waits for it
    tr.release('b', ['E_A2'])
    assert tr.request('c', ['E_A2'])[1] == 'E_A2'          # newcomer c must queue behind a
    assert tr.request('a', ['E_A2'])[1] is None            # a gets it


def test_two_waiters_do_not_block_each_other(g):
    tr = TrafficManager.from_graph(g)
    tr.request('x', ['E_A2'])
    tr.request('a', ['E_A2'])                              # a waits first
    tr.request('b', ['E_A2'])                              # then b
    tr.release('x', ['E_A2'])
    assert tr.request('b', ['E_A2'])[1] == 'E_A2'          # b is behind a
    assert tr.request('a', ['E_A2'])[1] is None            # a first
    tr.release('a', ['E_A2'])
    assert tr.request('b', ['E_A2'])[1] is None            # then b: no mutual blocking


def test_victim_order_lowest_priority_first():
    assert TrafficManager.victim_order(['r3', 'r1'], {'r1': -1, 'r3': 0}) == ['r1', 'r3']
    assert TrafficManager.victim_order(['b', 'a'], {}) == ['a', 'b']


def test_dead_end_station_swap_is_resolved_by_the_other_robot(g):
    """robot1 sits in dead-end DP2 and wants out through E_A2; robot3 sits in E_A2 and wants DP2.
    robot1 has no free neighbour (the FMS then asks robot3), robot3 steps back to E_A1; robot1
    must get E_A2 before robot3 can come back (FIFO), then robot3 enters DP2."""
    tr = TrafficManager.from_graph(g)
    out_lane = g.edge('DP2', 'E_A2').zone
    tr.request('robot1', ['DP2'])
    tr.request('robot3', ['E_A2'])
    assert tr.request('robot1', ['DP2', out_lane, 'E_A2'])[1] == 'E_A2'
    tr.release('robot1', [out_lane])                       # the FMS drops a lane it cannot cross
    assert tr.request('robot3', ['E_A2', out_lane, 'DP2'])[1] == 'DP2'
    tr.release('robot3', [out_lane])
    cycle = tr.find_deadlock()
    assert set(cycle) == {'robot1', 'robot3'}
    assert TrafficManager.victim_order(cycle, {'robot1': -1, 'robot3': 0}) == ['robot1', 'robot3']
    # robot1 cannot side-step: its only neighbour E_A2 is held by robot3
    assert not tr.free_for('robot1', 'E_A2')
    # robot3 side-steps to E_A1 (frees E_A2 on arrival)
    tr.release_all('robot3', keep=['E_A1'])
    tr.request('robot3', ['E_A1'])
    assert tr.find_deadlock() is None
    # robot3 tries to go straight back: robot1 was waiting first, so robot3 must wait
    lane_13 = g.edge('E_A1', 'E_A2').zone
    assert tr.request('robot3', ['E_A1', lane_13, 'E_A2'])[1] == 'E_A2'
    tr.release('robot3', [lane_13])
    assert tr.request('robot1', [out_lane, 'E_A2'])[1] is None
    tr.release_all('robot1', keep=['E_A2'])                # robot1 leaves DP2 for E_A2 and on
    tr.release_all('robot1')
    assert tr.request('robot3', ['E_A2', out_lane, 'DP2'])[1] is None
