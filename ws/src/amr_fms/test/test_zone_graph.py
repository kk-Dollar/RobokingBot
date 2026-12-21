"""Tests for the zone graph and A*.

Run (no ROS needed):
    cd ~/RobokingBot/ws/src/amr_fms && python3 -m pytest test/test_zone_graph.py -v

The loader tests pass already. The A* tests fail with NotImplementedError until
astar() is written; they then check it against a reference Dijkstra, so a
passing A* is provably optimal on this graph, not just matching hand-picked numbers.
"""
import heapq
import itertools
import os

import pytest

from amr_fms.zone_graph import ZoneGraph

ZONES = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_gazebo', 'config',
                     'warehouse_zones.yaml')
STATIONS = ['PK1', 'PK2', 'PK3', 'DP1', 'DP2', 'DP3', 'PARK1', 'PARK2', 'PARK3']


@pytest.fixture
def g():
    return ZoneGraph.from_yaml(ZONES)


def dijkstra(g, start, goal):
    """Reference shortest path (no heuristic). Used only to check A*."""
    dist, heap = {start: 0.0}, [(0.0, start)]
    while heap:
        d, n = heapq.heappop(heap)
        if n == goal:
            return d
        if d > dist[n]:
            continue
        for nb in g.neighbours[n]:
            if g.is_open(n, nb):
                nd = d + g.edge(n, nb).length
                if nd < dist.get(nb, float('inf')):
                    dist[nb] = nd
                    heapq.heappush(heap, (nd, nb))
    return None


def assert_valid_route(g, path, start, goal):
    assert path[0] == start and path[-1] == goal
    for a, b in zip(path, path[1:]):
        assert b in g.neighbours[a], f'{a}->{b} is not an edge'
        assert g.is_open(a, b), f'route uses blocked edge {a}->{b}'
    assert len(set(path)) == len(path), 'route visits a node twice'


# ------------------------------------------------------------------ loader
def test_loads_whole_graph(g):
    assert len(g.nodes) == 24
    assert len(g.edges) == 31


def test_narrow_aisle_is_single_lane(g):
    assert g.edge('W_A2', 'C_A2').type == 'narrow_aisle'
    assert g.edge('W_A2', 'C_A2').capacity == 1
    assert g.edge('W_A1', 'C_A1').capacity == 2


def test_edge_lengths_are_euclidean(g):
    assert g.edge('W_A2', 'C_A2').length == pytest.approx(10.0)
    assert g.edge('PK2', 'W_A2').length == pytest.approx(2.9)


def test_nearest_node(g):
    assert g.nearest_node(-9.6, 0.3) == 'W_A2'
    assert g.nearest_node(12.0, 0.1, types=('dropoff',)) == 'DP2'


def test_zones_on_path(g):
    zones = g.zones_on_path(['PK2', 'W_A2', 'C_A2'])
    assert zones == ['PK2', 'Z_PK2__W_A2', 'W_A2', 'Z_W_A2__C_A2', 'C_A2']


# ------------------------------------------------------------------ A*
def test_astar_straight_through_narrow_aisle(g):
    path, length = g.astar('PK2', 'DP2')
    assert path == ['PK2', 'W_A2', 'C_A2', 'E_A2', 'DP2']
    assert length == pytest.approx(25.8)


def test_astar_start_equals_goal(g):
    assert g.astar('PK1', 'PK1') == (['PK1'], 0.0)


def test_astar_routes_around_blocked_edge(g):
    g.block('W_A2', 'C_A2')                     # narrow aisle blocked
    path, length = g.astar('PK2', 'DP2')
    assert_valid_route(g, path, 'PK2', 'DP2')
    assert length == pytest.approx(33.2)        # detour via aisle A1 or A3 (+7.4 m)


def test_astar_unblock_restores_route(g):
    g.block('W_A2', 'C_A2')
    g.unblock('W_A2', 'C_A2')
    assert g.astar('PK2', 'DP2')[1] == pytest.approx(25.8)


def test_astar_returns_none_when_unreachable(g):
    g.block('PK2', 'W_A2')                      # the station's only link
    assert g.astar('PK2', 'DP2') is None


def test_astar_unknown_node_raises(g):
    with pytest.raises(KeyError):
        g.astar('PK9', 'DP1')


@pytest.mark.parametrize('blocked', [None, ('W_A2', 'C_A2'), ('C_S', 'E_S'), ('C_A1', 'C_A2')])
def test_astar_is_optimal_for_every_station_pair(g, blocked):
    """A* must match Dijkstra on every pair of stations (with and without a blocked lane)."""
    if blocked:
        g.block(*blocked)
    for s, t in itertools.permutations(STATIONS, 2):
        result = g.astar(s, t)
        expected = dijkstra(g, s, t)
        assert result is not None, f'{s}->{t} not found'
        path, length = result
        assert_valid_route(g, path, s, t)
        assert length == pytest.approx(g.path_length(path))
        assert length == pytest.approx(expected), f'{s}->{t}: A* {length:.2f} vs optimal {expected:.2f}'
