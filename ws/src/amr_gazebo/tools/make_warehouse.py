#!/usr/bin/env python3
"""Generate the warehouse world and its zone graph from one description.

    python3 tools/make_warehouse.py        # writes worlds/warehouse.sdf + config/warehouse_zones.yaml

Layout (30 x 20 m, origin at the centre, x east, y north):

    y=+10 ┌──────────────────────────── wall ─────────────────────────────┐
          │ PARK2      north corridor (3.6 m)      [bench]          PARK3? │
    y=6.4 │        ████████ R4 ████████   │   ████████ R4 ████████         │
          │ PK3     wide aisle A3 (3.0 m)  │cross   wide aisle A3          DP3
    y=2.2 │        ████████ R3 ████████   │aisle ████████ R3 ████████       │
          │ PK2    NARROW aisle A2 (2.0 m) │(3 m)  NARROW aisle A2         DP2
    y=-1  │        ████████ R2 ████████   │   ████████ R2 ████████         │
          │ PK1     wide aisle A1 (3.0 m)  │       wide aisle A1           DP1
    y=-5.2│        ████████ R1 ████████   │   ████████ R1 ████████         │
          │ PARK1      south corridor (3.6 m)   [pallet]           PARK3   │
    y=-10 └────────────────────────────────────────────────────────────────┘
        x=-15   west transfer area  x=-8        x=0          x=8   east area  x=15

Pickup stations (PK, green) are on the west wall, drop docks (DP, red) on the
east wall, parking bays (blue) in the corners.

The zone graph is the *topological* map used by the FMS for route choice and
traffic control. It is NOT a path: Nav2 plans the metric path on the SLAM map.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

# ---------------------------------------------------------------- geometry
HALF_X, HALF_Y = 15.0, 10.0
WALL_T, WALL_H = 0.2, 3.0
RACK_H = 2.2
RACK_X = [(-8.0, -1.5), (1.5, 8.0)]                 # two rack blocks, cross aisle between
RACK_Y = [(-6.4, -5.2), (-2.2, -1.0), (1.0, 2.2), (5.2, 6.4)]   # R1..R4
# centre lines of the lanes between / around the racks
LANES = {'S': -8.2, 'A1': -3.7, 'A2': 0.0, 'A3': 3.7, 'N': 8.2}
NARROW = {'A2'}                                      # single-lane: one robot at a time
COLS_X = {'W': -10.0, 'C': 0.0, 'E': 10.0}           # west area, cross aisle, east area

STATION_X = 12.9                                     # docking pose distance from centre
PICKUPS = [('PK1', -4.0), ('PK2', 0.0), ('PK3', 4.0)]
DROPS = [('DP1', -4.0), ('DP2', 0.0), ('DP3', 4.0)]
PARKING = [('PARK1', -12.5, -8.3, 0.0), ('PARK2', -12.5, 8.3, 0.0),
           ('PARK3', 12.5, -8.3, math.pi)]
PILLARS = [(-11.5, 2.0), (-11.5, -2.0), (11.5, 2.0), (11.5, -2.0)]

# Static obstacles: name, x, y, z_bottom, size(x, y, z), rgb.  Chosen to
# exercise each sensor: tall (all sensors), low (below the 2D LiDAR plane, only
# depth camera / 3D LiDAR see it) and overhanging (bench top, only 3D / depth).
OBSTACLES = [
    ('pallet_stack', -4.0, -9.0, 0.0, (1.2, 1.0, 1.1), (0.55, 0.4, 0.25)),
    ('box_a1', -5.0, -2.6, 0.0, (0.6, 0.6, 0.6), (0.6, 0.45, 0.25)),
    ('low_box_a3', 4.5, 4.75, 0.0, (0.5, 0.4, 0.12), (0.8, 0.1, 0.1)),
    ('crate_e', 9.2, 6.0, 0.0, (0.8, 0.8, 0.9), (0.45, 0.35, 0.2)),
]
BENCH = ('workbench', -4.0, 9.3, 1.6, 0.8, 0.75)      # name, x, y, len, depth, top height


# ---------------------------------------------------------------- SDF helpers
def mat(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def box_visual(name, pose, size, rgb):
    return (f'<visual name="{name}"><pose>{pose}</pose>'
            f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
            f'{mat(rgb)}</visual>')


def box_collision(name, pose, size):
    return (f'<collision name="{name}"><pose>{pose}</pose>'
            f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
            f'</collision>')


def static_box(name, x, y, z0, size, rgb, yaw=0.0):
    p = f'{x} {y} {z0 + size[2] / 2} 0 0 {yaw}'
    return (f'<model name="{name}"><static>true</static><link name="link">'
            f'{box_collision("c", p, size)}{box_visual("v", p, size, rgb)}</link></model>')


def floor_pad(name, x, y, sx, sy, rgb):
    """Coloured floor marking: visual only, so sensors and physics ignore it."""
    return (f'<model name="{name}"><static>true</static><link name="link">'
            f'{box_visual("v", f"{x} {y} 0.001 0 0 0", (sx, sy, 0.002), rgb)}'
            f'</link></model>')


def rack(name, x0, x1, y0, y1):
    """Pallet rack: solid cargo body (what the LiDARs see) + blue uprights + orange beams."""
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    parts = [box_collision('c', f'{cx} {cy} {RACK_H / 2} 0 0 0', (lx, ly, RACK_H)),
             box_visual('cargo', f'{cx} {cy} {RACK_H / 2} 0 0 0', (lx - 0.02, ly - 0.02, RACK_H),
                        (0.62, 0.48, 0.3))]
    n_bays = max(1, round(lx / 2.7))
    for i in range(n_bays + 1):
        ux = x0 + i * lx / n_bays
        for uy in (y0, y1):
            parts.append(box_visual(f'up_{i}_{uy}', f'{ux} {uy} {RACK_H / 2} 0 0 0',
                                    (0.08, 0.08, RACK_H + 0.05), (0.1, 0.25, 0.7)))
    for lvl, z in enumerate((0.15, 1.1, RACK_H)):
        for uy in (y0, y1):
            parts.append(box_visual(f'beam_{lvl}_{uy}', f'{cx} {uy} {z} 0 0 0',
                                    (lx, 0.06, 0.1), (0.95, 0.45, 0.05)))
    return f'<model name="{name}"><static>true</static><link name="link">{"".join(parts)}</link></model>'


def bench(name, x, y, lx, ly, h):
    """Workbench: thin legs + top. The 2D LiDAR sees only the legs."""
    parts = [box_collision('top_c', f'{x} {y} {h - 0.03} 0 0 0', (lx, ly, 0.06)),
             box_visual('top', f'{x} {y} {h - 0.03} 0 0 0', (lx, ly, 0.06), (0.3, 0.3, 0.32))]
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        lp = f'{x + dx * (lx / 2 - 0.04)} {y + dy * (ly / 2 - 0.04)} {(h - 0.06) / 2} 0 0 0'
        parts.append(box_collision(f'leg{i}_c', lp, (0.04, 0.04, h - 0.06)))
        parts.append(box_visual(f'leg{i}', lp, (0.04, 0.04, h - 0.06), (0.2, 0.2, 0.2)))
    return f'<model name="{name}"><static>true</static><link name="link">{"".join(parts)}</link></model>'


def station_table(name, x, y, rgb):
    return static_box(name, x, y, 0.0, (0.8, 1.6, 0.8), rgb)


# ---------------------------------------------------------------- world
def world_sdf():
    m = []
    gray = (0.6, 0.6, 0.62)
    m.append(static_box('wall_n', 0, HALF_Y + WALL_T / 2, 0, (2 * HALF_X + 2 * WALL_T, WALL_T, WALL_H), gray))
    m.append(static_box('wall_s', 0, -HALF_Y - WALL_T / 2, 0, (2 * HALF_X + 2 * WALL_T, WALL_T, WALL_H), gray))
    m.append(static_box('wall_w', -HALF_X - WALL_T / 2, 0, 0, (WALL_T, 2 * HALF_Y, WALL_H), gray))
    m.append(static_box('wall_e', HALF_X + WALL_T / 2, 0, 0, (WALL_T, 2 * HALF_Y, WALL_H), gray))

    for bi, (x0, x1) in enumerate(RACK_X):
        for ri, (y0, y1) in enumerate(RACK_Y):
            m.append(rack(f'rack_R{ri + 1}_{"WE"[bi]}', x0, x1, y0, y1))

    for i, (px, py) in enumerate(PILLARS):
        m.append(static_box(f'pillar_{i}', px, py, 0, (0.4, 0.4, WALL_H), (0.75, 0.75, 0.75)))

    for name, sy in PICKUPS:
        m.append(station_table(f'table_{name}', -HALF_X + 0.4, sy, (0.2, 0.55, 0.2)))
        m.append(floor_pad(f'pad_{name}', -STATION_X, sy, 1.3, 1.1, (0.2, 0.8, 0.2)))
    for name, sy in DROPS:
        m.append(station_table(f'table_{name}', HALF_X - 0.4, sy, (0.6, 0.15, 0.15)))
        m.append(floor_pad(f'pad_{name}', STATION_X, sy, 1.3, 1.1, (0.85, 0.2, 0.2)))
    for name, px, py, _ in PARKING:
        m.append(floor_pad(f'pad_{name}', px, py, 1.3, 1.1, (0.2, 0.35, 0.9)))

    # yellow lane markings along the aisle centre lines (visual only)
    for lane, ly in LANES.items():
        m.append(floor_pad(f'lane_{lane}', 0, ly, 2 * HALF_X - 6, 0.06, (0.95, 0.8, 0.1)))

    for name, x, y, z0, size, rgb in OBSTACLES:
        m.append(static_box(name, x, y, z0, size, rgb))
    m.append(bench(*BENCH))

    body = '\n    '.join(m)
    return f"""<?xml version="1.0" ?>
<!--
  warehouse: 30 x 20 m warehouse for the AMR assignment.
  GENERATED by tools/make_warehouse.py. Edit that script, not this file.
-->
<sdf version="1.8">
  <world name="warehouse">
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          {mat((0.82, 0.82, 0.8))}
        </visual>
      </link>
    </model>

    {body}
  </world>
</sdf>
"""


# ---------------------------------------------------------------- zone graph
def zone_graph():
    """Nodes = intersections and stations, edges = lane segments (zones).

    Every node and every edge is a traffic zone with a capacity. The traffic
    manager reserves zones before a robot enters them.
    """
    nodes, edges = {}, []

    def node(nid, x, y, kind, yaw=None, cap=1):
        nodes[nid] = {'x': round(x, 3), 'y': round(y, 3), 'type': kind, 'capacity': cap}
        if yaw is not None:
            nodes[nid]['yaw'] = round(yaw, 4)

    for col, cx in COLS_X.items():
        for lane, ly in LANES.items():
            node(f'{col}_{lane}', cx, ly, 'intersection')

    def edge(a, b, kind, cap):
        edges.append({'from': a, 'to': b, 'type': kind, 'capacity': cap,
                      'zone': f'Z_{a}__{b}'})

    cols = list(COLS_X)
    for lane in LANES:              # east-west lane segments
        for c0, c1 in zip(cols, cols[1:]):
            if lane in NARROW:
                edge(f'{c0}_{lane}', f'{c1}_{lane}', 'narrow_aisle', 1)
            elif lane in ('S', 'N'):
                edge(f'{c0}_{lane}', f'{c1}_{lane}', 'corridor', 2)
            else:
                edge(f'{c0}_{lane}', f'{c1}_{lane}', 'aisle', 2)
    lanes = list(LANES)
    for col in cols:                # north-south segments in the open areas / cross aisle
        for l0, l1 in zip(lanes, lanes[1:]):
            edge(f'{col}_{l0}', f'{col}_{l1}', 'cross_aisle' if col == 'C' else 'transfer', 2)

    nearest = {ly: lane for lane, ly in LANES.items()}

    def lane_of(y):
        return nearest[min(nearest, key=lambda ly: abs(ly - y))]

    for name, sy in PICKUPS:
        node(name, -STATION_X, sy, 'pickup', yaw=math.pi)
        edge(name, f'W_{lane_of(sy)}', 'station_link', 1)
    for name, sy in DROPS:
        node(name, STATION_X, sy, 'dropoff', yaw=0.0)
        edge(name, f'E_{lane_of(sy)}', 'station_link', 1)
    for name, px, py, yaw in PARKING:
        node(name, px, py, 'parking', yaw=yaw)
        edge(name, f'{"W" if px < 0 else "E"}_{lane_of(py)}', 'station_link', 1)
    return nodes, edges


def zones_yaml():
    nodes, edges = zone_graph()
    out = ['# GENERATED by tools/make_warehouse.py: topological zone graph of the warehouse.',
           '# nodes: intersections + stations (each one is a capacity-limited zone)',
           '# edges: lane segments (zones). capacity 1 = single-lane, one robot at a time.',
           'frame_id: map', 'nodes:']
    for nid, n in nodes.items():
        extra = f", yaw: {n['yaw']}" if 'yaw' in n else ''
        out.append(f"  {nid}: {{x: {n['x']}, y: {n['y']}, type: {n['type']}, "
                   f"capacity: {n['capacity']}{extra}}}")
    out.append('edges:')
    for e in edges:
        out.append(f"  - {{from: {e['from']}, to: {e['to']}, type: {e['type']}, "
                   f"capacity: {e['capacity']}, zone: {e['zone']}}}")
    return '\n'.join(out) + '\n'


def main():
    os.makedirs(os.path.join(PKG, 'worlds'), exist_ok=True)
    os.makedirs(os.path.join(PKG, 'config'), exist_ok=True)
    with open(os.path.join(PKG, 'worlds', 'warehouse.sdf'), 'w') as f:
        f.write(world_sdf())
    with open(os.path.join(PKG, 'config', 'warehouse_zones.yaml'), 'w') as f:
        f.write(zones_yaml())
    n, e = zone_graph()
    print(f'wrote warehouse.sdf and warehouse_zones.yaml ({len(n)} nodes, {len(e)} edges)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
