# RobokingBot: autonomous warehouse AMR with a fleet manager

A differential-drive AMR (1000 × 800 × 350 mm, 150 mm wheels) designed in Fusion 360. It is simulated
in Gazebo Fortress with ROS 2 Humble, navigates a 30 × 20 m warehouse autonomously with Nav2, and
takes transport jobs from a lightweight **Fleet Management System (FMS)**.

| | |
|---|---|
| CAD | `cad/warehouse_amr.f3d`, renders in `cad/images/`, original fusion2urdf export in `cad/fusion2urdf_export/` |
| Robot model | `ws/src/amr_description` (Xacro, CAD meshes, sensors, Gazebo plugins) |
| Warehouse + map | `ws/src/amr_gazebo` (generated world + zone graph), map in `ws/src/amr_bringup/maps/` |
| Navigation | `ws/src/amr_bringup` (EKF, SLAM, AMCL, Nav2, safety) |
| Backend | `ws/src/amr_fms` (FMS) + `ws/src/amr_interfaces` (messages / services) |
| Design spec | `docs/mechanical_design.md` |

---

## Demo videos

https://github.com/user-attachments/assets/35415841-5e4f-411e-bc73-98f93e8cb3a3



https://github.com/user-attachments/assets/8f3fa5dd-4b6f-4a58-af09-f447fa070d51





Screen recordings of the real simulation (Gazebo, RViz and the FMS terminal side by side). **Click a picture to
open the video** (it plays in the browser; if yours downloads it instead, the files are in [`demo/`](demo/)). Nothing was cut: the quiet parts are sped up and labelled (`8x`, `6x`, ...), and the moments that
matter play in real time (`real time (1x)`).

| Single robot (1:51) | 3 robots (1:59) |
|---|---|
| [![Single robot demo](demo/single_robot_preview.jpg)](demo/demo_single_robot.mp4?raw=true) | [![3 robot demo](demo/3_robots_preview.jpg)](demo/demo_3_robots.mp4?raw=true) |

**Single robot**: tasks `PK1:DP3` and `PK3:DP1`; an obstacle is dropped into the aisle during the second task.

| Video time | What happens |
|---|---|
| 0:08 | tasks submitted and assigned |
| 0:22-0:31 | task 1 unloaded and done, task 2 assigned |
| 0:32 | a grey cube is placed in the aisle in Gazebo (not on the map) |
| 0:45-0:55 | the robot reaches the cube and stops; Nav2 retries and runs its recoveries |
| 1:04 | Nav2 aborts, the FMS logs `lane E_A3-C_A3 blocked for 120 s` (red line in RViz) and re-routes |
| 1:19 | the robot reaches the pickup by the new route |
| 1:30-1:47 | delivered, the lane re-opens (`block expired`), the robot parks at PARK1 |

**3 robots**: three tasks, two of them to the same drop-off (DP2).

| Video time | What happens |
|---|---|
| 0:05 | allocation: each robot takes the pickup at its own end of the warehouse |
| 0:11-0:25 | the robots load one after the other |
| 0:35-0:40 | first two deliveries done, robot2 drives back to its parking bay |
| 0:49-0:51 | **deadlock**: robot1 sits in the dead-end station DP2 and wants out, robot3 sits in the only way in (E_A2) and wants DP2. The FMS detects the cycle and robot3 re-routes |
| 1:30 | last delivery done |
| 1:38-1:48 | all robots parked |

The 3-robot recording was made on a laptop that was also running both GUIs and the screen recorder, so the
simulation ran at about half real-time speed (the FMS reports `T0003 DONE in 66 s` while 121 s passed on the
wall clock). The speed labels refer to the video, not to the simulation.

---

## 1. Robot and sensors

![robot](cad/images/fusion_isometric.png)

- **Drive:** two drive wheels at mid-length plus a front and a rear caster. The robot turns in place
  about its centre (swept radius 0.64 m), which keeps narrow aisles workable.
- **Model:** visuals are the CAD meshes. Collisions are primitives (fast, stable contacts). The body
  inertia comes from CAD; the sensors use datasheet masses.

| Sensor | Mount | Job |
|---|---|---|
| **3D LiDAR** (16 ch, ±15°, 10 Hz) | mast, 0.55 m (lowest beam clears the body: 0.64 m · tan 15° + 0.35 m deck) | SLAM, localization, tall / overhanging obstacles |
| **2D LiDAR** (180°, 20 Hz) | front, 0.18 m | **safety** (collision monitor), fast front obstacle detection |
| **Depth camera** (87° HFOV, tilted 15° down) | front, 0.30 m | low obstacles below the 2D LiDAR plane |
| IMU (100 Hz) | centre | yaw rate for the odometry EKF |

## 2. Navigation stack

```
Gazebo (DiffDrive, sensors) ── ros_gz_bridge ──► ROS 2
 wheels (vx) + gyro (vyaw) ─► EKF ─► odom → base_footprint
 3D cloud ─► pointcloud_to_laserscan (0.3–2.0 m band, 360°) ─► slam_toolbox (mapping) / AMCL (map → odom)
 Nav2: Smac 2D planner ─► RotationShim + Regulated Pure Pursuit ─► velocity smoother ─► collision monitor ─► cmd_vel
 costmaps: voxel layer fed by 2D LiDAR + 3D LiDAR + depth camera; global obstacle layer for re-planning
```

- **Odometry:** each sensor gives what it measures best. The wheels give forward speed; the gyro
  gives yaw rate, because wheel yaw rate slips on spot turns.
- **Mapping:** slam_toolbox (graph SLAM with strict loop closure, since warehouse aisles look alike)
  on the flattened 3D scan. The map frame is aligned to the warehouse coordinates.
- **Planning:** Smac 2D (A\* on the costmap). A 1 m inflation keeps paths on the aisle centre lines.
- **Control:** rotate toward the path first, then follow it at 0.8 m/s with Regulated Pure Pursuit,
  slowing in tight turns and near obstacles.
- **Safety:** the collision monitor runs on the 2D LiDAR and is the last stage before the wheels.
  - Slowdown zone: 40 % speed.
  - **Approach mode:** limits any command that would collide within 1.2 s, but still allows backing away.
  - The robot stops if the LiDAR goes silent.

**Measured in simulation, against Gazebo ground truth:**

| | |
|---|---|
| Map accuracy (walls, racks, tables vs. true geometry) | 3.7 cm mean, 6.5 cm max |
| Localization (AMCL) at 7 stations | 1–4 cm |
| 7-station tour through all aisles, incl. the narrow aisle | 7/7 reached, docking within 8 cm |
| Obstacle appearing 1.5 m ahead at 0.8 m/s | stops with 0.79 m margin, then plans around it |
| Wall in the narrow aisle (not on the map) | Nav2 re-plans through another aisle |
| Low box (12 cm) / workbench top (0.75 m) | both in the costmap (depth camera / 3D LiDAR) |

## 3. Backend: Fleet Management System

```
 clients: /fms/submit_task, task generator           /fms/fleet_state, RViz markers
                 │                                              ▲
 ┌───────────────▼────────────── FMS node ─────────────────────┴───┐
 │ TaskManager ─► Allocator ─► Router (A* on zone graph) ─► TrafficManager │
 │  state machine  ETA + Hungarian   which aisles        zone reservations, deadlocks │
 │ RobotAgent per robot: zone route ─► NavigateThroughPoses ─► result / feedback │
 └──────────────────────────────┬──────────────────────────────────┘
                                ▼  per robot (namespaced): Nav2 plans and drives the real path
```

### Zone graph: the "zone pathway"
- The world generator writes, from the same description as the Gazebo world, a **topological graph**:
  24 nodes (intersections, stations, parking) and 31 lanes.
- Every node and lane is a **traffic zone with a capacity**: the narrow aisle and the intersections take 1
  robot, wide aisles and corridors take 2.
- The graph decides **which aisles** a robot uses. Nav2 still plans the metric path, so **no path is predefined**.

### A hybrid planner in four layers
| Layer | Algorithm | Decides |
|---|---|---|
| Fleet | ETA cost + **Hungarian assignment** | which robot does which task |
| Topological | **A\*** on the zone graph (straight-line heuristic, admissible) | the sequence of aisles / zones |
| Metric | **Smac A\*** on the costmap | the exact collision-free path |
| Reactive | **Regulated Pure Pursuit** + collision monitor | velocity right now |

### Components (`ws/src/amr_fms/amr_fms/`)
- **`task_manager.py`:**
  - task state machine `QUEUED → ASSIGNED → TO_PICKUP → LOADING → TO_DROP → UNLOADING → DONE`,
    plus `FAILED` / `CANCELLED`; illegal transitions are rejected;
  - queue ordered by **priority, then age** (no starvation);
  - random task generator.
- **`allocator.py`:**
  - ETA = A\* route length ÷ average speed + a turn penalty per direction change + load/unload time
    + the robot's remaining work;
  - the **Hungarian algorithm** (`scipy.optimize.linear_sum_assignment`) minimises the *total* ETA
    over the first N queued tasks (N = free robots), so priorities are respected.
- **`zone_graph.py`:** loader, **A\*** routing, lane blocking, the zones a route passes through.
- **`traffic_manager.py`:**
  - **zone reservations:** a robot reserves the zones ahead before entering and releases them behind;
    a full zone makes it **wait** at the last zone it holds;
  - **deadlock detection:** a cycle in the **wait-for graph** (DFS); the lowest-priority robot yields and re-routes.
- **`robot_agent.py`:**
  - turns a zone route into one `NavigateThroughPoses` goal;
  - via-points are the intersections **plus the middle of every long lane**, which pins the robot to the
    aisle the FMS reserved.
- **`fms_node.py`:**
  - 1 Hz dispatch loop: expire lane blocks → handling timers → waiting robots retry → deadlock check
    → allocation → publish;
  - services, `FleetState`, RViz markers (lanes, reserved zones in orange, blocked lanes in red, robot status).

### Failure handling
```
Nav2 fails (blocked aisle, no progress, …)
 → attempts ≤ 2: block that lane (expires after 120 s), A* re-route from the robot's position, retry
 → attempts > 2: pickup leg → task back to the queue (reassigned); load on board → FAILED; robot recovers
```

### Tests
- `ws/src/amr_fms/test/`: **34 unit tests**, no simulator needed:
  - A\* optimal on all 72 station pairs vs. a reference Dijkstra, with and without blocked lanes;
  - the state machine; the queue order; ETA; Hungarian vs. greedy;
  - reservations; 2- and 3-robot deadlock cycles; first-come-first-served zone fairness; the dead-end station swap.
- End to end in simulation: tasks submitted through the service are delivered (pickup → loading → drop-off
  → unloading → DONE), and an unknown station is rejected.

### Multi-robot (bonus): 3 AMRs

`ros2 launch amr_bringup multi_robot.launch.py` starts 3 robots (namespaces `robot1..3`, parked at PARK1..3),
each with its own sensors, EKF, AMCL and Nav2 stack, sharing one map. The FMS (`config:=fms_multi.yaml`)
coordinates them:

- **Task allocation:** Hungarian assignment over the free robots; every robot that finishes takes the next queued task.
- **Traffic management:** zone reservations with a **4-node horizon** that is extended while the robot moves.
  A robot only stops if the next zone is held by another robot, and capacity-1 zones (the narrow aisle,
  intersections, stations) are never shared.
- **Deadlock detection and recovery:** a cycle in the wait-for graph. The robots in the cycle are asked to give way,
  lowest task priority first: a robot **re-routes** if another route exists, otherwise **side-steps** to a free
  neighbouring node and re-plans. If the first robot cannot move (for example it sits in a dead-end station whose
  only exit is held by the other robot), the **next robot in the cycle is asked**.
- **Fairness:** a freed zone goes to the robot that has waited longest, so a robot that stepped aside to let
  another pass cannot immediately take the zone back (livelock).
- **Collision avoidance:** the robots see each other with their LiDARs (costmaps + collision monitor) underneath
  the traffic rules.
- **Idle robots return to their parking bay**, so they don't block stations.

**Measured (6 tasks, 3 robots, real-time factor about 0.97):**
- **6/6 delivered**; all robots back at parking afterwards.
- One deadlock (robot2 ↔ robot3, at PK2 / W_A2): detected, then robot2 side-stepped W_A2 → W_A1 and both completed.
- **Closest approach** between any two robot centres over the whole run: **2.78 m** (bodies are 1.0 × 0.8 m).
- Gazebo at 0.996 × real time, all 6 Nav2 lifecycle managers active.

**Recorded demo (3 tasks, two to the same drop-off DP2):** a head-on swap at the dead-end station DP2 (one robot
leaving it, one arriving) was detected and resolved within about 2 seconds by robot3 re-routing; all tasks were
delivered (see the video above).

**Startup notes:**
- Nav2 stacks start staggered after their robots publish odometry.
- CycloneDDS with a loopback config (`amr_bringup/config/multi_robot_env.sh`) is used, because FastDDS timed out
  lifecycle service replies with 3 Nav2 stacks on one machine.
- Source that file in every terminal of a 3-robot session.

## 4. Run it

```bash
cd ws && colcon build --symlink-install && source install/setup.bash

# Simulation + Nav2 + RViz (robot starts localized at PARK1)
ros2 launch amr_bringup navigation.launch.py
# Fleet manager (second terminal)
ros2 launch amr_fms fms.launch.py                    # add generator_period_s:=60 for random jobs
# Jobs (third terminal): pickup:dropoff[:priority]
ros2 run amr_fms submit_tasks PK1:DP3 PK3:DP1 PK2:DP2:5
ros2 topic echo /fms/fleet_state                     # RViz: add MarkerArray /fms/markers

# Mapping (to rebuild the map)
ros2 launch amr_bringup mapping.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f src/amr_bringup/maps/warehouse

# 3 robots (source the env file in EVERY terminal first)
source src/amr_bringup/config/multi_robot_env.sh
ros2 launch amr_bringup multi_robot.launch.py           # wait ~100 s: 6x "Managed nodes are active"
ros2 launch amr_fms fms.launch.py config:=fms_multi.yaml
ros2 run amr_fms submit_tasks PK1:DP1 PK2:DP2 PK3:DP3 PK2:DP1 PK1:DP3 PK3:DP2

# Unit tests
cd src/amr_fms && python3 -m pytest test/ -v
```

Troubleshooting: if goals are rejected, check `ros2 launch` output for "Managed nodes are active" twice
(localization and navigation). Rarely, Nav2 lifecycle start-up times out under load; restart the launch.
The FMS handles it safely: a rejected goal makes the robot wait and retry, without blocking lanes.

Requirements: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, `ros-humble-navigation2`, `ros-humble-slam-toolbox`,
`ros-humble-robot-localization`, `ros-humble-ros-gz`, `ros-humble-pointcloud-to-laserscan`, `python3-scipy`.

## 5. Warehouse

![warehouse map](docs/images/warehouse_map.png)

- 30 × 20 m, 8 pallet racks.
- Aisles: two wide two-way aisles (3 m), one **narrow single-lane aisle** (2 m), a cross aisle, and
  north and south corridors.
- Stations: 3 pickup stations (west), 3 drop docks (east), 3 parking bays.
- Test obstacles chosen per sensor: a tall pallet stack, a 12 cm box, and a workbench (only its legs reach the 2D LiDAR plane).
- The world and its zone graph are generated by `ws/src/amr_gazebo/tools/make_warehouse.py`.
