# Backend architecture and algorithms: the Fleet Management System (FMS)

This document explains the backend that creates transport tasks, chooses a robot for each task, chooses a route,
keeps robots from blocking each other, and recovers when navigation fails. The code is in
`ws/src/amr_fms/` (logic and ROS node) and `ws/src/amr_interfaces/` (messages and services).

## 1. What the FMS does

| Requirement of the brief | Where it is solved |
|---|---|
| Generate transport tasks between pickup and drop-off | `submit_task` service, plus an optional random task generator |
| Assign and dispatch navigation goals | allocator (Hungarian, section 5.2) + robot agent (Nav2 goals, section 5.3) |
| Select efficient routes by distance or travel time | A\* on a zone graph (5.1); the allocator uses estimated time (5.2) |
| Track task status | task state machine (3.2) and the `/fms/fleet_state` topic |
| Handle blocked paths and navigation failures | lane blocking, re-routing, reassignment (5.6) |
| Bonus: several robots, traffic, deadlocks, narrow aisles | zone reservations, deadlock detection and recovery (5.4, 5.5) |

The FMS decides **what, who and which aisles**. It never plans a trajectory: Nav2 plans the real path on the SLAM map
and avoids obstacles. So no path is predefined.

## 2. Architecture

```
 clients: /fms/submit_task, task generator                    /fms/fleet_state, /fms/markers (RViz)
                  |                                                         ^
 +----------------v------------------ FMS node (fms_node.py) ---------------+-----------------+
 |                                                                                             |
 |   TaskManager --> Allocator --> ZoneGraph (A*) --> TrafficManager                           |
 |   task states     ETA cost +     which aisles       zone reservations,                       |
 |   priority queue  Hungarian      (blocked lanes     deadlock detection                       |
 |                                   skipped)                                                  |
 |                                                                                             |
 |   RobotAgent robot1      RobotAgent robot2      RobotAgent robot3                            |
 |   (zone route -> one NavigateThroughPoses goal; result and progress come back)              |
 +--------------------------------------------+-----------------------------------------------+
                                              | action: /<robot>/navigate_through_poses
 +--------------------------------------------v-----------------------------------------------+
 |  one full Nav2 stack per robot (namespace /robotN): Smac 2D planner, Regulated Pure Pursuit, |
 |  costmaps from 3 sensors, collision monitor, AMCL, EKF  ->  robot in Gazebo                 |
 +----------------------------------------------------------------------------------------------+
```

| File (`ws/src/amr_fms/amr_fms/`) | Responsibility | ROS needed |
|---|---|---|
| `zone_graph.py` | warehouse as a graph, A\* routing, blocked lanes | no |
| `task_manager.py` | tasks, state machine, priority queue, random generator | no |
| `allocator.py` | estimated time per (robot, task), Hungarian assignment | no |
| `traffic_manager.py` | zone reservations, wait-for graph, deadlock detection | no |
| `robot_agent.py` | one per robot: zone route to a Nav2 goal, result and progress | yes |
| `fms_node.py` | the ROS node: 1 Hz dispatch loop, services, topics, failure handling | yes |

The four decision modules do not import ROS, so they are unit-tested in milliseconds without a simulator. Only
`robot_agent.py` and `fms_node.py` talk to ROS.

## 3. Data model

### 3.1 Zone graph (the "zone pathway")

`ws/src/amr_gazebo/tools/make_warehouse.py` writes the Gazebo world **and** the zone graph
(`config/warehouse_zones.yaml`) from one description, so they cannot disagree.

- **24 nodes:** 15 intersections (3 columns by 5 lanes), 3 pickup stations, 3 drop docks, 3 parking bays.
- **31 lanes** (edges), each with a length, a type and a **capacity**: the narrow aisle, the station links and every
  intersection hold **1** robot; all other lanes (wide aisles, corridors, the cross aisle) hold **2**.
- Every node and every lane is a **traffic zone** that can be reserved.

### 3.2 Task state machine (`task_manager.py`)

```
QUEUED -> ASSIGNED -> TO_PICKUP -> LOADING -> TO_DROP -> UNLOADING -> DONE
   ^          |           |
   +----------+-----------+   back to QUEUED = given to another robot (reassignment)
 any unfinished state -> CANCELLED;  active states -> FAILED
```

Illegal transitions (for example `DONE -> TO_PICKUP`) raise an error. A task with the load on board
(`TO_DROP` and later) is never reassigned. The queue is ordered by **priority, then age**, so no task starves.

Robot states: `IDLE`, `BUSY`, `WAITING` (for a zone), `RECOVERING` (after a failure).

## 4. One task from start to finish

1. A client calls `/fms/submit_task` (pickup, drop-off, priority) or the generator creates a task. It is `QUEUED`.
2. Every second the dispatch loop gives the idle robots to the allocator, which picks the robot for each task.
   The task becomes `ASSIGNED`, then `TO_PICKUP`.
3. A\* finds a zone route from the robot's node to the pickup. The traffic manager reserves the first zones;
   the robot agent sends them to Nav2. Zones behind the robot are released as it drives, and the reservation is
   extended ahead.
4. At the pickup: `LOADING` (simulated, 5 s), then the same for the drop-off (`TO_DROP`, `UNLOADING`), then `DONE`.
5. An idle robot drives back to its parking bay after 5 s, so it does not block a station.

## 5. Algorithms

### 5.1 Routing: A\* on the zone graph

`f(n) = g(n) + h(n)`: `g` is the lane length driven so far, `h` is the straight-line distance to the goal. `h` never
overestimates a real route, so the route is **optimal**, and A\* expands far fewer nodes than Dijkstra (11 of 24 nodes
against 23 of 24 when the narrow aisle is blocked). Lanes marked **blocked** are skipped; if nothing is reachable the
result is `None`. This is how a navigation failure in one aisle makes every later route use another aisle. A call
takes about 30 microseconds.

### 5.2 Task allocation: estimated time and the Hungarian algorithm

The cost of giving task *T* to robot *R* is the estimated time to finish it:

```
ETA = remaining work of R
    + length(R -> pickup)  / 0.6 m/s + 3 s per turn      (turn = heading change over 30 degrees)
    + length(pickup -> drop-off) / 0.6 m/s + 3 s per turn
    + 10 s for loading and unloading
```

Routes come from A\*. The robots-by-tasks cost matrix is solved with the **Hungarian algorithm**
(`scipy.optimize.linear_sum_assignment`), which minimises the **total** time. Greedy "nearest robot first" can be
worse overall: one robot takes the task another was ideal for. Only the first *N* queued tasks (in priority order,
*N* = number of free robots) are offered, so urgent and old tasks are never skipped. Unreachable pairs are dropped.

### 5.3 From a zone route to Nav2 goals (the hybrid step)

The route (for example `PK2 -> W_A2 -> C_A2 -> E_A2 -> DP2`) is sent as **one `NavigateThroughPoses` goal**. The
poses are the intersections, **plus the middle of every lane longer than 6 m**, and the docking heading at the
station. Without the mid-lane points Nav2 could take a parallel aisle between two intersections, which would break the
reservations. Nav2 plans the real path between the poses and avoids obstacles. The result is four layers:

| Layer | Algorithm | Decides |
|---|---|---|
| Fleet | ETA cost + Hungarian | which robot does which task |
| Topological | A\* on the zone graph | the sequence of aisles |
| Metric | Smac 2D (A\* on the costmap) | the exact collision-free path |
| Reactive | Regulated Pure Pursuit + collision monitor | velocity right now |

### 5.4 Traffic management: zone reservations

A robot **reserves** zones before entering them and **releases** them once it has passed (from Nav2's feedback).
`request()` reserves along the route until it meets a full zone; the robot drives to the end of what it holds and
**waits** there (`WAITING`). With several robots only a **horizon of 4 nodes** is reserved at a time, extended while the
robot moves, so a robot never locks zones it cannot reach soon. With one robot the whole route is reserved. A lane is
never held without the node at its far end.

**Fairness (first come, first served):** a freed zone goes to the robot that has waited longest. Without this, a
robot that stepped aside to let another pass would immediately take its zone back.

### 5.5 Deadlock detection and recovery

A deadlock is a circle of robots each waiting for a zone another one holds. The traffic manager builds the
**wait-for graph** (robot -> robots holding the zone it wants) and looks for a **cycle** with a depth-first search.

Recovery asks the robots of the cycle to give way, **lowest task priority first** (an idle or homing robot counts
lowest). The first one that can, does:

1. **Re-route:** A\* with the lane it waits for temporarily blocked. If another route exists, it takes it.
2. **Side-step:** otherwise it moves to a free neighbouring node (not a zone someone else is waiting for), which
   frees the zone the others need, then plans again.
3. If it can do neither (for example it sits in a dead-end station whose only exit is held by the other robot), the
   **next robot in the cycle** is asked.

Example from the demo video: robot1 sits in the dead-end drop-off DP2 and wants out; robot3 sits in E_A2, the only way
in, and wants DP2. Robot1 cannot move, so robot3 is asked and re-routes. The FIFO rule then gives E_A2 to robot1, and
robot3 enters DP2 afterwards. It was resolved in about 2 seconds.

### 5.6 Failure handling and blocked paths

```
Nav2 fails (aborted: blocked aisle, no progress, ...)
  -> attempts += 1; the first real lane ahead of the robot is marked BLOCKED for 120 s (never a station link)
  -> attempts <= 2: A* again from the robot's position (the blocked lane is skipped) and retry
  -> attempts  > 2: pickup leg -> the task goes back to the queue (another robot);
                    load on board -> the task FAILED; the robot recovers for 10 s
Nav2 not ready yet (goal rejected / server missing): the robot waits and retries; no lane is blocked
No open route at all: the robot waits; the block expires after 120 s and the route is tried again
```

Blocks expire because obstacles move; a permanent block could make a station unreachable forever.

## 6. ROS interface

| Name | Type | Purpose |
|---|---|---|
| `/fms/submit_task` | service `SubmitTask` (pickup, dropoff, priority) | create a task; unknown stations are rejected |
| `/fms/cancel_task` | service `CancelTask` | cancel a task |
| `/fms/fleet_state` | topic `FleetState` (1 Hz) | all robots (state, task, node, pose, reserved zones) and all tasks (state, robot, route, info) |
| `/fms/markers` | topic `MarkerArray` | RViz: zones, reserved lanes (orange), blocked lanes (red), robots and their status |
| `/<robot>/navigate_through_poses` | action (Nav2) | the FMS is the client |

Parameters (`config/fms.yaml`, `config/fms_multi.yaml`): `robots`, `namespaces`, `start_nodes`, `avg_speed`,
`handling_time_s`, `max_attempts`, `block_ttl_s`, `generator_period_s`, `generator_seed`.

## 7. Design decisions

- **Own A\* next to Nav2's Smac planner.** They search different maps: Smac searches about 250,000 costmap cells
  for the exact path; the FMS searches 24 nodes for the sequence of aisles. The FMS needs aisles by name so it can
  reserve them, remember blocked lanes across robots, and compare many (robot, task) options quickly.
- **Decision logic separate from ROS.** The four brain modules are plain Python and fully unit-tested.
- **Zone reservation instead of a global trajectory scheduler.** Simple, easy to explain, and enough for narrow aisles
  and intersections. Collisions are still prevented physically by each robot's costmaps and collision monitor.
- **Built here instead of using Open-RMF.** The brief asks for a lightweight FMS that shows the architecture.
  Open-RMF's traffic schedule and negotiation are a more advanced version of the reservations and deadlock handling here.

## 8. Testing and results

- **34 unit tests** (`ws/src/amr_fms/test/`, no simulator): A\* optimal on all 72 station pairs against a reference
  Dijkstra with and without blocked lanes; the state machine; the queue order; ETA; Hungarian against greedy; zone
  capacities; FIFO fairness; two- and three-robot deadlock cycles; the dead-end station swap.
- **Simulation, one robot:** tasks are delivered; with a wall in the narrow aisle the FMS blocked the lane, re-routed
  through another aisle and delivered.
- **Simulation, three robots:** 6 of 6 tasks delivered, closest approach between two robots 2.78 m, deadlocks resolved
  (see the demo videos in the README).

## 9. Limitations

- Loading and unloading are simulated delays; there is no real payload handling.
- Zone reservations make robots wait at intersections. They are conservative, not optimal for throughput.
- The FMS is one process with no persistent storage: tasks are lost if it restarts.
- Deadlock recovery covers cycles that a re-route or a one-step side-step can break; it does not prove freedom from
  deadlock for every possible layout and task mix.
- Tested in simulation only, as the brief describes.
