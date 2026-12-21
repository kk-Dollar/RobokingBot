# Mechanical design specification: warehouse AMR

This spec is the source for the Fusion 360 model. The URDF (`ws/src/amr_description`) uses the
same numbers, so the CAD export and the simulation agree.

All dimensions are in **mm**. Coordinates are in the robot frame:
- **origin** is on the ground, under the robot centre (midway between the two wheel contact points);
- **X** points forward, **Y** points left, **Z** points up.

---

## 1. Overall envelope

| Item | Value |
|---|---|
| Body length (X) | 1000 |
| Body width (Y) | 800 |
| Body height (ground → top deck) | 350 |
| Ground clearance (ground → body underside) | 40 |
| Drive wheel diameter / width | 150 / 50 |
| Wheel track (wheel centre to wheel centre, Y) | 660 → wheels at Y = ±330 |
| Wheel axle position | X = 0, Z = 75 (mid-length, so the robot turns in place) |
| Target mass (empty) | ≈ 80 kg |
| Max speed / acceleration | 1.2 m/s / 1.0 m/s² |

Drive concept: **differential drive with two centre wheels, plus one caster at the front and one at the rear**.
The turning centre is the body centre, so the swept circle is the minimum possible (radius 640 mm).

---

## 2. Parts and placement

### 2.1 Chassis (`base_link`)
- Body shell: 1000 × 800, from Z = 40 to Z = 350. Fillet the vertical corners (R 30–50).
- Model it as a **hollow shell** (2–3 mm sheet or a frame plus panels), not a solid block. A solid
  aluminium block of this size would weigh about 670 kg and give wrong inertias in the URDF.
- **Wheel wells:** cut-outs about Ø180 × 70 wide, centred on X = 0, Y = ±330, Z = 75.
- **Front and rear bumpers:** rubber strips 20 thick × 60 high, Z = 40 → 100, across the full width,
  on the front and rear faces.
- **2D LiDAR mount:** a shelf on the front face (X 500 → 570, top at Z = 150). The scanner sits on
  it, ahead of the body, so it has a clear **180° horizontal view** forward.
- **Camera bracket:** a 60 × 20 × 25 block on the front face, centred at Z = 275.
- **Top deck:** flat load surface at Z = 350. Add **2 e-stop buttons** (Ø40, rear corners) and a
  **status LED strip** around the top edge. These are visual only.

### 2.2 Internals (shows the mechanical design, visual only)
| Part | Size (approx.) | Location |
|---|---|---|
| 2 × drive motor + gearbox (or hub motors) | Ø100 × 150 each | inboard of each wheel, on the axle line |
| Battery pack (48 V LiFePO₄) | 400 × 300 × 120 | centre, as low as possible (centre of gravity) |
| Controller / PC box | 250 × 200 × 80 | ahead of the battery |
| Motor drivers | 150 × 100 × 50 | next to the motors |

### 2.3 Drive wheels (`left_wheel`, `right_wheel`)
- Ø150 × 50 wide, polyurethane tread. Centres at **(0, +330, 75)** for the left wheel and **(0, −330, 75)** for the right.

### 2.4 Casters (`front_caster`, `rear_caster`)
- Ball or swivel casters with a **Ø65** contact. Centres at **X = +400** (front) and **X = −400** (rear), Y = 0.
- **The contact point sits 2 mm above the ground** (ball centre at Z = 34.5), so the drive wheels always carry the load.

### 2.5 Sensors
| Component name | Real-world reference | Size | Centre position (X, Y, Z) | Orientation |
|---|---|---|---|---|
| `lidar_3d_link` | Velodyne VLP-16 | Ø103 × 72 | (0, 0, **550**) | level |
| `lidar_2d_link` | SICK TiM / Hokuyo UST-10 | Ø60 × 60 | (**530**, 0, **180**) | level |
| `camera_link` | Intel RealSense D435 | 90 × 25 × 25 (Y wide) | (**530**, 0, **300**) | pitched **15° down** |
| `imu_link` | IMU board | small | (0, 0, 125) | level |

- **3D LiDAR mast:** a tube about Ø60 from the top deck (Z = 350) up to the LiDAR base (Z ≈ 514).
  It is part of `base_link`.
  The mast height is set by the lowest beam (−15°) clearing the body corners, which are 640 mm from the centre:
  640 × tan 15° = 172 mm, so the LiDAR must be at Z ≥ 350 + 172 = 522. 550 leaves a margin.
- **2D LiDAR:** its centre sits 30 mm ahead of the front face. That way a 180° scan never hits the robot's own body.
- **Depth camera:** a bracket on the front face. Tilting it 15° down puts the floor area just in front
  of the robot (low obstacles) inside its 58° vertical field of view.
- Vendor STEP models (Velodyne, Intel RealSense, SICK) can be inserted for realism. Simple shapes with
  the sizes above work just as well.

---

## 3. Fusion 360 modelling conventions (needed for the URDF export)

1. **Before you start:** set Preferences → General → Design → *Default modeling orientation* to **Z up**. Units: mm.
2. Put the **design origin** on the ground under the robot centre, with **+X forward**. The URDF frames
   come from the origin, so everything depends on this.
3. Put **one component per link**, all **directly under the root**. Don't nest components inside each
   other, because the exporter flattens or ignores nesting.
4. **Component names** (exactly these; the exporter usually adds `_1`, which is handled later):

   | Component | Contains |
   |---|---|
   | `base_link` | chassis shell, bumpers, mast, top-deck items, internals |
   | `left_wheel` | left wheel |
   | `right_wheel` | right wheel |
   | `front_caster` | front caster |
   | `rear_caster` | rear caster |
   | `lidar_3d_link` | 3D LiDAR body |
   | `lidar_2d_link` | 2D LiDAR body |
   | `camera_link` | depth camera body |

5. **Joints:** select the child component first, then the parent.

   | Joint name | Type | Child → parent | Axis |
   |---|---|---|---|
   | `left_wheel_joint` | Revolute | left_wheel → base_link | wheel axle (Y) |
   | `right_wheel_joint` | Revolute | right_wheel → base_link | wheel axle (Y) |
   | `front_caster_joint` | Rigid | front_caster → base_link | n/a |
   | `rear_caster_joint` | Rigid | rear_caster → base_link | n/a |
   | `lidar_3d_joint` | Rigid | lidar_3d_link → base_link | n/a |
   | `lidar_2d_joint` | Rigid | lidar_2d_link → base_link | n/a |
   | `camera_joint` | Rigid | camera_link → base_link | n/a |

   The joint origin of each sensor should sit at the **sensor's optical centre**, at the positions in §2.5.
   That's where the simulated beams start.
6. **Physical materials:** chassis aluminium (hollow), wheels rubber, so the exported masses are realistic.
   The URDF may override the masses to hit the 80 kg target.
7. **Export:**
   - Run the URDF exporter (fusion2urdf, ROS 2 version) to get `urdf/`, `meshes/*.stl` and `launch/`.
   - Also save the design itself: File → Export → `.f3d`, and a **STEP** (`.step`). These go into `cad/`
     in the repo for the submission.
   - Take screenshots: an isometric view, the side view with dimensions, and an internals view with the
     body made transparent.
