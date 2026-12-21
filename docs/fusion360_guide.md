# Fusion 360: step-by-step guide to modelling the AMR

> Temporary working guide (to be removed before submission). It walks someone who has never used
> Fusion 360 through building the robot in `mechanical_design.md` and exporting it to URDF.
> Expected time: 2–3 hours.

Keyboard shortcuts are in **[brackets]**. All sizes are in **mm**. Positions are **(X, Y, Z)**, with
X = forward, Y = left, Z = up, and the origin on the ground under the robot centre.

---

## Part 0: Setup (5 min)

1. **Z-up orientation** (must be done *before* creating the design):
   click your avatar (top right) → **Preferences** → **General → Design** → set
   *Default modeling orientation* to **Z up** → Apply. Then start a **new design**
   (File → New Design), because the setting only applies to new designs.
2. **Units:** in the Browser (left panel), expand **Document Settings → Units** → click the pencil → **Millimeter**.
3. **Save** right away (Ctrl+S) as `warehouse_amr`.
4. Get used to the view:
   - the **ViewCube** (top right) gives Front / Top / Right views;
   - middle mouse drag = pan; Shift + middle drag = orbit; scroll = zoom.
5. **How the axes look with Z up:** the XY plane is the floor. The XZ plane is a vertical plane through the
   robot's centre line, which you use to sketch the side view. The YZ plane is a vertical plane across the robot.

### Three ideas you need

- **Component vs body:** a *body* is a solid shape. A *component* is a part that holds bodies.
  **Each component becomes one link in the URDF.** Every body inside a component merges into that link's mesh.
- **Activate before you draw:** right-click a component in the Browser and choose **Activate Component**
  (a radio dot appears next to it). New sketches and bodies go into the **active** component.
  Forgetting this is the most common mistake. Check the radio dot every time.
- **Sketch → Extrude:** draw a 2D sketch on a plane, then **Extrude [E]** it into 3D.
  - Use **Operation: New Body / Join** to add material.
  - Use **Operation: Cut** to remove material.

### Placing a sketch on a plane at a given height

When a part doesn't start at Z = 0, make an **offset plane**: **Construct → Offset Plane**, click the
XY plane in the Browser (under *Origin*), type the distance (for example `514`), then OK.
Sketch on that plane.

### Exact positions

In a sketch, draw roughly, then press **[D]** (Sketch Dimension): click a line or point and the origin
(or an axis), then type the exact value. When everything is fully dimensioned the lines turn **black**
(blue means not fully defined yet).

### Checking a position

Use **Inspect → Measure [I]**: click a point or edge, and it shows the X, Y, Z coordinates. Use it to check every sensor position.

---

## Part 1: Create the empty components (5 min)

In the Browser, right-click the top item (the root) → **New Component**. Create these 8, named **exactly** as
below (no spaces; the exporter depends on the names):

```
base_link
left_wheel
right_wheel
front_caster
rear_caster
lidar_3d_link
lidar_2d_link
camera_link
```

All 8 must sit **directly under the root**. If one ends up inside another, drag it back onto the root.

Right-click **base_link → Ground**, so it doesn't move when you make joints.

---

## Part 2: Chassis (`base_link`) (40 min)

**Activate `base_link`** (radio dot).

### 2.1 Body block
1. **Create Sketch** → click the **XY plane** (the floor).
2. **Sketch → Rectangle → Center Rectangle**: click the origin, drag out a rectangle.
3. **[D]** dimension it: **1000** along X, **800** along Y → **Finish Sketch**.
4. **[E] Extrude** the rectangle:
   - **Start: Offset → 40** (this is the ground clearance);
   - **Distance: 310** (the top is at 40 + 310 = **350**);
   - Operation: **New Body**.

### 2.2 Rounded corners
**Modify → Fillet [F]** → click the **4 vertical edges** → radius **40** → OK.

### 2.3 Make it hollow
**Modify → Shell** → click the **top face** → Inside thickness **3** → OK.
The box is now an open tray with 3 mm walls.

Then close the top with a deck:
1. Sketch on the **top face**.
2. **Project [P]** the outer edge (click the top face → OK).
3. Extrude it **3 mm downward**, **Join**.

Shelling keeps the mass realistic. A solid block would be about 670 kg.

### 2.4 Wheel wells (the wheels sit inside the body)
1. **Construct → Offset Plane** from the **XZ plane**, distance **295**.
   Check that the plane is on the left side (+Y). If not, use −295.
2. Sketch on that plane:
   - **Circle → Center Diameter**: centre at X = **0**, Z = **75**, diameter **180**.
   - With **[D]**, dimension the centre from the origin: 0 horizontally, 75 vertically.
3. **[E] Extrude**: Operation **Cut**, distance **120**, direction **outward** (away from the centre).
   Flip with the arrow if it cuts inward.
4. **Create → Mirror**: Type **Features**, select the cut feature from the Timeline (bottom bar),
   Mirror plane **XZ** → this makes the right wheel well.

### 2.5 Bumpers (front and rear)
1. Sketch on the **front face** of the body (the face at X = +500).
2. Draw a rectangle the full width (**800**), from Z = **40** to **100** (60 tall).
3. **[E] Extrude** **20 mm outward**, **New Body**. Rename the body `bumper_front` (double-click it in the Browser).
4. Repeat on the rear face, or **Mirror** the body across the **YZ plane**.

### 2.6 3D LiDAR mast
1. Sketch on the **top deck** (Z = 350): circle **Ø60** at the centre (0, 0).
2. **[E] Extrude** up **164 mm** (the top is at 514), **Join**.

### 2.7 2D LiDAR bracket (front)
The 2D LiDAR sits **just in front of** the front face. Its centre is at X = 530, so it spans X 500–560.
Give it a shelf to sit on:
1. **Construct → Offset Plane** from XY at **140**.
2. Sketch a rectangle from X = **500 to 570**, Y = **−40 to +40**.
3. Extrude **10 up** (the shelf top ends at Z = 150), **Join**.

### 2.8 Camera bracket (front)
1. Sketch on the front face: a small rectangle **60 × 20**, centred at Y = 0, Z = **275**.
2. Extrude **25 outward**, **Join**. The camera sits on top of it.

### 2.9 Top-deck details (visual only)
- **E-stop buttons:** 2 cylinders **Ø40 × 30** on the deck near the rear corners, at about (−420, ±320).
  Extrude as **New Body** and give them a red appearance.
- **LED strip:** a thin band 10 tall × 5 thick around the top edge (optional).

### 2.10 Internals (visual only; shows the mechanical design)
Still inside `base_link`, as separate **New Body** extrusions (make the shell transparent later to show them):

| Body | Size | Position |
|---|---|---|
| `battery` | 400 × 300 × 120 | centred at (0, 0), from Z = 45 up |
| `motor_left` / `motor_right` | cylinder Ø100 × 150, axis along Y | centre (0, ±200, 75) |
| `controller` | 250 × 200 × 80 | centre (250, 0), from Z = 45 up |
| `motor_driver_L/R` | 150 × 100 × 50 | next to each motor, e.g. (−150, ±200) |

For the motor cylinders:
- **Construct → Offset Plane** from XZ at **125**.
- Draw a circle Ø100 at (X 0, Z 75) and extrude **150** toward +Y (to 275).
- Mirror the result for the right motor.

---

## Part 3: Wheels (15 min)

### Left wheel
1. **Activate `left_wheel`**.
2. **Construct → Offset Plane** from XZ at **305** (the wheel's inner face; the centre is at 330, the width is 50).
3. Sketch: circle **Ø150** with its centre at X = **0**, Z = **75**.
4. **[E] Extrude** **50 outward** (+Y, to 355), **New Body**.
5. Optional tread detail: **Fillet** both outer edges at **R5**.

### Right wheel
Activate `right_wheel` and repeat with an offset plane at **−305**, extruding toward **−Y** (to −355).

Check with **[I] Measure**: the wheel centres are at **(0, ±330, 75)**, and the wheel bottoms touch Z = 0.

---

## Part 4: Casters (10 min)

1. **Activate `front_caster`**.
2. **Create → Sphere**:
   - click the **XY plane** and place the centre at **(400, 0)**, diameter **65**;
   - then **Modify → Move/Copy [M]** the sphere up **34.5 mm** in Z.
   - The bottom is now at **2 mm** above the ground. That's intended: the drive wheels carry the weight.
3. Optional: a small housing cylinder Ø70 × 20 above the ball, to make it look like a caster.
4. **Activate `rear_caster`** and repeat at **(−400, 0)**.

---

## Part 5: Sensors (20 min)

Each sensor is a simple shape. You can also download the vendor's free CAD and drag it in:
- Velodyne VLP-16 STEP from velodynelidar.com;
- Intel RealSense D435 STEP from intelrealsense.com;
- SICK TiM or Hokuyo models.

If you use vendor CAD, insert it **into the right component** (activate it first) and **Move** it so its
centre lands at the position below.

| Component | Shape | How to place it | Centre must be at |
|---|---|---|---|
| `lidar_3d_link` | cylinder **Ø103 × 72** | offset plane XY at **514**, circle at (0, 0), extrude 72 up | **(0, 0, 550)** |
| `lidar_2d_link` | cylinder **Ø60 × 60** | offset plane XY at **150**, circle at (530, 0), extrude 60 up | **(530, 0, 180)** |
| `camera_link` | box **25 (X) × 90 (Y) × 25 (Z)** | see below | **(530, 0, 300)**, tilted **15° down** |

**Camera:**
1. **Activate `camera_link`**.
2. Make an offset plane from XY at **287.5**.
3. Draw a centre rectangle at (530, 0), **25 (X) × 90 (Y)**, and extrude **25** up (Z 287.5 → 312.5).
4. Tilt it: **Modify → Move/Copy [M]** → select the body → **Move Type: Rotate** →
   - **Axis:** click the camera's **left side face** edge that runs along Y, or use **Set Pivot** to put
     the pivot at the box centre and pick the Y direction;
   - **Angle: 15°**, in the direction that tips the **front face down** (look from the Right view to check).

> The exporter (fusion2urdf) **does not export rotations**: every joint comes out with rpy = 0. The 15° tilt
> is therefore set in the URDF during the Xacro clean-up step. Tilt it in CAD anyway so the model looks right.

The IMU needs **no** CAD component. It is defined in the URDF.

---

## Part 6: Joint reference points (10 min)

Joints need a point to snap to on the parent (`base_link`).

1. **Activate `base_link`**.
2. Create a sketch on the **XZ plane** (the side view through the centre). With the **Point** tool and **[D]**,
   place points at:
   - `P_cam` (530, Z 300), `P_l2d` (530, Z 180), `P_l3d` (0, Z 550)
   - `P_fc` (400, Z 34.5), `P_rc` (−400, Z 34.5)
3. For the wheels, create a sketch on the **offset plane at 305** (and one at −305) with a point at (0, Z 75).
4. **Finish Sketch.** Keep these sketches **visible** while you make the joints.

---

## Part 7: Joints (15 min)

**Assemble → Joint [J]**. In the dialog:
- **Component 1 = the child** (the part that "moves").
- **Component 2 = the parent** (`base_link`).
- Select them **in that order**. The exporter takes the first as the child.

For each joint:
- click the snap point on the child (the centre of a circle or face; hover until a dot shows);
- then click the matching sketch point on `base_link`;
- set the **Motion** type;
- OK;
- then **rename the joint** in the Timeline / Browser (*Joints* folder; double-click to rename).

| Joint name | Component 1 (child): snap at | Component 2 (parent): snap at | Motion |
|---|---|---|---|
| `left_wheel_joint` | left_wheel: **inner face circle centre** | base_link point (0, 305, 75) | **Revolute**, axis **Y** |
| `right_wheel_joint` | right_wheel: inner face circle centre | base_link point (0, −305, 75) | **Revolute**, axis **Y** |
| `front_caster_joint` | front_caster: sphere centre | `P_fc` | **Rigid** |
| `rear_caster_joint` | rear_caster: sphere centre | `P_rc` | **Rigid** |
| `lidar_3d_joint` | lidar_3d_link: cylinder centre (middle) | `P_l3d` | **Rigid** |
| `lidar_2d_joint` | lidar_2d_link: cylinder centre | `P_l2d` | **Rigid** |
| `camera_joint` | camera_link: box centre | `P_cam` | **Rigid** |

Notes:
- **Don't set joint limits** on the wheels. With no limits, the exporter writes a *continuous* joint, which a wheel needs.
- If a part **jumps** when you click OK, the two snap points weren't at the same place. Press Ctrl+Z,
  check the snap points with **[I] Measure**, and redo it.
- Test: drag a wheel. It should spin about the Y axis and nothing else should move.

---

## Part 8: Materials and appearance (10 min)

- **Physical material** (this sets the mass in the URDF): right-click each body → **Physical Material** → drag in:
  - shell and bumpers → **Aluminum** (the shell is hollow, so this is fine) or **Steel** for the frame;
  - wheels → **Rubber**;
  - battery → you can leave it.
- **Appearance [A]** (colour only): orange or yellow paint for the shell, black rubber for the bumpers and wheels,
  red for the e-stops, dark grey for the sensors.
- Check the mass: right-click the **root → Properties**. Anything from about 50 to 120 kg is fine; the URDF sets the final values.

---

## Part 9: Export (15 min)

### 9.1 URDF with fusion2urdf (same plugin as BITBot2)
1. If it isn't installed: download the ROS 2 version of **fusion2urdf** (GitHub) and unzip it.
   Copy its `URDF_Exporter` folder into
   `%APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts\`.
2. In Fusion: **Utilities → Add-Ins → Scripts and Add-Ins [Shift+S]** → **Scripts** tab →
   select **URDF_Exporter** → **Run**.
3. Pick an output folder. It creates a package such as `warehouse_amr_description/` with `urdf/`, `meshes/` and `launch/`.
4. If it fails, the usual causes are:
   - a component name with spaces;
   - nested components;
   - a component that isn't connected by a joint;
   - no component named `base_link`.

### 9.2 Save the CAD for the submission
- **File → Export → .f3d** → `warehouse_amr.f3d`
- **File → Export → STEP** → `warehouse_amr.step`

### 9.3 Screenshots for the README
**File → Capture Image** (or a screenshot) of:
1. an **isometric** view;
2. a **side view** with the main dimensions (use **Inspect → Measure**, or a sketch with dimensions);
3. the **internals**: right-click the shell body → **Opacity Control** → 30 %.

### 9.4 Get the files to Linux
Easiest way: on GitHub, open the repo → **Add file → Upload files** → upload into a folder `cad/`:
- `cad/warehouse_amr.f3d`
- `cad/warehouse_amr.step`
- `cad/fusion2urdf_export/` (the whole exported package, zipped is fine)
- `cad/images/*.png`

On Linux, `git pull` and the files are there for the Xacro clean-up step.

---

## Final checklist

- [ ] Z-up, mm, origin on the ground under the centre, X forward
- [ ] 8 components, exact names, all directly under the root, base_link grounded
- [ ] Body 1000 × 800, from Z 40 to 350, hollow, wheel wells, bumpers, mast to 514
- [ ] Wheel centres (0, ±330, 75), Ø150 × 50
- [ ] Casters at (±400, 0, 34.5), Ø65
- [ ] 3D LiDAR centre (0, 0, 550); 2D LiDAR centre (530, 0, 180); camera centre (530, 0, 300), tilted 15° down
- [ ] 7 joints with exact names; wheels Revolute about Y with no limits; the rest Rigid
- [ ] Materials set; mass reasonable
- [ ] fusion2urdf export, `.f3d`, `.step` and screenshots uploaded to `cad/`
