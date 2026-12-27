# Member B: code explanations

`hmc/camera.py`, `fpv.py`, `vehicle.py`, `view.py`

---

## 0. The three ideas behind everything

1. **Rotate.** The drone's attitude (roll φ, pitch θ, yaw ψ) is a rotation matrix
   `R = Rz(ψ) · Ry(θ) · Rx(φ)`. It turns a direction on the drone ("forward", "up")
   into a direction in the world. It is the same rotation the simulator uses: its third
   column is the thrust direction in equations (39)-(41).
2. **Project.** A camera turns a 3D point into a pixel: express the point relative to
   the camera (right, up, depth), then divide by depth:
   `sx = cx + F · right / depth`, `sy = cy − F · up / depth`.
   Far things are smaller because we divide by a bigger depth.
3. **Draw far things first** (painter's algorithm): sky → clouds → ground grid → trees
   → markers and text. Nearer things then cover farther ones.

Every picture in our part is these three steps. If you can explain one point going
through them, you can explain the whole part.

---

## 1. `camera.py`: the math (no Qt, no drawing)

**Purpose:** answers two questions every frame: *where is the camera and where does it
look?* and *where does a 3D point appear on the screen?*

### `rotation(phi, theta, psi)`
Builds the 3×3 matrix R by multiplying the three elementary rotations in the order
Z·Y·X, written out entry by entry. Read it by **columns**: column 1 is where the nose
points in the world, column 2 the left side, column 3 the thrust direction (body up).
The order matters: with X·Y·Z the yaw would not turn the thrust and the drone would
fly sideways to the picture.

### `apply(r, v)`
Matrix times vector: turns a body direction into a world direction.

### `class Camera`
Holds a position, three unit axes in the world (`right`, `up`, `forward`), a focal
length `F` in pixels and the screen centre `(cx, cy)`.

- `to_camera(p)`: subtract the camera position, then dot products with the three axes
  → (how far right, how far up, how deep).
- `project(p)`: the perspective divide above. Returns `None` if the point is behind the
  camera (depth < 0.1 m), because dividing by a negative depth would put it on the wrong
  side of the screen.
- `project_segment(a, b)`: a line that is partly behind the camera is **cut** at depth
  0.1 m before projecting. Without this, grid lines passing under the drone would flip
  across the screen.
- `horizon()`: returns the horizon as a line `a·sx + b·sy + c = 0`. For any pixel,
  `a·sx + b·sy + c` is proportional to the height of the view ray through it:
  negative = the ray goes down and hits the ground, zero = horizontal = the horizon.
  Works for any attitude, even upside down.
- `ground_polygon(w, h)`: walks around the 4 screen corners, keeps the corners below the
  horizon and adds the points where an edge crosses it. The result is the ground area
  to fill.

### `fpv_camera(pos, angles, w, h, fov=90°, tilt=15°)`
The camera on the drone. Position = the drone's position (no offset; a few cm would not
be visible). Axes = body axes turned by R, with forward raised by the **tilt**:
forward = `(cos τ, 0, sin τ)`, up = `(−sin τ, 0, cos τ)`, right = `(0, −1, 0)` (body y
points left). `F = (w/2) / tan(fov/2)`, so 400 px for an 800 px wide view.
Why the tilt: real FPV cameras are tilted up, because a drone flying forward has its
nose down. Level, our horizon is therefore 107 px below the screen centre.

### `orbit_camera(target, w, h, azimuth, elevation, distance, fov)`
A camera fixed in the world that looks at `target` from `distance` away:
`pos = target − distance · forward`. Used for the vehicle panel; because it does not
turn with the drone, yaw is visible.

---

## 2. `view.py`: the frame loop T2 and the screen layout

**Purpose:** `FlightView` is the widget the flight window shows. It runs task **T2**:
every 50 ms it takes the newest `State` and shows it.

### Layout
`FlightView` contains: `Scene` (the drawing area) on top, and below it the history
table (R8) and the parameter label (R9).

### `FlightView.__init__(get_state, config)`
- Keeps `get_state`, the only connection to the simulator (read only).
- Builds the table (10 rows × 7 columns, not editable, rows sized to the font, no
  scrollbar) and the parameter label.
- Sets **NoFocus** on every widget, so the arrow keys keep flying the drone instead of
  moving in the table.
- Starts a `QTimer` with `Qt.PreciseTimer`, every 50 ms → `tick()`.

### `tick()`: one release of T2
1. `start = time.perf_counter()`.
2. `state = get_state()`: **one snapshot**. The State is frozen (cannot change), so we
   can draw from it without holding the simulator's lock.
3. If `state.t` went back, Start was pressed → clear the history and the frame log.
4. **R8:** if 0.5 s of *simulated* time passed since the last row, add the state to
   `history` (a `deque(maxlen=10)`, newest first) and refill the table. Using simulated
   time means a stopped flight adds no rows.
5. **R9:** if `state.params` changed (mass changed in flight), refill the label.
6. `scene.repaint()`: draws **now** (`update()` would only ask Qt to draw later), so
   the whole frame's work is between two clock readings.
7. While flying, append `(start, finish)` to `frames`, the T2 log (R10).

### `render(painter, state, width, height, stats)`
Draws one frame, in this order: build the camera with `fpv_camera`, `fpv.draw` (scene),
`draw_nose`, `draw_velocity`, `vehicle.draw` (panel), `draw_readout`, `draw_status`.
It is a plain function, so tests can draw into an image without a window.

### The markers
- `draw_nose`: the white **W** where the nose points: a point 1000 m along body x,
  projected. A far point shows a *direction*. It sits 107 px below the centre because
  of the tilt.
- `draw_velocity`: the green circle where the drone **moves**: a point 1000 m along the
  velocity. Hidden below 0.3 m/s, and when moving backwards (behind the camera). With
  no air drag in the model the drone keeps its speed, so motion and nose often differ.

### `draw_readout`
Text top left: time, altitude, speed, speed relative to the nose
(`forward = vx cos ψ + vy sin ψ`, `right = vx sin ψ − vy cos ψ`, `up = vz`), missed
deadlines (R17), and the frame-rate line from `_stats()`. White text with a dark copy
1 px offset behind it, so it is readable on sky and ground.

### `draw_status`
"Stopped. Press Start or Enter." or "CRASHED" + the simulator's message on a red tint.

### `_stats()` and `save_frame_log(path)`
`_stats()`: over the last 20 frames, frame rate = 1 / average gap between frame starts,
work = average (finish − start). `save_frame_log()`: writes `t2_*.csv` with one line per
frame: start time, period since the previous frame, work, and late = 1 if work > 50 ms.
The flight window calls it after each flight, next to T1's `t1_*.csv`.

### `_show_history()` and `_show_params(p)`
Fill the table from `history` (two decimals; `round(v, 2) + 0.0` avoids showing
"-0.00"). The label lists the 9 vehicle parameters from `state.params`, method and time
steps from `config`; a value different from `config.params` (the start) is orange with
the start value next to it.

---

## 3. `fpv.py`: the first-person scene (R6, R11)

**Purpose:** draws what the drone's camera sees. `draw()` calls, back to front:
sky and ground → clouds → grid → trees.

### `horizon_frame()` and `draw_sky_ground()`
From `camera.horizon()` it gets the horizon line and its normal pointing to the sky.
The sky is a gradient over the whole screen (light at the horizon, blue above); the
ground polygon is painted over it (hazy at the horizon, dark green near). The gradients
follow the normal, so they turn with the horizon when the drone rolls. If the camera
looks straight up or down there is no horizon on screen: plain sky or plain ground.

### The endless grid (R11)
- `grid_spacing(z)`: 10 m, made 5× wider until altitude / spacing ≤ 3. Higher up a fine
  grid would become a grey smudge.
- `grid_lines(x, y, spacing)`: 30 lines on each side of the grid line **nearest the
  drone** (`round(x / spacing)`), in both directions. The lines are at fixed places in
  the world, so they slide past as the drone moves (that is what shows speed), and the
  set of lines moves along with the drone, so **the world never ends**.
- `draw_grid()`: each line through `project_segment`. The pen fades out towards the
  horizon, so the grid's far edge (300 m away) is never seen: a ground point at distance
  D appears about `F · z / D` pixels below the horizon, which tells where to fade.

### Trees
- `trees_near(x, y)`: the ground is cut into 40 m cells, at most one tree each. A cell's
  tree comes from `random.Random("tree ix iy")`: **the same seed always gives the same
  random numbers, so the same cell always gets the same tree**. Made once when the cell
  first comes near and kept in the `_trees` dictionary, so later frames just look it up.
- `draw_trees()`: skips trees behind the camera, sorts far → near, draws a brown trunk
  (a projected segment) and a round crown whose size is `F · radius / depth`. Trees
  fade out between 100 and 200 m so they do not pop up.

### Clouds
Same pattern: 300 m cells, 40 % have a cloud, 80–160 m high. A cloud is 4 round puffs;
each puff's centre is a real 3D point that is projected. Circles look the same at any
rotation, so clouds tilt with the horizon without extra math. They fade out towards
1500 m. Drawn before the grid, because they are usually far away.

---

## 4. `vehicle.py`: the vehicle image (R7)

**Purpose:** shows the drone itself in its current state, in a panel in the top right.
One function, `draw()`, top to bottom:

1. **Panel:** 30 % of the view width; `translate()` so (0, 0) is the panel corner;
   `setClipRect()` so nothing is drawn outside; dark rounded rectangle.
2. **Camera:** `orbit_camera` from behind on the left, 22° above, fixed in the world →
   roll, pitch **and yaw** are visible. `r = rotation(φ, θ, ψ)`.
3. **Arms:** six arm tips at 60° steps, counter-clockwise from the nose (rotor 1 in
   front, 2 and 3 on the left), turned by `r` and projected. Rotor 1's arm is red.
   This layout matches the torque equations: the tests check that a roll command speeds
   up the rotors drawn on the left, a pitch command those at the back.
4. **Discs:** 20 points on a circle around each tip, in the drone's plane, so a disc
   looks like a tilted ellipse when the drone tilts. Sorted far → near. Each disc is
   painted grey, then red (faster) or blue (slower) on top with transparency = how much
   that rotor differs from the **average of the six**; 0.5 % is already full colour,
   because manual torques change rotor speeds by only 0.2–1 %.
5. **Hub**, then the **thrust line**: along body up, length = thrust / weight
   (thrust = k · Σ ω²), so at hover it is one arm long.
6. **Text:** "Vehicle" or "CRASHED"; roll, pitch, yaw in degrees and the thrust.

---

## 5. One frame, start to finish

```
QTimer (50 ms) → FlightView.tick()
  state = get_state()                          ← newest State from T1, frozen
  table every 0.5 s, parameters if changed
  scene.repaint() → render(state):
      camera = fpv_camera(pos, angles)         ← rotate
      fpv.draw: sky, ground, clouds, grid, trees  ← project, far first
      W marker, velocity marker
      vehicle.draw: orbit camera, arms, discs, thrust
      readout, status
  frames.append((start, finish))               ← T2 log
```
A frame takes about 7 ms of the 50 ms period (measured).

---

## 6. Questions you may get, with short answers

- **What does T2 do and how often?** Every 50 ms a QTimer calls `tick()`: newest State,
  table, parameters, draw. Measured mean period 49.8 ms.
- **How do you know it really is 50 ms?** We log the start and finish of every frame
  (`t2_*.csv`) and show the frame rate on screen.
- **What if drawing takes long?** Python runs one thread at a time (interpreter lock),
  so long drawing delays T1. Measured: one 83 ms call caused 4 missed T1 deadlines.
  Our frames take ≈ 7 ms, so T1 had no misses.
- **Why can you draw without holding the lock?** States are frozen objects; T1 publishes
  a new one instead of changing the old one, so ours cannot change while we draw.
- **How is the world endless?** The grid is built around the drone every frame; trees
  and clouds are made per cell from a seeded generator, so any place has them.
- **Why is the horizon below the centre?** The camera is tilted up 15°, like real FPV
  cameras.
- **What does the green marker show?** Where the drone moves; the W shows where the
  nose points. Without drag they differ after a turn or while braking.
- **Why does the vehicle panel use colours for rotor speeds?** The differences are tiny
  (0.2–1 %); colours against the average make torque commands visible.
- **Why one row every 0.5 s in the table?** One row per frame would cover only 0.5 s in
  total and look frozen. Our choice; it is one constant.
- **Why does the flight stop at 85° pitch?** The Euler-angle equations divide by cos θ,
  which is zero at 90° (gimbal lock), so the simulator stops before it.
