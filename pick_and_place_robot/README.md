# brick_arm: 5-axis brick-laying robot (ROS 2 Jazzy + Gazebo Harmonic)

A simulated arm picks bricks from a supply area and builds a structure.
**The robot asks you what to build**: a straight wall, a curved wall, a
circle, a box, a rectangle, a wall with a stepped arch opening or a room with
a doorway, how many
bricks, how many courses high and where. It works out every brick position, checks the arm can reach them,
builds it course by course, and **checks every brick it lays**: a separate
node, `wall_inspector`, compares each brick with its slot, and the arm picks
up and re-lays any brick that is misplaced or missing.

**The building site in Gazebo** is a fenced 30 × 30 m site on 80 × 80 m of
textured gravel, with a concrete work slab under the arm, a low yellow and
black safety barrier, pallets of bricks, a sand pile, a cement mixer and
mortar tub, a site cabin, a brick house going up with a scaffold, the site
road from the gate with a parked van, a skip, a timber stack, cement bags, a
water tank, a wheelbarrow, a portable toilet, a site board and trees, under a
blue sky with a low sun that casts shadows. The arm looks like an industrial robot: signal
yellow castings, dark motor housings, a bolted floor flange and rubber
finger pads. The scenery is decoration only: it is static and stays more
than 2.5 m from the arm, outside its reach.

![The whole building site in Gazebo](docs/images/site_overview.png)

![The arm at work on the concrete slab](docs/images/site_closeup.png)

![The Gazebo window 90 s into the default wall: start camera on the work area, real-time factor at the bottom right](docs/images/gazebo_window.png)

## New in 13.0.0 (version 13)

See [REPORT_v13.md](REPORT_v13.md) for the details and the Gazebo results.

* **The bricks ride on the robot** (`supply_style:=tray`, the default for a
  custom shape). A tray behind the arm holds 12 bricks: two side by side
  across the robot, six layers high. The robot no longer needs room for a
  pallet next to every position, so a custom shape is built from wherever
  the robot starts. The rest of the bricks wait on delivery pallets outside
  the barrier (y = -6.2 m). When the tray has no brick for the next piece,
  the robot folds the arm and stops with **LOAD THE TRAY**; load it and
  press **R** (or the *R tray loaded* button). With `auto_move:=true` it
  goes on by itself. In Gazebo the loading is simulated: the bricks are
  moved onto the tray and locked to it.
* **Up to 22 corners** for a custom shape (16 before).
* **Upload a floor plan.** *Upload floor plan (picture)...* under the
  corners reads a PNG or JPEG of a house plan. The thick outer walls become
  the corners, a white gap in them a doorway, a gap with thin lines across
  it a window (built as wall). The inside walls are drawn on the map as blue
  dashed guides; they are not built yet. A picture has no scale, so you type
  the longest side in metres (2 to 8.1 m; the house must fit inside the
  barrier). Examples: `docs/samples/smallhouse01.jpg`,
  `docs/samples/notch_outline.png`.
* The robot's footprint is bigger with the tray (`stations.BASE_RADIUS`
  0.57 m, was 0.42 m), so it keeps further from walls.
* The camera code that was half removed in the v12 folder is gone
  completely, and the files it left broken are repaired.

| Key | What it does |
|---|---|
| R | the tray is loaded: carry on building |

## New in 12.0.0 (version 12)

See [REPORT_v12.md](REPORT_v12.md) for the details and the Gazebo results.

* **The arm is fixed to the vehicle.** The pedestal and the arm stand on the
  chassis (in 11 the chassis turned under them), so the arm turns and moves
  with the base. Before it builds, the robot turns on the spot to face
  square to the site, because the arm's angles are measured from the chassis.
* **A tracked base.** Two rubber tracks replace the four wheels: on each
  side a sprocket (back, driven), two road wheels and an idler (front). It
  is a differential track drive (`brick_arm/tracks.py`): the same speed on
  both tracks drives straight, different speeds drive a curve, opposite
  speeds turn on the spot. Every sprocket, road wheel and idler turns by
  exactly belt distance / its radius. The base never slides sideways.
* **Start brick: Auto or Manual.** *2. Build settings -> Start building
  from*: Auto (the robot chooses), or Manual: click a brick on the plan
  (pink START outline). The robot lays that brick first (driving to where
  it reaches it), then walks each course from there. Launch argument:
  `start_slot:=N` (0 = Auto).
* **Driving by hand in real time.** The drive speed is in mm/s of your
  clock, even when Gazebo runs slower than real time. Change it while
  driving with **+ / -** (or E / Q) or the **Drive speed** slider. Hold two
  keys for a curve (W+A, W+D, S+A, S+D). After each key press the robot logs
  how far it really went and how fast (wall clock).
* **Hand driving fixed**: in 11 it crawled (each short step started from the
  measured position, which lags), ran on after the key was let go, crept
  at obstacles, paused between key presses, and B after driving mid-build
  parked it again. All fixed; see the report.

| Key | Tracks | Base |
|---|---|---|
| W / Up | both forwards | forward |
| S / Down | both back | back |
| A / Left, D / Right | opposite ways | turn on the spot |
| W+A, W+D, S+A, S+D | one slower | curve |
| + / - (E / Q) | | faster / slower by 50 mm/s |
| B / Enter | | build from here (turns square first) |
| N | | drive to the suggested position |

Limits: the tracks do not grip the ground through friction. Slides hold the
base and move it exactly as the tracks would, so it lands to the
millimetre. At real time, the most the base can do is 0.55 m/s x Gazebo's
real-time factor (about 180 mm/s on a PC where Gazebo runs at 0.33 x with
the camera on).

## New in 11.0.0 (version 11)

Version 11 drives the robot by holding a key, builds custom shapes it used
to refuse, moves the base faster and adds a wrist camera that finds every
brick. See [REPORT_v11.md](REPORT_v11.md).

![The window in version 11: hold-to-drive pad with Build here and Next, the key help beside it, the camera option, and the route round the house on the map (staged as during a build, W held, no Gazebo)](docs/images/v11_gui.png)

### 1. Drive the robot by holding a key

| Key | Button | What the base does |
|---|---|---|
| **W** or **Up arrow** (hold) | W forward | drives **forward, the way the robot faces** |
| **S** or **Down arrow** (hold) | S back | drives **backwards** (reverse) |
| **A** or **Left arrow** (hold) | A turn left | turns left on the spot |
| **D** or **Right arrow** (hold) | D turn right | turns right on the spot |
| *let go* | *let go* | **stops** (a smooth 0.25 s stop) |
| **B** or **Enter** | B build here | builds everything it can reach from where it stands |
| **N** | N next | drives itself to the position it suggests |

* **It moves only while the key or button is held.** The window sends the
  key 10 times a second; if the robot hears nothing for 0.4 s (a key let
  go, the window closed, a lost connection) it stops by itself.
* The wheels roll as it drives (skid steer: when it turns, the left and
  right wheels roll opposite ways).
* **It stops before it hits anything.** It looks 0.5 s of driving ahead:
  laid bricks, pallets, supply bricks and the safety barrier. The window
  then says what is in the way and where it stopped.
* Pressing a key **during a build** folds the arm first (it finishes the
  brick in hand), then you drive. Press **B** and it plans again from where
  you left it: "building from here, (x, y), facing ...: N piece(s) can be
  laid from here". **N** drives it to the next position it suggests.
* When it has built everything it can reach, it asks you to move it and
  suggests where ("MOVE THE ROBOT ... Or drive it anywhere with W/S/A/D and
  press B to build from there").

### 2. Custom shapes build from anywhere the robot can drive

Version 10.3 refused many custom buildings with "CAN'T BUILD: the robot
can't get to a place from which to lay course 1, piece 1". Version 11:

* **Paths go round corners.** The base finds its way on a 0.125 m grid
  round the walls (shortest way, then straightened), not only straight or
  with one turn.
* **It keeps clear only of what is already laid**, not of walls still to
  come, so it can stand where a later wall will be.
* **It may stand inside a shape** while there is still a way out. It is
  never walled in: the pieces that would close its way out are left until
  it is outside.
* **It looks one step ahead**, so it doesn't close a room while a wall
  that can only be laid from inside is still to do.
* Its bricks can be delivered inside the shape when it builds from inside.

The shape survey (11 shapes, closed and open, pallets and heaps = 44
plans): **39 plan** (10.3: about half). The 4 triangle plans are refused
on purpose (every wall runs along x or y), and one open wall reaching
(2.97, 3.02) with pallets is out of reach.

### 3. Faster base

| Speed | Joints | Straight lines | Base |
|---|---|---|---|
| Real robot | 1.5 rpm | 200 mm/s | 200 mm/s |
| Fast | 4.5 rpm | 500 mm/s | **400 mm/s** (was 200) |
| Fastest | 8 rpm | 800 mm/s | **500 mm/s** (was 200) |

The base slides allow 0.6 m/s and the wheels 8 rad/s (wheel speed at
500 mm/s: 4.6 rad/s).

### 4. The wrist camera finds the bricks

* An RGB-D camera on the gripper (400 x 300 pixels, 5 pictures a second,
  topic `/wrist_camera/depth_image`). Tick or untick **Camera finds the
  bricks (vision)** in the window, or `vision:=false` on the launch line.
* **Before picking**, the arm stops 0.30 m above the brick and looks. It
  finds the brick's top face (its height, its size, the patch nearest
  where the brick should be) and measures its centre and heading. If it
  is more than 4 mm or 2 deg off, the gripper is lined up again with
  what the camera saw.
* **After laying**, it looks at the brick from 0.30 m and says how far
  it is from its slot.
* It refuses a picture it can't trust and says why: the brick runs off
  the picture, the gripper hides part of it, or the patch is not a brick's
  size (two bricks run together). It then uses the site's position data
  for that brick.

**Measured in Gazebo** (22-piece house, Fastest):

| | Result |
|---|---|
| Bricks laid | **22/22, all in place** (worst 0.1 mm) |
| Found before picking | **22 of 22**; against Gazebo's true poses worst 0.6 mm, 0.0 deg, mean 0.4 mm |
| Laid bricks checked | **22 of 22**; worst 1.1 mm from the slot |
| 49-piece L-shape, 3 positions | **49/49, all in place**; found 49 of 49, checked 49 of 49 |
| Turned bricks (straight wall, 11 pieces; bricks turned 10-90 deg and shifted up to 20 mm in Gazebo, not in the plan) | **11/11, all in place**: the camera saw each turn and the gripper was lined up with it |

Limits: Gazebo's depth camera sees the see-through plan of the structure
as solid. The robot leaves the slots not yet laid out of the picture (and
the plan carries a visibility flag that the camera's mask excludes, for a
Gazebo that honours it). Where the plan of a higher course lies right
over a laid brick, the camera sees only the plan, so that brick is not
checked by the camera after laying (the log says so). The wall inspector
still uses Gazebo's poses for its safety checks.

Also fixed: the arm now starts at its home pose (it used to start at 0 and
fall until the controllers came up; with the camera on, the elbow could
stay stuck on its stop), and a square half brick counts as the same turned
90 deg.

## New in 10.3.0 (version 10.3)

Version 10.3 reworks the window and makes the robot controls answer at once.
See [REPORT_v10_3.md](REPORT_v10_3.md).

![The window: help box at the top, one panel, robot controls and Build at the bottom (controls shown as during a build, staged in the window without Gazebo; D pressed twice)](docs/images/v103_gui.png)

### 1. One panel, a fixed place for the explanation

* **No tabs any more** (no "1. Design", "2. Build and move" or "Report"):
  the left side is one panel, top to bottom: **the explanation box**,
  **1. What to build**, **2. Build settings** (scrolls on a small screen),
  then **Robot controls** and **Build in Gazebo / Stop** (always in view).
* **The explanation box** at the top has a fixed height. It says what the
  shape is, or what the field under the mouse means, and never pushes the
  rest of the panel up or down.
* The Report tab is gone; the check line above **Build in Gazebo** says how
  many pieces, how many courses and whether it is in reach.

### 2. Robot controls: keyboard and buttons, at once

| Key | Button | Moves the base |
|---|---|---|
| **W** or **Up arrow** | W forward | forward, **Y+** |
| **S** or **Down arrow** | S back | back, **Y-** |
| **A** or **Left arrow** | A left | left, **X-** |
| **D** or **Right arrow** | D right | right, **X+** |
| **N** | N next | to the next position the robot asked for |

* Keys and buttons do the same and can be mixed. Each press moves one
  **step** (0.25 m, set it next to the buttons); presses add up (up to
  1 m ahead of the base), and a target cross on the map shows where it is
  going the moment you press.
* The keys work whenever the cursor is not in a text box: click the map (or
  press Esc) after typing a number.
* **Faster reaction**: the window starts one helper with the build,
  `move_base serve:=true`, which stays running and sends each press the
  moment it happens. Measured in Gazebo: the robot gets the move
  **0.01 s** after the press. Before, every press started a new
  `ros2 run brick_arm move_base` (a few seconds each).
* The controls also work **while it builds**, not only when it asks to be
  moved: the arm lays the brick in its hand, folds up, the base checks the
  way is clear (it refuses to drive into the building or the supply, and
  says so), turns and drives, and the robot carries on from there. If you
  press several times before it has moved, it drives straight to the last
  place you sent it.
* **Fast simulation** (Build settings, on by default): Gazebo runs as fast
  as the computer can (`real_time_factor:=0`) instead of in real time; the
  robot moves at the speed chosen under **Robot speed** (below). Untick it
  to watch in real time.

### 3. A custom building: click its corners on the map

![Drawing a house: three corners clicked, one to go](docs/images/v103_gui_drawing.png)

* Choose **custom**, then **click on the map** to put the corners down one
  after another. Every wall runs along x or y with square corners (a click
  is lined up with the last corner), on the half-brick grid.
* **Connect last corner to first** (ticked) closes the outline into a
  house: a wall also runs from the last corner back to the first. Untick it
  for an open wall. **Doorway 0 = no door**: a closed house with no door.
* **Doorway (bricks)** and **Doorway in wall no.** (wall 1 = corner 1 to
  corner 2; the numbers are on the map) put a doorway where you want one.
* Drag a purple corner to move it (the walls either side follow, so the
  corners stay square); drag a brick to move the whole building; **Undo
  corner**, **Clear corners**, **Example house**. The line under the buttons
  says how many corners there are and what is still missing.
* The text plan (`custom_plan:=`) still works in the terminal (`wall_input`)
  and the launch file.

### 4. Faster building: Robot speed

92% of a build's time is the arm moving, and the real robot's 1.5 rpm joints
are slow, so 10.3 lets the arm move faster. **Build settings -> Robot speed**:

| Choice | Joints | Straight moves | Base | The 22-piece house (robot time) |
|---|---|---|---|---|
| Real robot | 1.5 rpm | 200 mm/s | 200 mm/s | 826 s (Gazebo) |
| **Fast** (the window starts here) | 4.5 rpm | 500 mm/s | 200 mm/s | about 308 s (estimate) |
| Fastest | 8 rpm | 800 mm/s | 200 mm/s | 205 s (Gazebo) |
| Own speeds | type them | up to 800 | up to 200 | |

* Every move still speeds up and slows down smoothly, and no joint goes
  over 90% of its motor's limit (1.0 rad/s = 9.5 rpm), so 8 rpm is the top.
  Lowering a brick into its slot keeps its careful minimum time.
* The base stays at 200 mm/s at most (its slides and wheels are near their
  limits, and it is only about 1% of the time).
* **Build time** next to **Build in Gazebo** shows how long the plan takes at
  the chosen speed and at the real robot's ("about 20 min of robot time at
  this speed (real robot: 53 min)"). It is worked out in the background
  and changes at once when you pick another speed.
* The launch file and `wall_input` still default to the real robot's
  speeds; give `joint_speed_rpm:=4.5 linear_speed:=500` (Fast) or
  `joint_speed_rpm:=8 linear_speed:=800` (Fastest).

In Gazebo at **Fastest** (fast simulation, `auto_move:=true`):

| Build | Robot time | On the clock | Result |
|---|---|---|---|
| 22-piece house, 1 course, 2 positions | 205 s (real robot: 826 s, so 4.0x faster) | 169 s from launch (was 576 s) | 22/22 in place, worst 0.1 mm, no repairs |
| the default house: 73 pieces, 3 courses, doorway, 3 positions | 816 s (real robot estimate 3188 s, so 3.9x faster) | 1131 s from launch | 73/73 in place, worst 0.4 mm, no repairs |

Bricks in courses 2 and 3 rest tilted 0.1-0.3 deg on the ones below, as in
earlier runs at lower speeds. **Fast** was not run on its own in Gazebo: it is
slower than Fastest, which passed both builds.

![Build settings: Robot speed and the build time next to Build](docs/images/v103_gui_speed.png)

### 5. Upload removed for now

The **Upload drawing...** button, the drawing question in `wall_input`, the
`plan_file:=` / `plan_size:=` launch arguments, `drawing_import.py` and the
sample drawings are taken out of 10.3; they will come back later. Version
10.2 (`bricks_site_v10.2_ws`) still has them.

### Version 10.3 in Gazebo (headless, Gazebo 8.10)

A house drawn by its corners the way the window makes it (4 corners,
**connect last to first**, **doorway 0**, 1 course: 22 pieces, built from 2
robot positions), started with the window's own launch command (fast
simulation) and moved through the same `move_base serve:=true` helper:

| What was sent | When | The robot |
|---|---|---|
| `goal 0 -0.1` (S, back, with a 0.1 m step) | after piece 2, while building | got it **0.01 s** later; with no brick in hand it folded the arm, turned on the spot, drove there, carried on |
| `goal 0.1 -0.1` then `goal 0 0` at once | after piece 4 | drove straight to the newer one, (0, 0), backing up without turning |
| `next` | 0.5 s after "MOVE THE ROBOT" (arm still folding) | got it 0.01 s later, drove to position 2 at (0.25, 0.25), carried on |

**22/22 laid, all in place, worst 0.1 mm**, no repairs; 826 s of
simulated time (estimate 819 s) in 576 s on the clock: about 1.4 x real
time on this test machine (a faster computer gains more).

The first try of this run found a bug, now fixed: a move sent while the arm
was still folding after "MOVE THE ROBOT" was thrown away (the robot cleared
old moves *after* folding), so it kept waiting. Old moves are now cleared
*before* the robot asks, and a test checks that order.

![Full HD: a house with no door drawn by four clicks](docs/images/v103_gui_full_hd.png)

## New in 10.2.0 (version 10.2)

Version 10.2 is the complete version 10: everything from 10.0 and 10.1, plus
three changes. See [REPORT_v10_2.md](REPORT_v10_2.md).

### 1. Upload a drawing of the house (removed in 10.3, comes back later)

> **Not in version 10.3.** This describes version 10.2; the button, the
> `plan_file:=` argument and the sample drawings are not in this folder. Use
> `bricks_site_v10.2_ws` to upload a drawing until it is added back.

Press **Upload drawing...** in the plan box (or give `plan_file:=` to the
launch file, or a file name to `wall_input`). The drawing becomes the text
plan, is drawn on the map and in 3D at once, and **Build in Gazebo** builds it.

| File type | Extensions | How to draw it | Scale |
|---|---|---|---|
| Text plan | `.txt` `.plan` | `#` wall, `D` doorway, space nothing (as typed in the box) | 1 character = 1 brick |
| Spreadsheet grid | `.csv` | one cell per brick: `#`, `W`, `1` or `X` = wall, `D` = doorway, empty = nothing | 1 cell = 1 brick |
| Picture | `.png` `.jpg` `.jpeg` `.bmp` `.gif` | black (dark) lines on white along x and y; a doorway is a **red** line or a **gap** in a wall | you say how many bricks long the longest side is (default 11) |
| CAD drawing | `.dxf` (ASCII) | LINE / LWPOLYLINE / POLYLINE along the wall centre lines; a doorway is a gap, or a line on a layer with DOOR in its name | real size, from `$INSUNITS` (mm if not set) |

A gap counts as a doorway only if it is at most 4 bricks long and lies
between two wall ends, so the open side of a U-shaped house stays open.
Anything the importer can't read is refused with the reason, and the plan
is then checked like a typed one (one outline, walls one brick thick, no
T-junctions, doorways not at corners).

13 sample files to try (all types, and a picture of every example house) are in
`docs/samples/`; its README.md lists them with the picture size each needs:

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=custom plan_file:=$(ros2 pkg prefix brick_arm)/share/brick_arm/docs/samples/house_U_gap_door.png plan_size:=11 wall_rows:=2
```

![A picture uploaded in the window](docs/images/v102_gui_upload_png.png)

![A DXF drawing uploaded](docs/images/v102_gui_upload_dxf.png)

![A JPEG sketch uploaded, on a 1920 x 1080 screen](docs/images/v102_gui_upload_jpg_full_hd.png)

### 2. One standard brick

The brick choice is gone from the window and from `wall_input`: every
structure uses the standard 215 x 102.5 x 65 mm brick with a 10 mm joint.
The window shows it to scale at the top of the Design tab. (`wall_brick:=`
still works in the launch file for old commands; nothing offers it.)

### 3. The wheeled base moves like a real one

In 10.0 the base slid sideways and diagonally while its wheels stood
still. Now the yellow chassis is a skid-steer vehicle:

* it **turns on the spot** to face where it is going (or drives
  **backwards** if that needs less turning; it never turns more than 90 deg),
* then **drives straight along its heading**, never sideways,
* each move starts and stops smoothly, at most 200 mm/s and 0.6 rad/s,
* the **four wheels roll** exactly as far as it drives (distance / 75 mm
  radius); while it turns, the left and right wheels roll opposite ways.

The arm's round pedestal stays put on top while the chassis turns under it,
so the arm keeps its place to the millimetre. The map and the 3D view draw
the chassis turned, with a yellow arrow at its front, and the robot panel
says which way it faces. The time estimate includes the turns.

![Joint record from Gazebo: the base turning on the spot, then driving, wheels rolling](docs/images/v102_gazebo_wheels.png)

**Checked in Gazebo** (headless, Gazebo 8.10): the sample picture
`house_U_gap_door.png` given as `plan_file:=`, 1 course, `auto_move:=true`:
read as an 11 x 5 house with a 2-brick doorway, **30/30 bricks laid, every one
within 0.1 mm of its slot**. The robot drove itself to 2 more positions, each
time turning on the spot and then driving straight (the first time
backwards), with the wheel angles matching the distance driven exactly.
Finished in 1129 s of simulated time (estimate 1283 s).

## New in 10.1.0 (version 10.1)

A plain-language summary is in [REPORT_v10_1.md](REPORT_v10_1.md).

**Draw the house with characters.** Choose the custom shape and type the plan;
it is checked and drawn on the map and in 3D as you type, then *Build in
Gazebo* builds it. One character = one brick length (UK brick: 225 mm).

```
#######        # = wall
#     #        D = doorway (any number, anywhere along a wall)
#     #        space or . = nothing
###DD##        walls one character thick, outside walls only
```

A mistake is marked in red with its line and column (for example "walls meet
in a T here: inside walls are not built yet"). The examples list has a small
house, a house with a side door, L- and U-shaped houses, a house with three
doorways and an open garden wall. Drag the house on the map to move it (its
front wall's middle is at *House front x / y*; default 0, 1 m).

From the command line, rows are joined by `/` and spaces written as `.`:

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=custom "custom_plan:=#######/#.....#/#.....#/###DD##" wall_rows:=2
```

`custom_doors:="wall:bricks[:centre]; ..."` also gives several doorways with
corner points. `ros2 run brick_arm wall_input` asks for the plan line by line.

**A new window that fits the screen.** It opens at a size that fits the screen
(tested 900 × 560 up to 1920 × 1080) and every part resizes:

| | 10.0 | 10.1 |
|---|---|---|
| Size | about 1240 × 1160 px whatever the screen: the bottom was cut off on a laptop | fits the screen; the left panel scrolls on a small one |
| Layout | one long column of fields | tabs: **1. Design**, **2. Build and move**, **Report**; the check and **Build / Stop** always visible at the bottom left |
| Custom shape | type corner coordinates or click corners | **type the house as a text plan**, drawn as you type, mistakes marked in red; drag the house to move it |
| Views | top view + side view | top view (centred on the plan, zoomed to fit) + **3D view** (drag to turn, wheel to zoom) or side views; while building, laid bricks are solid and the rest an outline |
| Clutter | numbers on every supply brick, long pallet labels | numbers only when zoomed in; a one-line legend |
| Smoothness | redrew on every resize event | redraws once resizing stops, at most once a frame while turning the 3D view; checks still run in the background |

![v10 on a 1366 x 768 laptop screen: the window is taller than the screen](docs/images/v101_before_v10_on_laptop.png)

![v10.1 on the same screen: an L-shaped house typed as a text plan, the map and the 3D view](docs/images/v101_gui_plan_L.png)

![A house with three doorways](docs/images/v101_gui_two_doors.png)

![A mistake in the plan: the character is marked in red with its line and column](docs/images/v101_gui_plan_mistake.png)

![While building: laid bricks solid in 3D, the rest an outline; the robot asks to be moved](docs/images/v101_gui_building.png)

![Full HD: the Build and move tab and the side view](docs/images/v101_gui_full_hd_side.png)

![The smallest window, 900 x 560](docs/images/v101_gui_small_window.png)

**Checked in Gazebo** (headless, Gazebo 8.10): the "Two doors" plan, 1 course,
started with `custom_plan:=` and `auto_move:=true`: **24/24 bricks laid, every
one within 0.1 mm of its slot**, the robot drove to its 2nd and 3rd positions
by itself, finished in 1084 s of simulated time (estimate 990 s).

![The text plan built in Gazebo, drawn from the final brick poses](docs/images/v101_gazebo_two_doors.png)

## New in 10.0.0 (version 10)

A plain-language summary for anyone picking this up later is in
[REPORT_v10.md](REPORT_v10.md).

![Version 10 window: a house from 3 robot positions, the side view with the see-through reach dome, the brick in use](docs/images/v10_gui_house.png)

| | 9.0.0 (v9) | 10.0.0 (v10) |
|---|---|---|
| Bricks | one size, 220 × 100 × 65 mm | **real types**: UK/EU 215 × 102.5 × 65, US modular 194 × 92 × 57, India 190 × 90 × 90, German NF 240 × 115 × 71, Australian 230 × 110 × 76, or **your own size** (`custom:LxWxH[:joint]` mm); the old v9 brick stays as `v9` |
| Brick physics | 2.5 kg, friction 0.8 | **mass from the size and clay density** (UK 2.65 kg, India 2.77 kg, NF 3.53 kg), friction 0.65, torsional friction, almost no bounce |
| Shapes | straight, curve, circle, box, rectangle, arch, room | the same, unchanged, **+ custom**: walls through corner points you give (an L, a U, a house) with a doorway |
| Corners | half or cut pieces at the corners | **interlocked**: each course the other wall runs through to the outside face; with a real brick (2 widths + 2 joints = 1 length + 1 joint) the corners need **no cut bricks**; half bricks go only where a wall stops (free ends, door jambs) |
| Work cell | 8 × 8 m slab, barrier at 3.3 m | **10 × 10 m slab, barrier at 4.4 m**; the robot and its pallets stay inside it |
| Where the robot stands | fixed at (0, 0) | **on a wheeled base** that slides in x and y, anywhere inside the safety barrier; a structure bigger than the arm's reach is built from **several positions** |
| When it can reach nothing more | – | **MOVE THE ROBOT alert** (log, `/robot/move_request`, the window turns orange and beeps) with where to move it; you move it (window buttons or `ros2 run brick_arm move_base`), it checks the way is clear, drives there at 200 mm/s and **carries on by itself**; `auto_move:=true` drives on without asking |
| Speeds | a multiplier `speed` 0.1 – 8 | **real units**: every joint **1.5 rpm** (0.157 rad/s), straight moves **200 mm/s**, the base **200 mm/s**; these are the defaults and the maximum (`joint_speed_rpm`, `linear_speed`, `base_speed` set slower) |
| Window | top view | top view **+ side view** in a pane you can resize (drag the bar), looking along +y or −x, zoom, with the robot, its arm, the **see-through reach dome**, the courses and the supply; **brick type picker with a scale drawing**; click on the map to add corners; a **Move the robot** panel |

![The default house in Gazebo before the build: the see-through plan, the orange pads for robot positions II and III with their reach rings, a pallet beside each position](docs/images/v10_site_house_plan.png)

![The 10 x 10 m work cell from above, the safety barrier 4.4 m out](docs/images/v10_site_work_cell_top.png)

![The window while the robot waits to be moved: orange alert, Move to the next position](docs/images/v10_gui_move_alert.png)

![After the move: the robot drawn at position 2, the reach circle round it](docs/images/v10_gui_moved.png)

![The side view turned to look along -x](docs/images/v10_gui_side_view.png)

![India bricks (190 x 90 x 90 mm) in the brick picker, a straight wall](docs/images/v10_gui_india_brick.png)

### Brick types (`wall_brick:=`)

| key | name | length × width × height | joint | mass | corners |
|---|---|---|---|---|---|
| `uk` (default) | UK / EU standard | 215 × 102.5 × 65 mm | 10 mm | 2.65 kg | interlock, no cuts |
| `us` | US modular | 193.7 × 92.1 × 57.2 mm | 9.5 mm | 1.94 kg | interlock, no cuts |
| `india` | India modular (IS 1077) | 190 × 90 × 90 mm | 10 mm | 2.77 kg | interlock, no cuts |
| `de_nf` | German NF | 240 × 115 × 71 mm | 10 mm | 3.53 kg | interlock, no cuts |
| `au` | Australian standard | 230 × 110 × 76 mm | 10 mm | 3.37 kg | interlock, no cuts |
| `v9` | the version 9 brick | 220 × 100 × 65 mm | 5 mm | 2.50 kg | cut pieces |
| `custom:230x110x70` | your own (joint 10 mm unless you add `:J`) | 100 – 300 mm long | | from clay density | depends on the size |

Everything follows the brick: course height, pallet layers, the heap, the
gripper's opening, the reach checks, the Gazebo models (size, mass,
inertia). The joint is the mortar gap; in the simulation the bricks are laid
dry with that gap, and the "mortar" that holds a checked brick still is the
`mortar:=true` hold (below).

### The custom shape: a house

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=custom wall_brick:=uk \
  custom_points:="-1.2,1.0; 1.8,1.0; 1.8,3.0; -1.2,3.0" wall_rows:=3 wall_door:=2 door_wall:=1
```

- `custom_points` are the wall centre-line corners in metres, in order.
  Every wall runs along x or y (right-angled corners); the points are moved
  onto the brick grid (half a brick + joint) so every wall is a whole number
  of half bricks. In the window, click on the map to add a corner.
- `custom_closed:=true` (default) joins the last corner to the first: a
  house. `false` leaves an open run: an L or a U.
- `wall_door:=2` makes a doorway 2 bricks wide in wall `door_wall` (1 = the
  wall from the first corner to the second); `0` = no door.
- Leave `custom_points` empty for a small house (about 1.7 × 1.2 m).

How the bricks are set out (the bond):

1. **Corners interlock.** At every corner one wall runs through to the
   outside face and the other butts against it; the next course swaps them.
   The planner picks which wall runs through at which corner so that every
   wall, from one end to the other, comes out in whole and half bricks
   with its joints half a brick from the joints below (it checks every
   joint).
2. **Half bricks only where a wall stops**: a free end of an open run,
   either side of a doorway (the jambs), or in the middle of a wall whose
   length is an odd number of half bricks. With a real brick type the
   corners never need one.
3. **The corner bricks are laid first** in every course, then each wall, so
   the gripper fingers never have to go down beside a brick already laid.
4. Every piece is checked to rest on the course below (no overhang that
   could tip) and not to overlap another.

![The small house built in Gazebo, drawn from its final brick poses: course 1 runs the long walls through the corners, course 2 the short walls; every joint half a brick from the one below, no cut bricks](docs/images/v10_house_courses.png)

### Building from several positions: the wheeled base

The arm stands on a yellow chassis with four wheels. In Gazebo the base
moves on two slides, x and y (like a base with omni wheels; the wheels are
for show), at up to 200 mm/s.

**The work cell.** The concrete slab is now 10 × 10 m and the yellow and
black safety barrier stands 4.4 m out (it was 3.3 m). The robot and its
pallets stay inside it: the base within ±3.9 m of the start, every pallet or
heap within ±4.3 m. The scenery that stood close by (the wheelbarrow, the
mixer and mortar tub, the sand pile, the cones and the scenery pallets) moved
out beyond the barrier, so the arm can never meet it. A structure the robot
cannot build from inside the barrier is refused with the reason.

Before the build the planner chooses where the robot must stand
(`stations.py`): it starts where it is, lays everything it can reach from
there whose supporting bricks are already laid, then picks the next
position that lays the most bricks (then the nearest), until everything is
covered. The positions are on a 0.25 m grid, clear of the structure, never
inside a house, and the way there (straight, or an L) keeps clear of the
walls. Each position gets its own pallet or heap, within its reach, outside
the house and clear of the other supplies and of the base's path. In
Gazebo, each later position is marked with an orange pad, its number, a
dashed path and a ring showing what it reaches.

During the build:

1. The robot lays every brick it can reach from where it stands.
2. Then it stops, puts the arm in its home pose and asks to be moved:

   ```
   MOVE THE ROBOT: everything it can reach from (0.00, 0.00) is built; 47 piece(s) left.
   Move it to the left (-x) and forward (+y) to position 2 of 3 at (-1.50, 2.00); it carries on by itself.
   ```

   The same request is published (latched) on `/robot/move_request` as
   JSON, and repeated every minute. The window turns orange, beeps and shows
   the request in its **4. Move the robot** panel.
3. Move it: press **Move to the next position** in the window, or nudge it
   with the arrow buttons, or from a terminal:

   ```bash
   ros2 run brick_arm move_base --ros-args -p next:=true
   ros2 run brick_arm move_base --ros-args -p dx:=0.25
   ros2 run brick_arm move_base --ros-args -p x:=-1.5 -p y:=2.0
   ```

4. The robot checks the move: inside the slide range, the base clear of the
   walls, the pallets and every brick, and a clear way there. A move it
   cannot make safely is refused with the reason and it keeps waiting.
5. It drives there (`/robot/base_position` reports where it is), waits 3 s
   to settle and carries on with whatever it can now reach, with every brick
   position seen from its new place. If you moved it somewhere else that
   still reaches bricks, it works from there and asks again when it is done.

`auto_move:=true` skips the asking and drives to each position by itself.

### Real speeds

| | v9 | v10 |
|---|---|---|
| arm joints | speed 8 ≈ 4 rad/s | **1.5 rpm = 0.157 rad/s** each (`joint_speed_rpm`, at most 1.5) |
| straight moves (pick, lay) | up to 0.6 m/s | **200 mm/s** (`linear_speed`, at most 200) |
| wheeled base | – | **200 mm/s** (`base_speed`, at most 200) |
| default wall | about 6 s a brick | about **32 s a brick** (11 pieces ≈ 351 s, by the estimate) |
| the default house (73 pieces, 3 positions) | – | about **44 s a brick**, 53 minutes of simulated time, moves included |

1.5 rpm is slow: a 90° swing of the base joint takes 10 s. The motors
themselves (the URDF limits, 1.0 rad/s) are faster than 1.5 rpm; the planner
keeps every joint at 1.5 rpm, and the margin lets a joint that sags under a
heavy brick catch up. The time estimate in the window and in `wall_input`
uses these speeds and includes the base moves and the settling pauses.

### Physics

- Every brick has its real mass (from its size and the clay's density,
  1750 – 1900 kg/m³), the inertia of a solid block, clay-on-clay friction
  0.65, torsional friction (a brick resting on another does not spin
  freely) and a restitution of 0.02 (it does not bounce).
- Half and cut pieces weigh their share.
- **Mortar hold**: once the inspector has checked a laid brick it is held
  still, like mortar setting (`mortar:=true`, the default). Without it
  (`mortar:=false`) the bricks are fully loose; that works, but a finished
  8 × 6 wall of 51 loose bricks ran **67 times slower** in Gazebo than held
  (176 s against 2.6 s for 1000 physics steps, measured for version 9: every
  touching pair is solved together), so the hold stays on by default. This is an honest
  simplification: Gazebo does not model wet mortar curing.

### Version 10 in Gazebo (headless, Gazebo 8.10)

| Build | Result |
|---|---|
| Default wall, UK brick, 11 pieces | 11/11, every brick within 0.2 mm, 379 s simulated (estimate 351 s) |
| Small house, 2 courses, interlocked corners, 36 pieces | 36/36, within 0.2 mm, 1350 s (estimate 1268 s) |
| Default house, 1 course, 3 robot positions, `auto_move:=true`, 24 pieces | 24/24, within 0.1 mm; two base moves round the walls; 1172 s (estimate 1126 s) |
| Open wall from 2 positions, moved with `ros2 run brick_arm move_base -p next:=true` | 10/10, within 0.1 mm, 377 s |
| Open wall from 2 positions, `auto_move:=true` | 12/12, within 0.1 mm, 421 s |

## New in 9.0.0 (version 9)

![Version 9: the criss-cross heap, the cut pieces beside it and the see-through room plan with its doorway](docs/images/v9_site_heap_room.png)

![The new site: a brick house going up behind a scaffold, the site road with a van](docs/images/v9_site_overview.png)

![wall_gui with a room from the heap: 78 in use + 14 stock, 7 layers](docs/images/v9_gui_room_heap.png)

| | 0.9.1 (v8) | 9.0.0 (v9) |
|---|---|---|
| What you can build | straight, curve, circle, box, rectangle, arch | the same **+ room** (four walls, bonded corners, a doorway) |
| Pallets | as many layers as the build needs, up to 5 | **delivered full: 8 layers, 96 bricks**; the build uses the top, the rest is stock |
| Pile | loose bricks spread flat on the ground | **a compact criss-cross heap** up to 7 layers high, each layer turned 90° to the one below, every brick a little off line |
| Spare bricks | 0 by default, up to 10 | **2 by default, up to 30**, plus the stock on the pallets and in the heap |
| Speed | default 6, up to 10 | **default 8, and 8 is the maximum** |
| Motor limits (base, shoulder, elbow, wrist pitch, wrist roll) | 3.3, 2.7, 3.3, 4.5, 5.0 rad/s | **4.5, 4.5, 4.5, 6.0, 6.0 rad/s**, so speed 8 (4 rad/s) is really reached |
| Waiting bricks in Gazebo | every brick loose, in the physics | **held still** by an anchor until the arm takes one; stock bricks are one fixed model |
| Laid bricks | loose | **held** once the inspector has passed them, like mortar setting (`mortar:=false` for the old way) |
| Gazebo speed | real time (`real_time_factor:=1`) | **as fast as the computer can** (`real_time_factor:=0`) |
| Site | slab, barrier, pallets, mixer, cabin, fence, trees | the same **+ a brick house going up with a scaffold, road, van, skip, timber, cement bags, water tank, wheelbarrow, toilet, site board** |

### Choose what to build: the room

`wall_shape:=room` builds a small room: four walls in the running bond,
corners tied course by course, and a doorway in the middle of the wall that
faces the robot, open to the top. Beside the doorway the courses step half a
brick (whole brick, half brick, whole brick ...), as a bricklayer builds a
door jamb.

| Setting | Launch argument | Default |
|---|---|---|
| Bricks along the front and back walls | `wall_columns` | 6 |
| Bricks along the side walls | `wall_depth` | 4 |
| Courses high | `wall_rows` | 4 |
| Doorway width, in bricks | `wall_door` | 2 (0.46 m); at most `wall_columns` − 3 |

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=room
```

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=room wall_columns:=7 wall_depth:=4 wall_rows:=3 wall_door:=3 supply_style:=pile
```

A room is always built in the running bond (`wall_bond:=stack` is refused:
stacked corners and jambs don't hold together). In the window and in
`wall_input`, choose *room*; the window shows the doorway field only for a
room. Every other shape works as before: pick it in the window, in
`wall_input`, or with `wall_shape:=`.

### The heap (`supply_style:=pile`)

The bricks lie in one compact, hill-shaped heap, as bricks are stacked by
hand on a site. The bottom layer is rows of bricks end to end, the next layer
is turned 90° across it, and so on up, each layer a little smaller than the
one below. No brick is exactly in line: each lies up to 1.2 cm off its neat
spot and turned up to 6°, and a whole layer may sit 1.5 cm off centre. The
heap is planned brick by brick, bottom first, and a brick is only put where:

* it lies flat on **two or more** bricks below it, with its centre at least
  3 cm inside what holds it up (it can't tip or rock);
* it doesn't touch the bricks beside it, and the open fingers have room on
  both sides of it (and it leaves room for theirs).

The bricks this build uses are the top of the heap, numbered from the top
down. The ones under them are stock: at least 25% more than the build needs,
and at least 4. Half bricks and cut pieces lie flat in a small group beside
the heap. The same structure always gets the same heap.

**How the robot picks from the heap.** Before every pick it reads the brick's
real position and heading from Gazebo, checks that nothing lies on it and that
the fingers fit beside it, turns the gripper to the brick's angle (the nearer
way round), comes over it, looks again, goes straight down and grips. After
the lift it measures how the brick sits in the fingers and takes that out
when it lays it. In the test runs every heap brick was gripped first time and
laid within 0.4 mm of its slot.

*About "turned 90° around the Y axis":* the bricks on top of each layer are
turned 90° **in plan** (around the vertical axis: Y in Unity and Blender,
Z in Gazebo), which is how a criss-cross heap is stacked. Turning a brick
90° around Gazebo's Y axis would stand it on its end; the robot's
two-finger gripper, which points straight down, can't take a standing brick
and lay it flat, so the heap has none.

### More bricks

* Pallets arrive **full**: 8 layers of 12 = 96 whole bricks, the top 0.62 m
  up. The bricks the build uses are the top layers; the rest are stock.
* The heap holds the build's bricks plus at least 25% stock.
* `spare_bricks:=` (default 2, up to 30): whole bricks ready for repairs.
* The home pose is higher (0.95 m) so the arm waits well above a full pallet.

### Faster, and lighter on the computer

Measured in this project's test container (4 CPU cores):

| Run | Result |
|---|---|
| Default wall (11 pieces), full pallets | 11/11 laid, all within 0.2 mm, **57–59 s** of simulation time |
| Default wall, heap | 11/11 laid, within 0.2 mm, **46 s** |
| Arch 6 × 5 (30 pieces), heap | 30/30 laid, within 0.4 mm, **133 s** (138 s of real time, start-up included) |
| Room 6 × 4 × 4 (76 pieces), full pallets | 76/76 laid, within 0.3 mm, **369 s** |
| Room 6 × 4 × 4 (76 pieces), 7-layer heap | 76/76 laid, within 0.5 mm, no retries, **368 s** (594 s of real time on the busy 4-core container) |
| Repair tests: `fault_test:=shift`, and `fault_test:=drop` with the heap | the faulty brick was found and re-laid; 11/11 in place (62 s, 52 s) |

What makes it faster:

* **The arm.** Speed 8 is now real (the motor limits were raised so 0.5 rad/s
  × 8 isn't capped), the arm goes straight down onto a brick in one move
  after a last look from above it, and the shortest straight move is 0.25 s
  (lowering a brick into its slot stays at 0.35 s, so it is never slammed).
* **The physics.** A brick that waits, or that is laid and checked, is held
  still by a fixed joint, so Gazebo has almost nothing to work out for it:
  a finished 8 × 6 wall (51 bricks) ran **67 times faster** held than loose
  (2.6 s against 176 s for 1000 steps), and a full pallet of 96 bricks 2 to
  3.5 times faster (3.5 while a loose stack settles at the start, 2.2 once it
  has settled). Stock bricks are a single fixed model with no physics of their own.
  The arm frees a brick just before it picks it.
* **Less message traffic.** Each brick's pose reaches the two nodes 10 times
  a second instead of 20 (half the work for 80 bricks); `brick_place` waits
  for a pose newer than its last move wherever it measures a brick, so it
  never uses an old one.
* `real_time_factor:=0` by default: Gazebo runs as fast as the computer can.
  Use `real_time_factor:=1` to watch in real time.

## New in 0.9.1: smooth input window, faster pile planning

* **No more lag when dragging.** While you drag, the structure follows the
  mouse at once (an outline, red where a piece is out of reach). The full check
  (every brick, the supply or pile, the reach) runs when you let go, in the
  background; the status shows CHECKING... meanwhile and the window keeps
  answering. Before, the window froze for 0.1-0.8 s each time the mouse paused
  (much longer for big piles: up to 100 s for a pile that can't fit).
* Answers for inputs you've already had are remembered (the last 64), so going
  back is instant.
* **Build always builds what the form shows now.** Pressed while a check is
  still running, it waits for the check and starts if it passes.
* **Easier window:** only the fields the chosen shape and supply use are shown
  (the grid spacing only for a grid supply), hold the mouse over a field to see
  what it does, a colour key under the map, zoom buttons (- / + / Fit), a larger
  status bar, and the pile label sits clear of the structure.
* **Pile planning is about twice as fast** and gives exactly the same piles
  (cheap distance checks before the exact overlap tests). When there is no room
  for the pile anywhere, it says so in about 10 s instead of 100 s.

## New in 0.9.0

- **A taller arm with more reach.** Pedestal 46 cm (was 16 cm), shoulder
  70 cm above the ground (was 40 cm), upper arm and forearm 1.00 m each (were
  0.80 m), elbow folding 160 deg each way. On the ground it reaches from
  **0.08 m to 1.92 m** (was 0.42-1.59 m) and still 1.92 m at 1 m up (was
  1.39 m at 0.95 m), so taller and wider structures fit: an 8 x 6 or a 12 x 6
  wall, a 20-brick ring round the robot, a box 7 bricks wide (moved into reach). Motor efforts were
  raised for the longer links, and `layout.fit` searches as far as the arm
  reaches instead of a fixed 1.6 m. The safety barrier moved out to 3.3 m.
- **A reliable loose pile** (`supply_style:=pile`):
  - wider gaps between bricks (3 cm, was 1.2 cm) and more room round the
    open fingers (1.5 cm, was 0.8 cm), so a small aiming error or a
    brick that settles can't block a pick;
  - every pile brick stays 10 cm inside the reach (it used to be allowed
    right at the edge);
  - a big pile is split into up to 6 separate heaps, 0.55 m apart,
    instead of one heap that got too crowded (`LOOSE PILE: 60 bricks in 3
    heaps` on the map, `3 loose heaps round …` in the brick report);
  - planning is bounded and quick: in a survey of 126 structures every pile
    was planned in at most 31 s (most well under 1 s; a 5 x 4 box used to
    run for more than 5 minutes). The 110 that fit the reach all got a pile,
    except an 80-brick ring, which is refused with a clear message. 4023
    pile bricks were checked, and every one could be picked with nothing
    blocking it.
- **A faster arm**: motor limits 1.5 times higher (3.3, 2.7, 3.3, 4.5,
  5.0 rad/s), default `speed:=6.0` (was 4.0, up to 10), and straight moves
  into and out of a stack capped at 0.6 m/s so they stay gentle.
- **No more tipped pallet stacks at start-up.** Gazebo locks every brick to
  the gripper the moment the robot appears. Gazebo now starts paused, the
  new `start_physics` node releases all the locks, and only then does the
  physics run.
- **A choice of contact solver** (`physics_solver:=dantzig|pgs`). The exact
  default slows down sharply once dozens of bricks rest on each other; `pgs`
  (with `physics_step:=0.001`) is much faster for a big plain wall. The launch
  suggests it when a structure has more than 40 pieces.

Gazebo runs (simulation seconds, `real_time_factor:=0`; real seconds on the
test PC including the ~15 s start-up). Every brick was laid in its slot in
these runs, and no pick needed a second try:

| Build | 0.8.0 | 0.9.0 | Real time (0.9.0) |
|---|---|---|---|
| Default 10-brick wall, from pallets | 74 s | **60 s**, worst 0.2 mm | 74 s |
| Default wall, from a loose pile | 72 s | **59 s**, worst 0.1 mm | - |
| Default arch (30 pieces), from a pile | 207 s | **164 s**, worst 0.3 mm | 193 s |
| Circle round the robot (24 pieces), pile, `fault_test:=drop` (repaired) | 196 s | **152 s**, worst 0.3 mm | 211 s |
| Circle beside the robot (`circle_robot:=outside`, 20 pieces), pile | 133 s | **110 s**, worst 0.2 mm | 131 s |
| Straight 10 x 4 (42 pieces), pile split into 2 heaps | out of reach | **217 s**, worst 0.2 mm | - |
| Straight 8 x 6 (51 pieces), pallets, `physics_solver:=pgs physics_step:=0.001` | out of reach | **271 s**, worst 0.5 mm | 1228 s |

The same 8 x 6 wall with the default solver (dantzig) slowed down until a
simulated second took about 3 real minutes at the 45th brick; that run was
stopped. With `pgs` and the 2 ms step its lower bricks crept 8-12 mm and
the arm stopped safely. With `pgs` the arch's overhangs sagged 10-20 mm, so
`pgs` is for big plain walls only.

### How long a build takes

`brick_arm/route.py` works out the arm's motion for the whole build before it
starts, and `brick_place` logs it (`route plan: about 51 s of arm motion …`).
The measured simulation time was **1.07-1.21 times** that plan. The extra is
the checks after each brick, the settle pauses and the gripper. A good rule:

> **simulation time ≈ 1.15 × the route plan ≈ 5.5 s per piece at
> `speed:=6`** (about 7 s per piece at `speed:=4`)

| Structure | Pieces | Route plan | Expected simulation time |
|---|---|---|---|
| Default wall (5 x 2) | 11 | 51 s | about 1 minute |
| Circle round the robot (12 x 2) | 24 | 126 s | about 2.5 minutes |
| Default arch | 30 | 146 s | about 3 minutes |
| Straight 10 x 4 | 42 | 196 s | about 4 minutes |
| Straight 8 x 6 | 51 | 253 s | about 5 minutes |
| Box 4 x 4 | 64 | 312 s | about 6 minutes |
| Circle 16 round x 4 | 64 | 347 s | about 6.5 minutes |

The estimate assumes:

- it counts **simulation seconds**. How many real seconds that takes
  depends on your PC and on `real_time_factor`. At the default `1.0`, Gazebo
  never runs faster than real time, so a build takes at least this long, plus
  about 15-20 s to start;
- Gazebo keeps up with the physics. Up to about 40 pieces the test PC ran
  close to real time. For more bricks, the exact solver slows down as they
  pile up (see `physics_solver`). On a slower PC the real time grows, but the
  simulation time doesn't;
- **no repairs**: each repaired brick adds roughly one more pick and lay
  (about 10 s), and a stop for help ends the build early;
- the default `speed:=6`. Above about 6 the motor limits set the pace, so a
  higher `speed` gains little; `speed:=4` takes about 25% longer;
- bricks start where the plan puts them. `supply_test:=rotated` or a
  disturbed pile adds a little turning.

## New in 0.8.0

- **No crane or mast on the site.** The tall light tower (the only crane-like
  thing in the scene) is gone. The bricks are simply there: stacked on
  pallets or dropped in a loose pile beside the work area.
- **A loose pile of bricks** (`supply_style:=pile`, or Supply = pile in the
  window app): the bricks lie flat on the ground at random angles, close
  together, the way a load looks after it is tipped off a truck. The same
  launch values always give the same pile, so a run can be repeated.
- **A circle is now a work area round the robot.** `wall_shape:=circle` builds
  the ring centred on the robot (12 bricks round, radius 0.44 m), so the arm
  stands inside it and reaches every brick without moving. The smallest ring
  is 11 bricks; a circle whose centre would leave the robot outside the ring
  is refused (or moved back round the robot by the window app).
- **Drag the plan before building.** In `wall_gui` you drag the structure on
  the map: the red dot or any piece moves it, the blue dot turns it, the
  orange square makes it longer or shorter (for a circle: a bigger or smaller
  ring). The check (READY / CAN'T BUILD HERE) updates while you drag.
- **The arm measures and corrects each brick's angle.** Before every pick it
  reads where the brick really lies and how far it is turned, turns the
  gripper to match, and picks the nearer of the two wrist turns that fit
  (a brick looks the same turned 180 deg). After the lift it measures how
  the brick sits in the fingers and corrects for that when it lays it.
- **A quicker, collision-checked route** (`brick_arm/route.py`):
  - the arm takes whichever ready brick is quickest to reach next, not
    the next number;
  - between pick and place it swings at the lowest height whose whole path
    clears every brick, the pallets and the pile, checked along the swing
    (it rises only where something is in the way);
  - it lays each brick from whichever of its two equivalent ends gives the
    shorter wrist turn;
  - pallets and the pile go beside the structure rather than behind the robot.
- **Lock and release (attach/detach) kept.** A brick is still locked to the
  gripper while carried and released when laid, and a brick that was put
  down on purpose (`fault_test:=drop`) was found, picked again and re-laid.

Times measured in Gazebo (simulation seconds, default `speed:=4.0`,
`real_time_factor:=0`), every brick in its slot in every run:

| Build | 0.7.0 | 0.8.0 |
|---|---|---|
| Default 10-brick wall, from pallets | 109 s | **74 s** |
| Default wall, from a loose pile | - | **72 s** |
| Default arch (30 pieces), from pallets / pile | 331 s | **205 s / 207 s** |
| Straight 6 × 6 wall with 4 spares (39 pieces) | 415 s | **265 s** |
| Circle round the robot (12 round, 24 pieces) | - | **184 s** |
| Circle round the robot from a pile, with `fault_test:=drop` (repaired) | - | **196 s** |

![A loose pile of 11 bricks beside the default wall (see-through plan) in Gazebo](docs/images/pile_supply.png)

![The same pile from above: every brick lies flat, at its own angle, with room for the fingers](docs/images/pile_supply_top.png)

![A circle is built round the robot: the arm stands inside the planned ring, the pallet beside it](docs/images/circle_round_robot.png)

![The ring from above](docs/images/circle_round_robot_top.png)

![wall_gui: the wall dragged to a new spot and turned 30 deg with the blue dot; the loose pile is drawn where it will be](docs/images/wall_gui_drag.png)

![wall_gui: the circle ring made bigger with the orange square (19 bricks round), still READY](docs/images/wall_gui_drag_circle.png)

## Bricks delivered on pallets (new in 0.7.0)

The supply bricks now arrive the way they do on a real site: **stacked in
layers on wooden pallets** next to the robot. Whole bricks go on one pallet;
half bricks and cut pieces get their own. The arm only takes a brick
from the **top** of a stack (nothing resting on it, room for the fingers and
the hand), so the stack goes down layer by layer as the wall goes up.

![Two pallets ready beside the robot: whole bricks in two layers (front), half bricks and cut pieces (back), with the see-through arch plan on the right](docs/images/pallet_supply.png)

![The arch being built from the pallets: the top layer goes first, then the layer under it](docs/images/pallet_build_sequence.png)

How a pallet is loaded (`brick_arm/layout.py`):

- each layer has 4 lines of 3 whole bricks, lying end to end (1 cm apart);
- the lines are 15 cm apart, centre to centre. That leaves a 5 cm gap, which
  the two-finger gripper needs: the open fingers come down into the gaps on
  both sides of a brick. A gripper this simple can't pick a brick from a
  tightly packed layer, so the pallet keeps these gaps;
- up to 5 layers (12 bricks a layer, 60 a pallet), stacked straight on top
  of each other, so the gaps run all the way down. The stack is at most
  0.43 m high, low enough for the arm to reach over. More than 60 whole
  bricks get a second pallet;
- the pallet boards are 10 cm high, and the stack top sets the travel height;
- brick numbers count from the top: brick 1 lies on the top layer, the
  spares at the bottom. Before every pick the arm checks that nothing rests
  on the brick and that the fingers have room;
- the pallets go beside the structure (since 0.8.0; before, on the far
  side of the robot), so the arm's swings are short, at least 15 cm clear
  of the structure and of each other. Every brick on them is checked with
  the inverse kinematics before Gazebo starts.

The old layout, one brick per spot on the ground, is still there:
`supply_style:=grid` (in `wall_gui`: Supply = grid). It is needed for
`supply_test:=rotated`, because packed pallet bricks have no room to lie
turned.

The window app draws the pallets too: each spot shows the top brick's number
and how many bricks are stacked there.

![wall_gui with pallet supply: the whole-brick pallet (right) and the half-brick pallet (left) beside the robot](docs/images/wall_gui_pallets.png)

## What the site shows before the build

On the slab, the site also shows the plan before anything moves:
- the structure as see-through light-blue "ghost" bricks where every piece
  will go;
- a yellow footprint on the ground;
- the supply (pallets, or with `supply_style:=grid` a **blue area for full
  bricks** and an **orange area for half bricks and cut pieces**);
- a green dashed ring showing how far the arm can reach.

The two pictures below show the grid supply.

![The site in Gazebo at the start: see-through planned arch, blue full-brick grid, orange half/cut grid, reach ring](docs/images/environment_arch.png)

![The same site after the build: all 30 pieces laid, both supply grids empty](docs/images/environment_arch_built.png)

Both pictures are frames from a camera in a real Gazebo run (default arch,
default speed).

By default it builds a real-looking **10-brick wall**: 5 whole bricks on the
bottom course, then a second course shifted by half a brick (running bond),
with a half brick at each end so the ends stay flush. Positions are worked
out ahead of time, so it doesn't use a camera or AI.

## Result

The final brick positions were read from Gazebo after full runs and drawn
here. Every piece ended within 0.3 mm of its slot.

![Arch 6 wide x 5 high with a stepped opening, front view](docs/images/arch_6x5.png)

![Default 10-brick running-bond wall](docs/images/default_10_brick_wall.png)

![Straight wall 10 x 2, stack bond: 10 bricks directly above 10, moved into reach automatically, picked from turned supply bricks](docs/images/wall_10x2_stack.png)

![Circle of 10 bricks, 2 high, with one brick dropped on purpose and repaired](docs/images/circle_10x2.png)

![Box of 3 x 3 bricks, 2 high](docs/images/box_3x3x2.png)

![Rectangle of 4 x 3 bricks, 2 high](docs/images/rectangle_4x3x2.png)

![Rectangle of 4 x 3, stack bond: every piece a whole brick](docs/images/rectangle_stack_4x3x2.png)

![Curved wall, 5 bricks long, 3 high](docs/images/curve_5x3.png)

## Build and run

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-robot-state-publisher
```

```bash
cd ~/bricks_site_v10.2_ws && source /opt/ros/jazzy/setup.bash && rm -rf build install log && colcon build --symlink-install
```

Check that ROS uses this copy (it must print `API 7` and a path inside
`~/bricks_site_v10.2_ws`):

```bash
source ~/bricks_site_v10.2_ws/install/setup.bash && python3 -c "import brick_arm.layout as L; print(L.__file__, 'API', L.API_VERSION, L.SHAPES)"
```

An older `layout.py` (no `API_VERSION`, no `SHAPES`) makes `wall_input` and
the launch file stop with a message saying to rebuild, instead of an
`AttributeError`.

Then set up the build in a window, on a map of the site (needs
`sudo apt install python3-tk`; on WSL it opens through WSLg):

```bash
source ~/bricks_site_v10.2_ws/install/setup.bash && ros2 run brick_arm wall_gui
```

or answer questions in the terminal:

```bash
source ~/bricks_site_v10.2_ws/install/setup.bash && ros2 run brick_arm wall_input
```

Or launch straight away with the defaults (or your own inputs, below):

```bash
source ~/bricks_site_v10.2_ws/install/setup.bash && ros2 launch brick_arm sim.launch.py
```

## Input window: set up the build on a map

![wall_gui: the circle the user asked for is out of reach, so the window shows the nearest place it fits](docs/images/wall_gui_out_of_reach.png)

![wall_gui showing one course: build order numbers, the heading of every brick, and where each supply brick comes from](docs/images/wall_gui_course.png)

![wall_gui while building in Gazebo: progress bar, laid pieces outlined green, used supply bricks dashed](docs/images/wall_gui_running.png)

`ros2 run brick_arm wall_gui` opens a window in three steps, with the site
seen from above on the right, redrawn after every change:

1. **What to build**: shape (`square` = box, `ring` = circle), bricks per
   course, courses high, centre, heading, bond, supply (pallet, pile or
   grid), grid spacing, spares. Only the inputs the shape (and supply) use
   are shown; hold the mouse over one to see what it does.
   **Adjust it on the map** before building:
   - **drag the structure** (any piece, or the red centre dot) to move it;
     click on empty ground to put the centre there;
   - **drag the blue dot** to turn it (or the mouse wheel, `[` and `]`);
   - **drag the orange square** to make it longer or shorter: it sets the
     bricks per course (for a circle: a bigger or smaller ring round the
     robot).

   While you drag, an outline follows the mouse at once (red where a piece
   is out of reach); when you let go, the full plan, the supply and the
   checks are worked out in the background (status **CHECKING...**), so the
   window never freezes. Changing
   the shape starts it at that shape's own size and place (a circle round
   the robot).
2. **Check**: a coloured status line says what will happen:
   - **READY** (green): every piece is within reach;
   - **CAN'T BUILD HERE** (orange): a piece is out of reach or too close to
     the base, or there's no room for the supply. The text says which piece
     and by how much, the map shows **the nearest place where it fits**, and
     **Move into reach** puts it there;
   - **CAN'T BUILD** (red): no position works. It says why and the most
     bricks per course that would fit, e.g. `the most that fits is 16`.
3. **Build**: arm speed (default x6), Gazebo window on/off, **Test: supply
   bricks turned** (brick 1 turned 75 deg, the others turned and nudged), a
   repair demo, then **Build in Gazebo** / **Stop**. While it runs, a
   progress bar and the status show each piece as it is laid and when the
   gripper lines up with a turned brick, laid pieces get a green outline on
   the map, and the window says when it **FINISHED** or **STOPPED** (and why).

On the map (zoom with **-**, **+** and **Fit**; a colour key is under it):

- the green area is where the gripper reaches on the ground (labelled, e.g.
  `gripper reaches 0.08-1.92 m on the ground`); the red dashed circle is the base, which
  nothing may come closer to than 0.35 m;
- **Show:** picks one course. That course is drawn solid with each piece's
  **build-order number** and a **line along its heading**; the others are faint;
- red = full brick, orange = half brick, yellow = cut piece; supply bricks
  sit in the blue FULL and orange HALF grids, numbered in the order they are
  used, and are drawn dashed once taken;
- hold the mouse over a piece to see its course, kind, length, centre,
  heading, distance from the robot and which supply spot it comes from;
- below the map: the plan, the full/half brick count and one line per
  course (`course 1: 10 pieces (10 full, 0 half), top at 0.065 m, laid 1-10`).

The same report is printed by `wall_input`, by the launch file and by
`python3 -m brick_arm.layout`:

```
Bricks for this structure:
  full bricks :   9   (pallet at (0.75, 0.00), 9 in 1 layer)
  half bricks :   2   (pallet at (-0.75, 0.00), 2 in 1 layer)
  supply total:  11 pieces, stacked on pallets; the arm takes the top brick first
```

## Input in the terminal: the robot asks what to build

`ros2 run brick_arm wall_input` asks one question at a time. Press Enter to
keep the value in brackets:

```
What should I build?
  straight  a straight wall
  curve     a curved wall (an arc)
  circle    a closed ring
  box       a square enclosure
  rectangle a rectangular enclosure
  arch      a wall with a stepped (corbelled) arch opening, seen from the front
Shape (straight/curve/circle/box/rectangle/arch) [straight]: circle
Robot: "inside" = the ring is a work area built round the robot;
"outside" = the ring is built beside the robot, which stands outside it.
Robot inside or outside the circle (inside/outside) [inside]:
How many bricks round the circle [12]:
How many courses high [2]:
Where? The robot base is at (0, 0); x points forward, y to the left.
A circle is a work area built round the robot: keep the robot inside it.
Centre x in m [0.0]:
Centre y in m [0.0]:
Bond: running = every 2nd course shifted half a brick, like a real wall; ...
      stack = every brick straight above the one below; every piece is a whole brick ...
Bond (running/stack) [running]:
Supply: "pallet" = the bricks come stacked in layers on pallets and the arm
takes the top brick first; "pile" = a loose pile on the ground, every brick at
its own angle (the arm measures it and turns to match); "grid" = one brick
per spot on the ground.
Supply (pallet/pile/grid) [pallet]: pile
Spare bricks for replacements [0]: 1

Plan: circle (running bond) 12 bricks round, radius 0.480 m, robot inside the ring x 2 high: 24 bricks ...
Bricks for this structure:
  full bricks :  24
  half bricks :   0
  spare bricks:   1   (whole)
  supply total:  25 pieces in a loose pile round (0.99, -0.13), lying at random
  angles; the arm measures each brick's angle and turns the gripper to match
I need 25 bricks in the supply (24 pieces to lay + 1 spare).
Build this? (y/n) [y]:
Arm speed (1 = slow base speed, 6 = normal, up to 10) [6.0]:
Show the Gazebo window? (y/n) [y]:
Show a brick repair (lay one brick wrong on purpose)? (y/n) [n]:

Command (you can run it again later):
  ros2 launch brick_arm sim.launch.py wall_shape:=circle wall_columns:=12 ...
Starting the simulation ...
```

If the arm can't build what you asked for, it says why (for example "slot
course 1, piece 6 … is out of reach; move the structure closer or make it
smaller") and asks again. `ros2 run brick_arm wall_input --no-launch` only
asks and prints the command.

The same inputs are launch arguments:

| Launch argument | Meaning | Default |
|---|---|---|
| `wall_shape` | `straight`, `curve`, `circle`, `box`, `rectangle` or `arch` | `straight` |
| `wall_columns` | bricks per course along the main run; `0` = shape default (straight 5, curve 5, circle 12, box 3, rectangle 4, arch 6); a circle needs at least 11 | `0` |
| `wall_rows` | courses high (1–10); `0` = shape default (2, arch 5) | `0` |
| `wall_depth` | rectangle only: bricks along the short sides | `3` |
| `wall_radius` | curve only: bend radius in m; `+` bends round the robot, `-` bends away | `1.0` |
| `wall_x`, `wall_y` | centre of the structure on the ground (m); `auto` = the shape's default: (0.30, 1.00), or (0, 0) for a circle, which is built round the robot (with `circle_robot:=outside`: (0.30, 1.00)) | `auto` |
| `circle_robot` | circle only: `inside` = the robot stands inside the ring, a work area round it; `outside` = the ring is built beside the robot (10 bricks round by default, 6 or more) | `inside` |
| `wall_yaw` | direction (degrees, 0 = along world x); a circle ignores it | `0.0` |
| `wall_bond` | `running` (every second course shifted half a brick) or `stack` | `running` |
| `spare_bricks` | extra whole bricks, used to replace a brick that tipped over | `0` |
| `supply_style` | `pallet` = bricks stacked in layers on pallets, top brick first; `pile` = a loose pile on the ground, every brick at its own angle; `grid` = one brick per spot on the ground | `pallet` |
| `supply_spacing` | grid style only: supply bricks centre to centre (m, 0.24–0.40); separate from the 5 mm wall joint | `0.25` |
| `wall_opening` | arch only: opening at the bottom, in bricks | `2` |
| `wall_step` | arch only: how far each course steps in over the opening (m, 0.01–0.055) | `0.05` |
| `fault_test` | `shift` or `drop`: spoil one brick on purpose to show the repair | off |
| `fault_slot` | which slot `fault_test` spoils | `2` |
| `speed` | arm speed multiplier, 0.1–10.0 (see **Speed**) | `6.0` |
| `real_time_factor` | Gazebo speed vs. real time, `0` = as fast as possible | `1.0` |
| `physics_solver` | Gazebo contact solver: `pgs` (stays fast with many bricks) or `dantzig` (the 0.8.0 one) | `pgs` |

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=rectangle wall_columns:=4 wall_depth:=3
```

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=curve wall_columns:=5 wall_rows:=3 wall_radius:=1.0
```

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=arch
```

### Bonds: where half bricks come from

- **running** (default): every second course is shifted half a brick so no
  joint sits over the joint below. A straight, curved or arch wall then has
  to end flush, so those shifted courses start and end with a **half brick**
  (10.75 cm: half + 5 mm joint + half = one brick). Enclosures (box,
  rectangle) overlap their corners course by course instead, and a side that
  doesn't fit whole bricks gets cut pieces.
- **stack**: every brick sits straight above the one below and **every
  piece is a whole brick**: straight walls, circles, and boxes/rectangles,
  whose corners are then butt-jointed (the short sides fit between the long
  sides on every course; outer size = long side × (short side + 2 brick
  widths)). It's weaker, since nothing ties the courses together, and an
  arch can't be built with it (`wall_input` and the planner say so).

### The shapes

- **straight**: as before. In a running bond, every second course starts
  and ends with a half brick.
- **curve**: the bricks follow an arc. They touch on the inside of the bend
  and open into wedge-shaped joints on the outside, like a real curved wall.
- **circle**: a closed ring. The radius follows from the number of bricks
  (10 bricks: 0.41 m). In a running bond every second course is turned by
  half a brick.
- **box / rectangle**: four walls. The corners are bonded like real
  brickwork: on one course the long sides run the full length and the short
  sides fit between them, on the next course the other way round. Where a
  side doesn't fit whole bricks it gets cut pieces at the corners (a box of
  3 × 3 uses 11.5 cm pieces, about half a brick). In each course the
  full-length sides are laid first, so the open fingers always have room.
- **arch** (front view, not the top-view curve): a straight wall `wall_columns`
  bricks wide with an opening `wall_opening` bricks wide at the bottom. Every
  course steps in by `wall_step` on both sides (a *corbelled* arch, like the
  stepped drawing) until the gap is small enough for the next course to run
  straight across and close it; the courses above are plain wall. Default:
  6 wide, 2-brick opening, 5 cm steps, 5 courses, 30 pieces. All bricks lie
  flat, so the arm places them exactly like a straight wall. Each course is
  laid from the wall ends inwards, so the tails holding an overhanging brick
  down are in place before it. Before Gazebo starts, the planner follows
  every brick's weight down to the ground after **every** brick (lever rule,
  no mortar) and refuses a layout that would tip at any stage, e.g. a 7 cm
  step, a 3-brick opening in a 6-wide wall, or stack bond.

From these inputs, `brick_arm/layout.py` works out:

- every piece (whole, half or cut), course by course;
- one supply brick per piece plus the spares. By default they are stacked
  on **pallets** (see "Bricks delivered on pallets" above). With
  `supply_style:=grid` they lie on the ground in **two separate areas**:
  whole bricks (and spares) in the **full** area, half bricks and cut pieces
  in the **half** area. Each area is a rectangular grid of rows and columns
  `supply_spacing` apart (default 0.25 m centre to centre: a 22 cm brick
  leaves 3 cm free end to end and 15 cm side by side, room for the open
  fingers), filled row by row in the order the bricks are used; the two
  areas are at least 15 cm further apart than that. The planner picks the
  grids closest to the robot, on the side away from the structure where
  there's room; every spot is clear of the base and the structure and is
  checked with the inverse kinematics. If one grid can't hold all the full
  bricks (e.g. a 28-brick stack-bond rectangle), they go in two grids. This
  spacing is only for the supply; the joint between bricks in the structure
  stays 5 mm. A cut piece is supplied already cut;
- a travel height that clears the finished structure, and the top of the
  pallet stacks, by 30 cm.

Every point is checked with the inverse kinematics before Gazebo starts, and
so is room for the open gripper fingers next to the bricks already laid.
With the default centre and pallet supply, the planner accepts a straight
wall up to 8 wide × 5 high or 7 wide × 8 high (with the grid supply: 8 × 4,
7 × 5, 6 × 6 or 5 × 8). Wider walls fail because the arm can't reach the
ends. These are planner checks. In Gazebo, the largest wall built from
pallets so far is 6 × 6 (see Limits).

To preview a layout without ROS, run this from the package folder:

```bash
cd ~/bricks_site_v10.2_ws/src/brick_arm && python3 -m brick_arm.layout --shape box --columns 3 --rows 2
```

## Reach: what fits, and moving a structure into reach

The arm reaches a brick on the ground from **0.08 m to 1.92 m** from the
base axis (0.42–1.59 m before 0.9.0; `layout.reach_band(z)` works this out
from the inverse kinematics; higher courses differ slightly, e.g. 0.34–2.0 m
at 0.45 m up and 0.05–1.92 m at 1 m up). Nothing may come closer than
**0.35 m** to the base. Every slot, every supply spot, the point above each
one and the room for the open fingers are checked before Gazebo starts.

When a structure doesn't fit where you put it, the error says exactly why,
for example:

```
course 1, piece 1 at (-1.84, 1.00) is 2.09 m from the robot base, but the arm
reaches only 1.92 m at that height; move the structure closer or make it smaller
```

and the planner (`layout.fit`) looks for the **nearest centre** (on a 5 cm
grid; for walls also turned towards the robot) where every piece and both
supply grids fit:

- `wall_gui` shows it and offers **Move into reach**;
- `wall_input` asks `Move it there?`;
- `sim.launch.py` moves it automatically (`auto_fit:=true`, the default) and
  logs `NOTE - structure moved into reach: ...`. Use `auto_fit:=false` to
  get the error instead.

If **no** position works it says so, with the most that fits, e.g. a
straight wall of 14: `No position within reach works for 14 bricks per
course; the most that fits is 13 (for example centred at (0, 0.6), heading 0
deg)`. Examples:

| Asked for | Where it is built |
|---|---|
| straight 10 x 2, stack bond (10 directly above 10) | centre (0.25, 0.9) |
| circle of 14, 2 high (no centre given) | centre (0, 0): a ring round the robot |
| circle of 14, centre asked at (0.3, 1.0) | the robot would be outside the ring: moved to (0.05, 0.05) |
| circle of 20, pallet supply | centre (-0.05, 0): the pallet only fits there; with `supply_style:=pile` at (0, 0) |
| box (square) of 5 per side, 2 high | centre (0.05, 0.05): an enclosure round the robot |
| straight 14 x 2 | doesn't fit: the most is 13 |

**A circle is a work area round the robot.** With no centre given it is
centred on the base, and the robot must stand inside the ring: a centre that
would leave the robot outside is refused (`a circle is a work area built
round the robot, but the robot axis is 1.04 m from the centre ...`) and
moved. The smallest ring is 11 bricks (radius 0.44 m); a smaller ring would
come inside the gripper's nearest reach.

**Or with the robot outside the circle.** `circle_robot:=outside` (in
`wall_gui`: Robot (circle) = outside; in `wall_input`: answer `outside`)
builds the ring beside the robot instead: by default 10 bricks round,
centred at (0.30, 1.00), with the supply beside it. The robot axis must stay
outside the ring's outside edge; a centre that would put the robot within
the ring is refused (`the robot should stand outside the circle, ...`) and
moved. Rings from 6 bricks round work this way, as long as every brick is in
reach. The inside work area stays the default.

```bash
ros2 launch brick_arm sim.launch.py wall_shape:=circle circle_robot:=outside
```

![The robot outside the circle: the planned ring (see-through) beside the arm, the pallet in front](docs/images/circle_robot_outside.png)

![The same from above](docs/images/circle_robot_outside_top.png)

![wall_gui with Robot (circle) = outside: the ring of 10 beside the robot, READY](docs/images/wall_gui_circle_outside.png)

## Turned bricks: lining up the gripper

The supply bricks don't have to lie straight. For every pick, `brick_place`
(using `brick_arm/grasp.py`):

1. reads the brick's **real pose** from Gazebo (`/model/brick_N/pose`):
   position, heading and how flat it lies. It never picks blind;
2. refuses a brick tipped more than 10 deg (it uses another of the same
   kind) and one the arm can't reach where it lies;
3. turns the gripper to the brick's heading while swinging over to it,
   then comes straight down. A brick looks the same turned 180 deg, so
   there are two wrist turns that grip it the same way; the route planner
   takes the one the wrist reaches sooner (`route.best_heading`) and keeps
   track of which one it used, because the brick's offset in the fingers is
   measured in the gripper's own frame;
4. stops 6 cm above the brick and **looks again**; if the brick moved
   (more than 5 mm or 2 deg) it goes back up and plans again;
5. closes the fingers, checks the brick is centred between them, locks and
   lifts, then measures **how the brick sits in the gripper**. If it is more
   than 3 cm or 10 deg off it puts the brick back and tries again (up to
   3 tries); otherwise the offset is **corrected when the brick is laid**,
   so the brick, not the gripper, ends up on the slot.

It logs what it saw and did, e.g.

```
brick 4 (try 1/3): lies at (0.459, 0.602) turned -70.2 deg -> gripper turned
to 109.8 deg (wrist -57 deg, the nearer way round), straight down from 0.15 m
brick 4: held +0.0 / -0.0 mm, +0.0 deg off the gripper centre; corrected when it is laid
```

(from the default wall built from a loose pile in Gazebo: the brick lay at
-70.2 deg; the gripper turned to 109.8 deg, the same grip half a turn round,
because the wrist got there sooner.)

Try it with `supply_test:=rotated` (or the checkbox in `wall_gui`): brick 1
is turned 75 deg and the others by -80..90 deg and nudged by up to 15 mm
(made smaller where a brick would touch a neighbour or leave no room for the
fingers).

## Checking and repairing bricks

```
brick_place  ── /wall/assignments ──►  wall_inspector  ◄── /model/brick_N/pose (Gazebo)
     │         (which brick is in which slot)     │
     └────────── /wall/inspect (std_srvs/Trigger) ─┘
                 reply: list of faults (JSON)
```

`wall_inspector` is its own node. It plans the same structure, follows the
real pose of every brick, and for every laid slot decides:

| Result | Meaning |
|---|---|
| ok | within 8 mm and 3° of its slot |
| misplaced | near its slot but shifted or turned more than that |
| missing | more than 6 cm from its slot (fell off, knocked away, never arrived) |
| tipped | lying on its side or end |

It publishes a summary on `/wall/status` (`std_msgs/String`, JSON) every
second and logs when anything changes, for example `10/11 laid bricks in
place; slot 2 (brick 2) misplaced 30.0 mm / 4.0 deg off`.

`brick_place` asks it after **every brick** (so a fault is fixed before
anything is built on it) and once more at the end. For each fault:

1. **safety first**: if anything has already been built on the faulty
   brick, it is not touched (lifting it could bring the bricks above down);
2. a **misplaced** or **missing** brick is picked up **where it really is**,
   but only if it lies flat, nothing rests on it, and the open fingers clear
   every brick around it at the real poses Gazebo reports. The gripper then
   turns to the brick's real heading, centres on it, checks it is centred
   between the fingers, and lays it into its slot again;
3. a **tipped** brick, or one that can't be picked, is replaced with a spare
   of the same size (`spare_bricks:=…`) - but only if the bad brick lies
   clear of the structure, where it can't be in the way;
4. it checks again, up to 3 rounds.

If any of that isn't possible (no spare, a brick that can't be picked lying
on or next to the structure, a fault under later courses, or faults left
after 3 rounds), brick_place **stops building**, moves the arm home and logs
what needs attention, e.g.
`STOPPED - needs attention: slot 3 needs a new brick (tipped brick 3 can't be used) and there is no usable spare of length 22.0 cm. Add spare_bricks or fix it by hand.`

To watch it work, spoil a brick on purpose:

```bash
ros2 launch brick_arm sim.launch.py fault_test:=shift
```

lays brick 2 three centimetres out of line and turned 4°. `fault_test:=drop`
puts it back on the ground instead of in its slot. Tested in Gazebo, both were
found and repaired:

```
[brick_place]: fault test - laying brick 2 out of line
[brick_place]: check after slot 2: slot 2 (course 1) brick 2 is misplaced, 30.0 mm and 4.0 deg off
[brick_place]: repair: picking brick 2 where it really is
[brick_place]: brick 2: real pose (0.075, 1.030, 0.032), 4.0 deg - try 1/3
[brick_place]: repair: laying brick 2 into slot 2 again
[brick_place]: check after slot 2: all faults repaired
...
[brick_place]: 11/11 pieces laid, all in place; returning home
```

Run `ros2 topic echo /wall/status` in another terminal to follow the checks.

## Speed

| | 0.5.0 | 0.6.0 – 0.8.0 | Now (0.9.0) |
|---|---|---|---|
| Motor limits (base, shoulder, elbow, wrist pitch, wrist roll) | 1.0, 0.8, 1.0, 1.5, 2.0 rad/s | 2.2, 1.8, 2.2, 3.0, 3.5 rad/s | **3.3, 2.7, 3.3, 4.5, 5.0 rad/s** |
| Default `speed` | 2.0 | 4.0 (up to 8.0) | **6.0** (up to 10.0) |
| Straight moves (pick, lay) | 0.24 m/s | 0.48 m/s | 0.72 m/s at most, **capped at 0.6 m/s** |
| Shortest move | 1.0 s | 0.5 s | 0.4 s |
| Contact solver | dantzig | dantzig | **pgs** (`physics_solver:=dantzig` for the old one) |
| Physics step | 1 ms | **2 ms** (`physics_step:=0.001` for the old one) |
| Default 10-brick wall, simulation time | 233 s | **127 s** (with a repair, `fault_test:=shift`) |
| Same wall, real seconds on the test PC with `real_time_factor:=0` | 142 s (1 ms step) | **80 s** (2 ms step) |

The 0.9.0 motor limits are 1.5 times the 0.8.0 ones, those of a fast
industrial arm. Every joint still stays at or below 90% of its limit, and
straight moves into and out of a stack never go faster than 0.6 m/s, so a
brick is never slammed down or pulled out of the fingers.

The contact solver matters as much as the motors for a big build. DART's
default (dantzig) solves all touching bricks together, exactly, and its cost
grows very fast with their number. A finished 8 x 6 wall (51 bricks resting
on each other) ran at **0.007 x real time** with dantzig, and a build of it
almost stopped at the 45th brick. With pgs the same wall ran at about
**0.9 x real time**, with every brick within 1.3 mm of where it was put
(the arm's inspector allows 8 mm).

There are four settings:

**1. How fast the arm moves: `speed`** (default **`6.0`**, from `0.1` to
`10.0`). This multiplies every arm swing, straight move, gripper action and
settling pause. Each joint always stays at or below 90% of its motor limit
(the `velocity="..."` values in the URDF), so above about `6.0` the motors
set the pace. `speed:=1.0` is the slow base pace, handy to watch each step.

```bash
ros2 launch brick_arm sim.launch.py speed:=6.0
```

To go faster still, raise the motor limits: the `velocity` values in
`urdf/brick_arm.urdf` and `JOINT_VELOCITY_LIMITS` in
`brick_arm/kinematics.py`. They must match; a test checks this.

**2. How much work Gazebo does per second: `physics_step`** (default
`0.002` s). `0.001` is the old, finer step, which needs about twice the CPU.

**3. How fast Gazebo runs: `real_time_factor`** (default `1.0`). At `1.0`,
Gazebo never runs faster than real time. `0` lets it run as fast as your
computer can, and `2.0` allows up to twice real time. If the real-time
factor at the bottom right of the Gazebo window shows less than 100%, the
PC is the limit, and these help:

- `gui:=false`: no 3D window, which saves a lot of CPU and GPU;
- close other heavy programs;
- a smaller structure, which means fewer bricks.

```bash
ros2 launch brick_arm sim.launch.py real_time_factor:=0
```

**4. Which contact solver Gazebo uses: `physics_solver`** (default `pgs`).
`pgs` keeps a tall wall fast; `dantzig` is the 0.8.0 solver, exact but slow
once dozens of bricks rest on each other.

Because Gazebo locks every brick to the gripper the moment the robot
appears, the world now **starts paused**: `start_physics` releases all the
locks, then presses play (`physics started` in the log). Before 0.9.0 the
physics ran for a few seconds with every brick locked to the gripper; with
pgs that pulled a pallet column out of line, and it slowly tipped over during
the build. In the Gazebo window you see the world paused for 3-5 s at start.

Launch options: `gui:=false` runs Gazebo without a window, and
`run_task:=false` starts the sim (and `wall_inspector`) without starting the
task. To start the task by hand, run
`ros2 run brick_arm brick_place --ros-args -p use_sim_time:=true` and pass the
same `-p wall_shape:=… -p wall_columns:=…` values you launched with, because
the bricks in Gazebo were placed for those values.

These tests run without ROS:

```bash
cd ~/bricks_site_v10.2_ws/src/brick_arm && python3 -m pytest test/
```

## The building site

| Part | Where | File |
|---|---|---|
| Gravel ground, 80 × 80 m (texture repeats every 2 m), plain earth beyond | everywhere | `worlds/site.sdf`, `media/meshes/ground_80m.obj` |
| Concrete work slab, 10 × 10 m (8 × 8 m before version 10), top at ground level | under the arm | `media/meshes/slab_10m.obj` |
| Safety barrier, yellow and black, 0.5 m high, entrance at −y with cones | 2.9 m from the arm | `worlds/site.sdf` |
| Pallets of bricks, sand pile, cement mixer, mortar tub, cement bags, water tank, wheelbarrow | 4–7 m out | `worlds/site.sdf` |
| Site cabin, portable toilet, timber stack | 7–12 m out | `worlds/site.sdf` |
| Brick house going up: footings, walls at different heights (one racked back), door and window openings with lintels, scaffold with boards, guard rail, braces and a ladder | 8–13 m out (+y) | `site_world.py` `_house()` |
| Site road from the gate with kerbs, parked van, skip with broken bricks, site board at the gate | 4–15 m out (+x) | `site_world.py` `building_site()` |
| Mesh fence (see-through), 30 × 30 m, gate at +x; trees outside | 15–25 m out | `worlds/site.sdf` |
| Textures: gravel, concrete, clay brick, wood, sand, container steel, stacked bricks (with normal maps) | | `media/textures/*.png` |
| Gazebo window: camera, sky colour, no start dialog | | `config/gui.config` |

Every supply and laid brick has a clay texture (grain and small pores),
tinted with its own colour. The textures are made from noise by
`brick_arm/site_textures.py` and the world by `brick_arm/site_world.py`; edit
those and regenerate (from `~/bricks_site_v10.2_ws/src/brick_arm`):

```bash
ros2 run brick_arm make_site_world worlds/site.sdf
```

```bash
ros2 run brick_arm make_site_textures media
```

In the Gazebo window: left-drag orbits, the wheel zooms, middle-drag pans.
Right-click a model and choose *Follow* to keep the camera on it. The
editing toolbars and side panels are hidden for a clear view; add them back
from the ⋮ menu at the top right.

## The robot

| Part | Size | Job |
|---|---|---|
| Base | 46 cm high pedestal (16 cm before 0.9.0) | fixed to the ground |
| Shoulder block | brings the shoulder to 70 cm high (was 40 cm) | turns left and right |
| Upper arm | 100 cm (was 80 cm) | main reach |
| Forearm | 100 cm (was 80 cm); the elbow folds 160 deg each way | extends or folds the reach |
| Wrist and gripper | 25 cm to the grip point | tilts, rotates and holds |

Axes: **base yaw, shoulder, elbow, wrist pitch, wrist roll**. The two sliding
fingers are extra. In the zero pose the arm points straight up.

## How it works

```
brick_place  ──►  controllers  ──►  joints in Gazebo
(decides)         (move motors)     (physics)
```

1. `brick_place` chooses the next position (from `layout`).
2. `kinematics` turns it into five joint angles (elbow up, gripper pointing down).
3. A smooth (minimum-jerk) path of angles goes to `arm_controller`.
4. `ros2_control` (`gz_ros2_control`) drives the joints.
5. Gazebo calculates gravity and contact.

**One brick cycle:** move above the brick and turn the gripper to its heading, lower, close the fingers and lock,
lift 30 cm, swing to the structure, lower into place, unlock, open and lift
away, then ask `wall_inspector` and repair anything it reports. When the
structure is finished the arm goes home. The default 10-brick wall takes
about 1 minute of simulation time at the default `speed:=6.0` (60 s in
0.9.0; 74 s in 0.8.0 at `speed:=4.0`).

**It picks each brick where it really is, turned the way it lies.** Every
brick publishes its real pose from Gazebo on `/model/brick_N/pose`
(`geometry_msgs/PoseStamped`). `brick_place` turns the gripper to the brick's
heading before coming straight down, looks again just above it, checks the
brick is centred between the fingers, and after lifting corrects for how the
brick sits in the fingers when it lays it (see *Turned bricks* above). It
tries up to 3 times. It skips a brick that
has tipped over or can't be reached and uses another of the same size (whole
or half). After each placement it logs how far the brick ended up from its
slot, for example `brick 3 placed 0.0 mm and 0.0 deg from its slot`.

`brick_place` logs every piece, for example `[6/11] course 2, piece 1
(-0.206, 1.000, 0.0975): laying brick 6`. If a move fails, it re-plans from where the arm actually is and
tries again, up to 3 times. If it still can't continue, it says which piece
and step it stopped at, and why.

## Bricks

Whole bricks are 0.22 × 0.10 × 0.065 m and 2.5 kg. Half bricks are
0.1075 m long, so half + 5 mm joint + half = one brick. Cut pieces (boxes and
rectangles) are at least 6 cm long. Joints are 5 mm. Each brick has a
slightly different clay colour. Supply bricks lie with their long side along
world x.

### Where the bricks are made

Nothing is spawned by hand: every brick is written into the Gazebo world
before Gazebo starts.

1. `launch/sim.launch.py` reads the launch arguments and calls
   `layout.fit(...)` (or `layout.plan(...)` with `auto_fit:=false`). The
   result, a `Layout`, holds every slot of the structure and, for each supply
   brick, where it waits (`lay.supply`, `lay.supply_height(n)`,
   `lay.supply_heading(n)`) and its length (`lay.piece_length(n)`).
2. `models.world_sdf(site.sdf, lay)` loops over `lay.supply` and adds
   `brick_1 … brick_N` to the world with `models.brick_model(...)`: a box
   `BRICK_LENGTH × BRICK_WIDTH × BRICK_HEIGHT` (a half or cut piece uses its
   own length), mass `BRICK_MASS` scaled by length, friction 0.8, and a pose
   publisher that sends `/model/brick_N/pose` 10 times a second
   (`models.POSE_RATE`).
3. `models.anchor_model(N)` adds a fixed anchor with one DetachableJoint per
   brick (`/brick_N/hold`, `/brick_N/free`): every supply brick starts held
   still. `models.stock_model(lay.stock)` adds the bricks the build doesn't
   use (under the bricks in use on a full pallet, and the lower part of the
   heap) as one fixed model.
4. `models.robot_urdf(...)` adds one lock (a Gazebo DetachableJoint,
   topics `/brick_N/attach` and `/brick_N/detach`) per brick to the robot,
   and `models.bridge_arguments(N)` bridges the pose, lock and hold topics to
   ROS.

### How to get more bricks

The number of bricks is **the structure's pieces + the spares**:

- more structure: `wall_columns:=` (up to `MAX_COLUMNS` = 20),
  `wall_rows:=` (courses, up to `MAX_ROWS` = 10), `wall_depth:=` for a
  rectangle, or another `wall_shape:=`;
- more spares: `spare_bricks:=` (default 2, up to `MAX_SPARES` = 30).
  Spares are whole bricks the arm uses if one is tipped over or dropped.

The site always has more bricks than that: pallets arrive full (96 whole
bricks each) and the heap holds at least 25% extra; that stock is shown but
not used.

To allow more than these limits, raise `MAX_COLUMNS`, `MAX_ROWS` or
`MAX_SPARES` at the top of `brick_arm/layout.py`. Everything else (the
supply, the locks, the bridge, the inspector) follows the count by itself.
The arm must still reach every piece and every supply brick: `layout.fit`
says so when they don't.

### Which settings control the bricks

| What | Where | Settings |
|---|---|---|
| Size and weight | `brick_arm/layout.py` | `BRICK_LENGTH`, `BRICK_WIDTH`, `BRICK_HEIGHT`, `BRICK_MASS`, `JOINT_GAP` (half bricks follow from these), `MIN_PIECE` |
| Friction, colour, texture | `brick_arm/models.py` | `brick_model()`, `brick_colour()` |
| How the supply is arranged | launch argument | `supply_style:=pallet` (full pallets), `pile` (criss-cross heap) or `grid` (one per spot) |
| Pallet stacks | `brick_arm/layout.py` | `PALLET_LINE` (bricks per line, 3), `PALLET_LINES` (lines per layer, 4), `PALLET_MAX_LAYERS` (8: a full pallet), `PALLET_PITCH`, `PALLET_END_GAP`, `PALLET_HEIGHT`, `PALLET_MIN_RADIUS`, `PALLET_GAP`; placement in `choose_pallets()` |
| Heap | `brick_arm/layout.py` | `HEAP_SEED` (a different number gives a different heap), `HEAP_PITCH`, `HEAP_END_GAP`, `HEAP_INSET`, `HEAP_JITTER`, `HEAP_TURN`, `HEAP_LAYER_SHIFT`, `HEAP_SUPPORT`, `HEAP_FINGER_ROOM`, `HEAP_EXTRA`, `HEAP_MIN_EXTRA`, `HEAP_MAX_LAYERS`, `HEAP_CLEAR`, `HEAP_REACH_MARGIN`; shape in `heap_bricks()` / `heap_size()`, placement in `choose_pile()` |
| Held bricks | launch argument and `models.py` | `mortar:=true` (laid bricks held once checked), `anchor_model()`, `stock_model()`, `POSE_RATE` |
| Grid | launch argument and `layout.py` | `supply_spacing:=` (`SUPPLY_PITCH` default 0.25 m), `SUPPLY_MIN_RADIUS`; placement in `choose_supply()` |
| Turned supply bricks (test) | launch argument | `supply_test:=rotated` (`models.disturbed_supply()`) |
| Where the structure's bricks go | launch arguments | `wall_shape`, `wall_columns`, `wall_rows`, `wall_bond`, `wall_x`, `wall_y`, `wall_yaw`, … (see the table above) |

The planner never puts a supply brick where the arm can't pick it: every
pallet spot and every pile brick is checked with the inverse kinematics at
grip, hover and travel height, with room for the open fingers.

## The files

| File | Its role |
|---|---|
| `urdf/brick_arm.urdf` | shapes, weights, joints, motor limits, ros2_control; placeholder for brick locks |
| `worlds/site.sdf` | the building site (ground, slab, barrier, scenery, sun, sky); placeholder for the generated supply areas, plan and bricks |
| `brick_arm/kinematics.py` | angle calculations (IK and FK) |
| `brick_arm/layout.py` | **shape inputs → slots, supply positions, reach and finger checks** |
| `brick_arm/params.py` | the shape inputs as ROS parameters, shared by both nodes |
| `brick_arm/models.py` | builds the environment (see-through planned structure, wooden supply pallets or supply-area pads with grid cells, reach ring, footprint), the bricks (each with a pose publisher), the anchor that holds waiting and laid bricks, the stock bricks, brick locks and bridge topics |
| `brick_arm/brick_place.py` | order of work; picks by real pose; asks the inspector and repairs faults |
| `brick_arm/grasp.py` | **how to pick a brick**: gripper heading from the brick's real pose, straight-down approach, checks, offset in the fingers and the correction when laying |
| `brick_arm/route.py` | **the route**: which brick to fetch next, which way round to hold it, the lowest clear height for every swing (checked along the joint path), and a build-time estimate |
| `brick_arm/inspection.py` | is each brick in its slot? (ok / misplaced / missing / tipped) |
| `brick_arm/wall_inspector.py` | **node**: checks every laid brick; `/wall/inspect`, `/wall/status` |
| `brick_arm/start_physics.py` | **node**: releases every brick lock while Gazebo is paused, then starts the physics |
| `brick_arm/wall_input.py` | **asks what to build** in the terminal, checks it, then starts the launch |
| `brick_arm/drive.py` | **version 11: hold-to-drive**: drive words, a base step with wheel roll, the look-ahead stop |
| `brick_arm/vision.py` | **version 11: the wrist camera**: camera pose from the arm, pixels to site points, finding a brick's top face (centre, heading, size) |
| `brick_arm/wall_gui.py` | **input window**: what to build / check / build, map with reach area, courses, build order and headings, Move into reach, Build/Stop with progress |
| `config/controllers.yaml` | which joints each controller drives |
| `config/gui.config` | Gazebo window layout: camera on the work area, sky colour, real-time factor |
| `brick_arm/site_world.py` | **the building site**: writes `worlds/site.sdf` (`ros2 run brick_arm make_site_world`) |
| `brick_arm/site_textures.py` | makes the site textures and ground meshes in `media/` (`ros2 run brick_arm make_site_textures`) |
| `media/textures/`, `media/meshes/` | textures (PNG) and tiled ground meshes (OBJ) |
| `launch/sim.launch.py` | takes the wall inputs and starts everything in the right order |
| `test/` | IK/FK round trips, layouts and shapes for many inputs, inspector checks, the questions, generated files |
| `docs/PROCESS.md` | step-by-step process, file structure, skeleton |

## How the brick lock works

Each brick has a Gazebo `DetachableJoint` between `gripper_hand` and the
brick. It's driven by `/brick_N/attach` and `/brick_N/detach`
(`std_msgs/Empty`, bridged by `ros_gz_bridge`). Gazebo creates these joints
as soon as the models exist, so `brick_place` detaches them all first thing at
startup, and again once the controllers are up. If an arm move still fails,
it releases every brick it is not meant to be holding before it tries again,
in case a start-up lock was missed. The launch file adds one lock per brick,
and bridges five topics per brick: attach, detach, pose, hold and free.

A second DetachableJoint per brick ties it to a fixed anchor (`supply_anchor`,
`/brick_N/hold` and `/brick_N/free`). Gazebo makes these at start-up too, and
here that is wanted: every supply brick waits held still. `brick_place`
publishes `/brick_N/free` just before it picks brick N, and once the
inspector has passed a laid brick it publishes `/brick_N/hold`, which fixes
the brick where it lies (with `mortar:=true`, the default).

The arm locks a brick (attach) only once it is centred between the closed
fingers, and unlocks it (detach) when it is resting on its slot, before the
fingers open. Every run in this README picks and lays every brick this way.

## Can it build a round arch?

No, and it doesn't pretend to. The arch it builds is **corbelled**: flat
bricks stepping in. A round (voussoir) arch needs each brick tilted to point
at the arch centre, which this robot can't do:

- **Kinematics/wrist**: the IK keeps the gripper pointing straight down. The
  5 axes give a base yaw, three pitches and a wrist roll about the vertical,
  so a brick can only be tilted about the wrist-pitch axis, which is
  perpendicular to the arm's reach plane. Tilting a brick in the plane of a
  wall that faces the robot needs a sixth axis (wrist roll about the tool
  axis plus pitch) and an IK that takes a full orientation.
- **Gripper**: a tilted brick is held by friction against gravity sliding it
  out of the fingers; it needs shaped or padded jaws and a grip-force check,
  and the brick lock would have to be released at a tilt.
- **Temporary support**: voussoirs only stand once the keystone is in, so a
  centring (formwork) has to be placed first and removed after, which the
  robot has no tool for.
- **Collisions**: tilted approaches pass close to the bricks already laid;
  that needs real collision checking (e.g. MoveIt 2 with the wall in the
  planning scene), which this package doesn't use.

## Limits

- It has been run headless in Gazebo Harmonic 8.10 (ROS 2 Jazzy from
  RoboStack): the default wall (with `fault_test:=shift`, also with
  `supply_spacing:=0.30`), a circle (with `fault_test:=drop`), a box, a
  rectangle (running and stack bond), a curve and the default arch (30 pieces, worst 0.27 mm, no
  brick tilted). With the new full/half supply grids and the default
  `speed:=2.0`, the default wall (11/11 in place, 233 s of simulation time)
  and the default arch (30/30, worst 0.28 mm, 603 s) were built again.
  Every brick ended in its slot in all of these runs.
- Version 0.5.0 (gripper alignment, moving into reach), run headless in the
  same setup:
  - circle (default, 20 pieces) with `supply_test:=rotated`: brick 1 seen
    at 74.4 deg and picked with the gripper at 74.4 deg, the others at
    -60.6, 29.4, 89.4 deg, ...; 20/20 in place, every piece 0.0 mm from its
    slot, 422 s of simulation time;
  - box (default 3 x 3, 2 high): 24/24 in place, 0.0 mm, 464 s;
  - **straight 10 x 2, stack bond (10 bricks directly above 10)** with
    `supply_test:=rotated`: out of reach at the default centre, so the launch
    moved it to (0.25, 0.9); brick 1 picked at 75.0 deg; 20/20 in place,
    0.0 mm and 0.0 deg, 430 s;
  - `wall_gui` on a virtual display, **Build in Gazebo pressed** (default
    wall, turned supply): READY -> RUNNING with the progress bar and laid
    pieces outlined on the map -> FINISHED (11/11, 242 s) -> Stop.
- Version 0.6.0 (building site, faster arm, 2 ms physics), run in the same
  setup at the new defaults (`speed:=4.0`, `physics_step:=0.002`):
  - default wall with `fault_test:=shift` (1 ms step): 11/11 in place,
    the shifted brick repaired, 127 s of simulation time (233 s before);
  - the same wall at `real_time_factor:=0` with a 1 ms and a 2 ms step:
    both 11/11, worst 0.1 mm; 142 and 80 real seconds;
  - default arch (5 courses, 30 pieces): 30/30 in place, worst 0.4 mm, no
    brick tipped, 326 s (603 s before);
  - circle with `supply_test:=rotated`: brick 1 seen at 75.0 deg and
    gripped at 75.0 deg; 20/20 in place, worst 0.1 mm, 215 s (422 s before);
  - straight 10 × 2 stack wall: moved into reach to (0.25, 0.9),
    20/20 in place, worst 0.2 mm, 216 s.
- Version 0.7.0 (bricks on pallets, the new default), run headless in the
  same setup at `real_time_factor:=0`:
  - default wall: 11/11 in place, worst 0.1 mm, 109 s of simulation time;
  - default arch, from a 2-layer pallet of 18 whole bricks plus a pallet of
    12 half bricks and cut pieces: 30/30 in place, worst 0.3 mm, 331 s;
    again with a camera recording (the pictures above): 30/30, worst
    0.4 mm, 328 s;
  - straight 6 × 6 wall with 4 spares at (0.4, 1.0), 37 whole bricks on a
    4-layer pallet: 39/39 in place, worst 0.1 mm, 415 s;
  - circle with `fault_test:=drop`: brick 2 put on clear ground beside the
    pallets, found missing, picked up there and re-laid; 20/20 in place,
    196 s;
  - default wall with `supply_test:=rotated`: the pallet bricks stay
    straight (no room to turn in a packed line, and the launch says so);
    11/11 in place, 105 s.
  In every run the stack emptied from the top down, and no brick was
  skipped or tipped.
- The Gazebo **window** was run on a virtual display with software
  rendering (no GPU): it opens with the new layout and camera, and the arm
  built the default wall in it. The site pictures above are frames from
  that kind of run. On a PC with a graphics card it looks the same but
  smoother; with software rendering the real-time factor was about 70-80%.
- Not run in Gazebo: other arch sizes (only the planner's
  checks), and the "stop - needs attention" path (its checks are unit-tested; no fault test
  makes a brick unsafe to pick in the simulation).
- The brick is locked to the gripper, not held by friction. The fingers close
  to 2 mm short of the brick.
- There's no mortar. Bricks rest on each other under gravity.
- The gripper always comes straight down from above, so it can pick a brick
  that lies flat at any heading, but not one standing on its side or end
  (more than 10 deg from flat): that one is left and another used.
- The brick poses come from Gazebo, not a camera; a real robot would need a
  camera or a scanner to find each brick's position and heading.
- Obstacle checking covers the bricks, the pallets and the pile, with the
  arm's swing path checked against them; there's no full motion planner
  (MoveIt) and no detection of people.
- The only opening is the stepped arch; doors and windows with lintels
  aren't supported.
- A fault is repaired only when it is safe: nothing is built on top of it,
  it lies flat, the open fingers clear the bricks around it at its **real**
  pose, and it's in reach. A tipped brick is replaced with a spare only if
  it lies clear of the structure. Otherwise the task **stops**, the arm goes
  home and the log says what needs attention (`STOPPED - needs attention:
  ...`).
- The swing check follows the grip point at 24 points along each swing.
  Round each point it keeps a zone as wide as the held brick's half
  diagonal plus 3 cm, and the lowest point of the gripper or brick must stay
  4 cm above every brick, pallet stack and pile brick under it. The upper
  arm links aren't checked (they stay high above the
  bricks). When no lower height is clear the arm uses the old fixed travel
  height, 30 cm above the structure and the supply.
- The finger check covers the fingers and the hand next to the bricks
  around the one being picked.
- Version 0.9.0 (taller arm with more reach, reliable multi-heap pile,
  faster arm, paused start that releases the brick locks, contact-solver
  option), run headless in the same setup at `real_time_factor:=0`; the
  times are in the table under "New in 0.9.0". Also found and fixed while
  testing:
  - a pallet column could be pulled out of line in the first seconds,
    while Gazebo had every brick locked to the gripper. With `pgs` it then
    tipped over during the build (the arm skipped those bricks and stopped
    when none was left). Gazebo now starts paused until the locks are off;
    in the next run the same column was picked flat;
  - the exact solver nearly stalls a tall wall (0.005 x real time at the
    45th brick of an 8 x 6 wall). Measured with the finished wall alone and
    no robot: 0.007 x real time with dantzig, about 0.9 x with pgs. pgs was
    only reliable with a 1 ms step and not for the arch, so it is an option,
    not the default.
- Version 0.8.0 (no light tower, loose pile, circle round the robot, drag
  handles, angle correction, quicker route), run headless in the same setup
  at `real_time_factor:=0`; the times are in the table under "New in 0.8.0":
  - default wall from a loose pile: 11/11 in place; the log shows each
    brick's measured angle and the gripper turn, e.g. `brick 4 lies at
    (0.459, 0.602) turned -70.2 deg -> gripper turned to 109.8 deg (wrist
    -57 deg, the nearer way round)`;
  - default wall from pallets (11/11), default arch from pallets (30/30)
    and from a pile (30/30, worst 0.3 mm), 6 × 6 wall with spares (39/39,
    worst 0.1 mm);
  - circle 12 round the robot from a pallet: 24/24, worst 0.2 mm. The first
    try of this run stopped at the start: the first move home missed its
    goal time while three simulations shared the PC. The rerun built it.
    Since then the arm also releases any brick it isn't holding before it
    retries a move;
  - circle round the robot from a pile with `fault_test:=drop`: brick 5
    put on the ground, found missing (1288 mm off), picked where it lay
    (gripper turned to 20 deg to match it) and re-laid; 24/24 in place,
    worst 0.1 mm;
  - `wall_gui` on a virtual display: dragging moved the wall to
    (0.55, 0.85), the blue dot turned it 30 deg, the orange square made
    it 8 long (correctly CAN'T BUILD HERE), and the ring was dragged
    bigger to 19 round (READY).
- Robot outside the circle (`circle_robot:=outside`, 10 round, 2 high, at
  (0.30, 1.00)), run headless in the same setup: from a pallet 20/20 in
  place, worst 0.2 mm, 138 s; from a loose pile 20/20, worst 0.1 mm, 133 s.
- A real site machine would need industrial hardware and safety systems.

## Next improvements

1. Add a camera so the inspector doesn't rely on Gazebo's poses.
2. Use MoveIt 2 to avoid obstacles.
3. Add doors and windows (with lintel bricks).
4. Load a structure from a file (a list of runs) instead of a fixed shape.
