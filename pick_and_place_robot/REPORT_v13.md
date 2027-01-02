# Version 13: report in plain language

Version 13 does three things you asked for:

1. **The robot builds from wherever it starts.** It carries its bricks on a
   tray. When the tray is empty it stops and asks for it to be loaded.
2. **More corners:** a custom shape can have up to 22 corners (16 before).
3. **Upload a floor plan picture.** The window reads a picture of a house
   plan, shows it on the map and builds its outer walls and doorways.

It also repairs the version 12 folder (see "The v12 folder" at the end).

## 1. Why version 12 said CAN'T BUILD

In version 12 the bricks waited on pallets on the ground. Every robot
position needed room for a pallet beside it, inside the barrier and clear
of the walls. Your house (about 8 x 3.4 m, left wall at x = -5) left no room
for a pallet at 20 positions in a row. The planner then gave up with a
misleading message ("piece 44 can't be reached from anywhere"), after about
6 minutes.

## 2. The bricks ride on the robot

* A **tray** behind the arm, on the chassis: a steel board (top at 0.24 m)
  with yellow end stops. It holds **12 bricks**: two side by side across
  the robot, six layers high. The arm reaches every one of them.
* The robot is bigger with the tray, so it keeps further from walls:
  `stations.BASE_RADIUS` is **0.57 m** (0.42 m before).
* At the start the first 12 bricks lie on the tray. The brick needed first
  is on top. All the other bricks wait on **delivery pallets outside the
  barrier** (y = -6.2 m, away from the entrance cones).
* Each tray brick is **locked to the chassis** (one Gazebo lock per brick,
  `/brick_N/tray_attach` and `/brick_N/tray_detach`), so it rides with the
  robot when it drives and turns. When the arm picks a brick, that lock is
  released.
* **When the tray has no brick for the next piece**, the robot folds the arm,
  turns square and logs:

  `LOAD THE TRAY: the tray on the robot has no brick for the next piece. Load
  12 brick(s) from the delivery pallets onto it (... there), then press R ...`

  The window turns orange, shows **LOAD THE TRAY** and beeps. Load the tray
  and press **R** (or the *R tray loaded* button, or
  `ros2 topic pub --once /robot/base_drive std_msgs/msg/String "data: loaded"`).
  With `auto_move:=true` it carries on by itself.
* **In Gazebo nobody can carry bricks**, so the loading is simulated: each
  brick is taken off its delivery pallet and put on a free tray spot
  (`gz service .../set_pose`), then locked to the tray. On the real robot a
  person does this, and the robot waits for R.
* `supply_style:=tray` is the **default for a custom shape** in the window.
  Pallets and the pile still work (`supply_style:=pallet` / `pile`). The
  fixed shapes (wall, curve, box ...) do not use the tray.

Your house from the screenshot, planned with the tray: **98 pieces, 7
positions, in 2.3 s** (1 course; 3 courses: 295 pieces, 7 positions, 2.8 s).
It plans starting from where the robot stands.

## 3. Up to 22 corners

`layout.CUSTOM_MAX_POINTS = 22`. The doorway wall number goes up to 22 too.
Tested with a 20-corner shape (122 pieces, 9 positions) and a 22-corner
shape (118 pieces, 9 positions).

## 4. Upload a floor plan

Press **Upload floor plan (picture)...** (under the corner buttons), pick a
PNG or JPEG, and type how long the longest side of the house is in metres.
`brick_arm/floor_plan.py` then:

1. **Finds the walls**: the thickest lines in the picture. Everything
   thinner than a wall (text, window lines, door swings, furniture,
   dimension lines) is ignored.
2. **Finds the outer walls**: the outline of the house, ironed into walls
   along x and y with square corners, on the centre line of the walls.
3. **Doorways and windows**: a gap in an outer wall with nothing across it is
   a **doorway**. A gap with thin lines across it is a **window** and is
   built as wall.
4. **Inside walls** are drawn on the map as **blue dashed guides**. They are
   not built yet (the planner builds one outline; inside walls meeting it
   in a T need more work).
5. **Scale**: a picture has no scale of its own, so the longest side is the
   size you type (2 to 8.1 m: the house must fit inside the safety barrier).
   The house is centred on the site.

Results with your pictures (copied to `docs/samples/`):

| Picture | Read as | Plan (1 course, tray) |
| --- | --- | --- |
| smallhouse01.jpg (your floor plan) | 6.30 x 8.10 m rectangle, 1 doorway (the entry, bottom wall), 4 windows built as wall, 8 inside-wall guides; 1.4 s | 123 pieces, 8 positions, 0.5 s |
| notch_outline.png (your U outline) | 8.10 x 3.15 m, 8 corners, 1 doorway (bottom wall), 0.3 s | 107 pieces, 7 positions, 0.6 s |

Notes:

* The floor plan picture is labelled 6.0 x 9.0 m but drawn 535 x 695 pixels
  (1 : 1.30, not 1 : 1.5). The reader keeps the picture's own proportions,
  so at 8.1 m long it is 6.3 m wide. It does not read the text labels.
* 9.0 m does not fit: the barrier is at 4.4 m from the middle, so 8.1 m is
  the longest house the robot can build.

## 5. Gazebo results

GAZEBO_RESULTS

## 6. The v12 folder

Your `bricks_site_v12_ws` folder does not build: `brick_place.py` and
`launch/sim.launch.py` have indentation errors. It looks like the camera
code was being removed and the job was not finished (`vision.py` was
emptied, the world file writing and the robot description were cut out of
the launch file). `bricks_site_v12_ws.zip` is intact.

Version 13 starts from the v12 folder, finishes the camera removal and puts
back what was cut by mistake. The v12 folder and the zip are unchanged.

## 7. Limits (honest)

* Inside walls are not built, only shown.
* The robot is treated as a circle of 0.57 m round its axis. A doorway
  narrower than about 1.3 m is too narrow for it to drive through.
* Large shapes plan slowly: a 5.4 x 8.1 m outline with 3 courses took 67 s.
* The tray loading in Gazebo is simulated (bricks moved by the simulator).

## 8. Checks

TEST_RESULTS
