# brick_arm: process, file structure and skeleton

This shows how the robot works from launch to finish, the package's file
structure, and a skeleton of each file with the bodies removed. The full code
is in the files themselves.

> Tested headless in Gazebo Harmonic 8.10 with ROS 2 Jazzy: straight wall,
> curve, circle (round the robot), box, rectangle and arch, from pallets, a
> loose pile and a grid, plus both fault tests (up to 0.9.1). Version 9.0.0
> was run again for the default wall (full pallets and heap), the arch from
> the heap, the room from full pallets and from the heap, and both fault
> tests. Version 10.0.0 was run for the default wall with the UK brick, a
> small house with interlocked corners, and an open wall built from two
> robot positions (once with `auto_move:=true`, once answered by
> `ros2 run brick_arm move_base`). The Gazebo window (GUI)
> itself hasn't been tested; the `wall_gui` window has (under a virtual
> display, with simulated mouse drags).

## 1. Step-by-step process

### A. Building and starting (done once)
1. **Install** ROS 2 Jazzy, Gazebo Harmonic, `ros_gz`, `gz_ros2_control` and `ros2_controllers`.
2. **Build** the workspace with `colcon build`. This copies the URDF, world, config and launch files into `install/share/brick_arm/`.
3. **Tell the robot what to build.** Run `ros2 run brick_arm wall_gui` for a window with the inputs and a live map of the site (drag the structure to move it, the blue dot to turn it and the orange square to resize it, or click to place it and use the mouse wheel to turn it; it shows how many full and half bricks are needed and where the supply is, and **Build in Gazebo** starts the launch), or `ros2 run brick_arm wall_input` in the terminal: it asks for the shape (straight, curve, circle, box, rectangle, arch or room), how many bricks per course (plus the bend radius, the short side, the arch opening and step, or the room's doorway width), how many courses, where, the bond (explained: running = half bricks at the ends, stack = all whole bricks), the supply (pallet, pile or grid; grid also asks the spacing) and spare bricks. A circle is a work area built round the robot: its centre defaults to the robot (0, 0), and a centre that leaves the robot outside the ring is refused (and moved by `fit()`). It plans it, shows how many bricks it needs (or why it can't be built; if it is only out of reach it offers the nearest centre where it fits, `Move it there?`), then starts the launch below with those inputs. Or launch directly, for example
   `ros2 launch brick_arm sim.launch.py wall_shape:=rectangle wall_columns:=4 wall_depth:=3`.
   The arm runs at `speed:=8.0` by default, which is also the maximum (`speed:=1.0` is the slow base pace; each joint is capped at 90% of its motor limit, 4.5-6.0 rad/s, and straight moves at 0.6 m/s). Gazebo uses a 2 ms physics step and the exact dantzig contact solver (`physics_solver:=pgs physics_step:=0.001` is much faster for a big plain wall); it runs as fast as your PC can (`real_time_factor:=0`, the default; `real_time_factor:=1` for real time). Every waiting brick is held still by a fixed anchor until the arm frees it, and with `mortar:=true` (the default) every laid brick is held once the inspector has passed it, so Gazebo only works out the brick in the gripper and the few loose ones. Gazebo starts paused: `start_physics` releases every brick lock first, then starts the physics.
   Any input you leave out keeps its default: 5 wide, 2 high, centre (0.30, 1.00) (a circle: 12 bricks round the robot at (0, 0); with `circle_robot:=outside`, 10 bricks beside the robot at (0.30, 1.00)), yaw 0, running bond, pallet supply. That's 10 bricks: 9 whole + 2 halves.

### B. What the launch file does, in order
4. **Checks the structure** with `layout.plan()`. It works out every piece for the shape (running bond: every second course shifted half a brick; box/rectangle: corners overlapping course by course, cut pieces where needed; stack bond: whole bricks only, butt-jointed corners; arch: a front-view wall with an opening that steps in each course until it closes), one supply brick per piece plus the spares (default 2) (default `supply_style:=pallet`: full wooden pallets of 8 layers, 96 whole bricks, the build's bricks on top and the rest stock, and the half bricks and cut pieces on another pallet, lines 15 cm apart so the fingers fit between them, brick 1 on top; `supply_style:=pile`: a compact criss-cross heap up to 7 layers high, each layer turned 90 deg to the one below, every brick a little off line and off square but resting flat on two or more bricks with room for the open fingers beside it, the build's bricks on top and at least 25% stock under them, and the half bricks and cut pieces flat in a group beside it; `supply_style:=grid`: whole bricks in a FULL grid and half bricks and cut pieces in a separate HALF grid on the ground), and the travel height; it prints how many full and half bricks are needed. It checks every point with the inverse kinematics, that the open fingers have room next to the bricks already laid, that every piece is held up by the course below, that the supply bricks are far enough apart, and (straight walls and arches) that nothing would tip after any single brick is laid. If it only fails because of *where* it is (a piece out of the arm's 0.08-1.92 m reach on the ground, too close to the base, or no room for the supply) and `auto_fit:=true` (the default), `layout.fit()` moves the centre (and for walls the heading) to the nearest place where everything fits and logs `NOTE - structure moved into reach: ...`. If no place works, or the inputs are wrong, the launch stops here with a reason (and, for too big, the most bricks per course that would fit).
5. **Writes a world file** (`models.world_sdf`; with `supply_test:=rotated` the supply bricks are turned, brick 1 by 75 deg, and nudged): `site.sdf` (the building site: textured gravel, concrete slab, safety barrier, pallets, mixer, cabin, a brick house going up with a scaffold, the site road with a van, a skip, timber, cement bags, a water tank, a wheelbarrow, a portable toilet, a site board, fence, trees, sun; no crane or light tower; its `@MEDIA@` texture and mesh paths are set to the installed `media/` folder, and the physics step and real-time factor to the launch values) plus the environment for this layout (the planned structure as see-through ghost bricks, its yellow footprint, the wooden supply pallets with their stacked bricks, or for the grid style the blue FULL and orange HALF supply-area pads with a dark square per grid cell, a green reach ring) and the supply bricks, saved to a temporary folder. Gazebo starts with it, with the window layout in `config/gui.config` (camera on the work area) unless `gui:=false`.
6. **Builds the robot description** (`models.robot_urdf`): `brick_arm.urdf` plus the real path to `controllers.yaml` and one brick lock per brick.
7. **Starts `robot_state_publisher`**, which publishes the robot's shape and joint frames.
8. **Starts the bridge**, which carries `/clock` and every brick's real pose (`/model/brick_N/pose`) from Gazebo to ROS, and the `/brick_N/attach` and `/brick_N/detach` commands for every brick from ROS to Gazebo.
9. **Spawns the arm** into Gazebo. The `gz_ros2_control` plugin in the URDF then starts the controller manager.
10. **When spawning finishes**, it starts `joint_state_broadcaster`, the `wall_inspector` node and the `brick_place` node, passing both nodes the same structure inputs.
11. **When the broadcaster is running**, it starts `arm_controller` (5 joints) and `gripper_controller` (2 fingers).

### C. What `brick_place` does
12. **Reads the structure inputs** (`params.plan_from_node`) and gets the same plan the launch file used.
13. **Releases all the brick locks** for 3 s. Gazebo creates them locked at startup.
14. **Waits** for both controllers to be ready, then releases the locks once more.
15. **Opens the gripper** and moves the arm to the home position.
15b. **Version 10, several robot positions.** The plan says where the robot stands (`lay.stations`) and which pieces it lays from each. All poses are kept in the site frame (`self.world`) and turned into the base's frame (`lay.shifted(x, y)`) wherever the base is. The next piece is the lowest-numbered one whose supporting bricks are laid and that the arm can reach, with a fitting brick in reach. When there is none: log `MOVE THE ROBOT: ...` (and publish it on `/robot/move_request`), arm home, wait for `/robot/base_goal` (from `move_base` or the window), check the move is safe (slide range, clear of walls, pallets and bricks, clear path), drive at the base speed through `base_controller`, settle 3 s, publish `/robot/base_position`, carry on. With `auto_move:=true` it drives to the next planned position by itself.
16. **Repeats this cycle for each piece**, course by course. Each piece is logged, for example `[6/11] course 2, piece 1 (...): laying brick 6`. A failed move is re-planned from the arm's measured position and tried again, up to 3 times:

| Step | Action | How |
|---|---|---|
| 0 | **Choose the brick** (`route.rank_bricks`): of the waiting bricks of the right size that can be picked safely right now (`pick_hazard` on the real poses: flat, nothing on it, room for the fingers and the gripper hand), the one the arm can fetch and lay soonest. A brick that is only blocked for now stays in the list | `/model/brick_N/pose` |
| 0b | **Detect its angle and plan the grasp** (`grasp.plan_grasp`): refuse it if tipped more than 10 deg or out of reach; of the two gripper headings that grip it (heading and heading + 180 deg) take the one the wrist reaches sooner (`route.best_heading`, exact via `kinematics.inverse_heading`); log `lies at ... turned -70.2 deg -> gripper turned to 109.8 deg (wrist -57 deg, the nearer way round)` | plain Python |
| 1 | **Swing above the brick at the lowest clear height** (`route.travel_height`: the grip point is followed along the real joint-space path with the FK; the gripper, or the brick it holds, keeps 4 cm above every brick and pallet within reach of it), turning the wrist on the way | joint-space swing |
| 2 | Free the brick from its anchor, open the fingers and **look again** from right above it (a pose measured after the swing); if the brick moved (> 5 mm or 2 deg) plan again | `/brick_N/free`, `/model/brick_N/pose` |
| 3 | Come straight down to the brick in one move, close the fingers; **check the brick is centred**, then lock it | straight-line move, gripper controller, pose check, `/brick_N/attach` |
| 4 | Lift only as high as the swing to its slot needs (`route.carry_height`) and **measure how the brick sits in the gripper** (`grasp.held_offset`, in the gripper's own frame); more than 3 cm or 10 deg off: put it back and try again (up to 3 tries, then another brick of the same kind) | straight-line move, `/model/brick_N/pose` |
| 5 | Swing above the slot; the gripper target is **corrected for that offset** (`grasp.place_target`) so the brick, not the gripper, lands on the slot at the slot's heading; of the two ways round, the one the wrist reaches sooner | joint-space swing |
| 6 | Lower to 5 mm above the resting height | straight-line move |
| 7 | Unlock, open and lift clear of the brick just laid (`route.release_height`); tell the inspector which brick is in which slot | `/brick_N/detach`, gripper, `/wall/assignments` |
| 8 | Log how far the brick ended up from its slot | `/model/brick_N/pose` |
| 9 | **Ask the inspector** about every brick laid so far; when all are in place, hold them where they lie (mortar set) | `/wall/inspect`, `/brick_N/hold` |
| 10 | **Repair** each fault only if safe (nothing built on it, lies flat, fingers clear the real poses around it, in reach): pick it where it really is (or a spare if it tipped over clear of the structure) and lay it into its slot again; check again, up to 3 rounds. Unsafe or impossible: **stop**, arm home, log what needs attention | steps 1–8 |

17. **Final check** of the whole structure (and repair), then **returns home** and logs the total time: 57-59 s of simulation time for the default wall from full pallets at the default `speed:=8.0` (46 s from the heap; 60 s in 0.9.1 at speed 6; 74 s in 0.8.0; 109 s before the route planner). At the start it logs the planned route time next to the plain route's, e.g. `route plan: about 51 s of arm motion ...`; the build takes about 1.15 times that plan.

### C2. What `wall_inspector` does
- Plans the same structure, follows the real pose of every brick and reads `/wall/assignments`.
- For each laid slot: **ok** (within 8 mm and 3°), **misplaced** (near but off), **missing** (more than 6 cm away) or **tipped** (on its side).
- Answers `/wall/inspect` (`std_srvs/Trigger`, faults as JSON), publishes `/wall/status` every second, and logs whenever the result changes.
- `fault_test:=shift` or `fault_test:=drop` spoils one brick on purpose so you can watch it being found and repaired.

### D. What happens inside each move
18. **`brick_place` picks a target point** (x, y, z).
19. **`kinematics.inverse()`** converts it into 5 joint angles: base yaw is `atan2(y, x)`, the shoulder and elbow come from two-link geometry, wrist pitch keeps the gripper pointing down, and wrist roll lines the fingers up across the brick.
20. **A minimum-jerk path** with 31 points, each with positions and velocities, is sent as a `FollowJointTrajectory` goal.
21. **`arm_controller` interpolates** the path, and `gz_ros2_control` commands the joints in Gazebo.
22. **Gazebo calculates** gravity and contact, and shows the result.

```
brick_place ──► kinematics ──► FollowJointTrajectory ──► arm_controller ──► gz_ros2_control ──► Gazebo
     └──────────────── /brick_N/attach, /brick_N/detach ──► ros_gz_bridge ──► DetachableJoint ──┘
```

## 2. File structure

```
bricks_site_v12_ws/
└── src/
    └── brick_arm/                  ROS 2 package (ament_python)
        ├── package.xml             package name and dependencies
        ├── setup.py                install rules; brick_place, start_physics, wall_inspector,
        │                           wall_input, wall_gui, move_base, make_site_world,
        │                           make_site_textures
        ├── setup.cfg               where scripts are installed
        ├── README.md               project description
        ├── REPORT_v10.md           version 10 in plain language
        ├── REPORT_v10_1.md         version 10.1 in plain language
        ├── REPORT_v10_2.md         version 10.2 in plain language
        ├── REPORT_v10_3.md         version 10.3 in plain language
        ├── REPORT_v11.md           version 11 in plain language
        ├── docs/
        │   ├── PROCESS.md          this file
        │   └── images/             structures drawn from final Gazebo poses
        ├── resource/
        │   └── brick_arm           marker file for the ament index
        ├── brick_arm/              Python code
        │   ├── __init__.py
        │   ├── kinematics.py       IK and FK calculations
        │   ├── layout.py           brick types; shape inputs (custom corners too) -> slots,
        │   │                       interlocked bond, supply, reach and finger checks
        │   ├── stations.py         where the robot stands to build it, and the way between
        │   │                       (v11: grid paths round walls, inside a shape, never walled in)
        │   ├── drive.py            v11: hold-to-drive words, base step, look-ahead stop
        │   ├── vision.py           v11: wrist camera: pose, pixels -> site, find a brick's top
        │   ├── tracks.py           v12: tracked base: differential drive maths, the tracks' URDF
        │   ├── params.py           the shape inputs as ROS parameters (both nodes)
        │   ├── models.py           bricks, markers, locks, bridge topics for a layout
        │   ├── inspection.py       ok / misplaced / missing / tipped (plain Python)
        │   ├── grasp.py            how to pick a brick: heading, approach, offset correction
        │   ├── route.py            quickest brick, nearer wrist turn, lowest clear swing height
        │   ├── start_physics.py    node: releases every brick lock, then un-pauses Gazebo
        │   ├── brick_place.py      node: task order, inspection requests, repairs, base moves
        │   ├── move_base.py        node: asks the robot to move its base (next / x, y / dx, dy;
        │   │                       serve:=true keeps running: one move per line, for the window)
        │   ├── wall_inspector.py   node: checks every laid brick
        │   ├── wall_input.py       asks what to build (terminal), then starts the launch
        │   ├── wall_gui.py         window: one panel (help box, what to build, settings, robot
        │   │                       controls: hold W/S/A/D to drive, B build here, N next;
        │   │                       camera on/off; Build), top view + 3D / side
        │   │                       view (reach dome), brick picker, corners by click,
        │   │                       Move into reach, progress, Move the robot panel
        │   ├── site_world.py       the building site -> worlds/site.sdf
        │   └── site_textures.py    site textures and tiled ground meshes -> media/
        ├── urdf/
        │   └── brick_arm.urdf      links, joints, limits, ros2_control (+ lock placeholder)
        ├── worlds/
        │   └── site.sdf            the building site (made by site_world.py) + brick placeholder
        ├── media/
        │   ├── textures/           gravel, concrete, clay brick, wood, sand, steel (+ normal maps)
        │   └── meshes/             80 m ground and 8 m slab with repeating texture (OBJ)
        ├── config/
        │   ├── controllers.yaml    controller setup
        │   └── gui.config          Gazebo window: camera on the work area, sky colour
        ├── launch/
        │   └── sim.launch.py       structure inputs; starts everything in order
        └── test/
            ├── test_kinematics.py  IK/FK round trips, joint limits
            ├── test_layout.py      many wall inputs, rejected inputs, generated files
            ├── test_shapes.py      shapes, finger room, inspector, the questions
            ├── test_grasp_fit.py   gripper alignment, grasp checks, fit into reach, GUI
            ├── test_route.py       route planning: headings, clearance, speed-up
            ├── test_environment.py site, textures, window layout, physics step, joint speeds
            ├── test_v10.py         brick types, custom shape, interlock, robot positions, window
            ├── test_v10_1.py       text plans (houses drawn with characters), doorways, the new window
            ├── test_v10_2.py       one brick, the wheeled base
            ├── test_v10_3.py       one panel, robot controls (keys + buttons), corners by clicks
            └── conftest.py         which brick each test file plans with
```

## 3. Project skeleton

### `brick_arm/kinematics.py`
```python
import math

# Geometry (must match the URDF)
BASE_HEIGHT = 0.16
SHOULDER_HEIGHT = 0.40
UPPER_ARM = 0.80
FOREARM = 0.80
WRIST_TO_GRIP = 0.25
JOINT_NAMES = ['base_yaw', 'shoulder', 'elbow', 'wrist_pitch', 'wrist_roll']
JOINT_LIMITS = {...}                      # (lower, upper) per joint

class UnreachableError(ValueError): ...

def inverse(x, y, z, yaw=0.0, check_limits=True):
    """Grip point (x, y, z) -> 5 joint angles, elbow up, gripper down."""
    # q1 = atan2(y, x)
    # wrist point = grip point + 0.25 m straight up
    # q3 = acos(D), q2 from two-link geometry
    # q4 = pi - q2 - q3   (gripper points down)
    # q5 = wrap(q1 - yaw) (fingers across the brick)

def forward(q):
    """5 joint angles -> grip position and hand rotation (same chain as the URDF)."""

def finger_axis_heading(q): ...           # used by the tests
```

### `brick_arm/layout.py` (the input feature)
```python
BRICK_LENGTH, BRICK_WIDTH, BRICK_HEIGHT = 0.22, 0.10, 0.065
HALF_LENGTH = (BRICK_LENGTH - JOINT_GAP) / 2      # half + joint + half = one brick
MIN_PIECE = 0.06                                  # shortest cut piece
SHAPES = ('straight', 'curve', 'circle', 'box', 'rectangle', 'arch')
SHAPE_ALIASES = {'square': 'box', 'ring': 'circle', 'wall': 'straight'}
SHAPE_COLUMNS = {'straight': 5, 'curve': 5, 'circle': 12, 'box': 3, 'rectangle': 4, 'arch': 6}
SHAPE_CENTRE = {'circle': (0.0, 0.0)}   # a circle goes round the robot; others (0.30, 1.00)
ROBOT_SIDES = ('inside', 'outside')      # circle: robot inside the ring (default) or beside it
CIRCLE_MIN_COLUMNS = 11
SUPPLY_STYLES = ('pallet', 'pile', 'grid')
FINGER_OPEN, FINGER_THICK, FINGER_LENGTH = 0.07, 0.015, 0.04

class LayoutError(ValueError): ...        # readable reason it can't be built
class ReachError(LayoutError): ...        # ...only because of where it is (moving may help)

@dataclass
class Slot: x, y, z, yaw, course, column, length      # .is_half
@dataclass
class Layout: columns, rows, wall_x, wall_y, wall_yaw, bond, slots, supply, travel_z,
              shape, depth, radius, piece_lengths, supply_spacing, opening, step, zones,
              supply_style, pallets, supply_z, supply_yaw, drop_spot, pile_centre
    # .count (pieces), .supply_count, .spares, .piece_length(n), .bricks_used,
    # .full_count, .half_count, .cut_count, .zone(name),
    # .supply_pose(n) -> (x, y, z, yaw), .supply_height(n), .pallet_of(n)
@dataclass
class SupplyZone: name ('full'/'half'), columns, rows, cells, bricks   # one supply grid
@dataclass
class Pallet: name ('full'/'half'), x, y, yaw, layers, bricks, spots    # .top, .corners()

def course_pieces(columns, shifted): ...           # straight course (half bricks at the ends)
def fill_run(total): ...                           # whole bricks + cut pieces for any run
def wall_slots(...)  / curve_slots(...) / circle_slots(...) / box_slots(...)
def finger_clash(slots): ...                       # open fingers vs bricks already laid
def choose_supply(lengths, slots, side_y, travel_z, pitch): ...  # -> spots, zones: FULL and HALF
    # grids (rows x columns), closest to the base, away from the structure, apart by ZONE_GAP
def pallet_cells(cell_length): ...       # (along, across) of the spots in one layer
def pallet_loads(lengths): ...           # whole bricks / half+cut pieces -> pallet loads,
                                         # highest brick number at the bottom
def choose_pallets(lengths, slots, side_y, travel_z): ...  # -> spots, heights, headings,
    # pallets: beside the structure in base angle (short swings), every brick checked with the IK
def swing_cost(x, y, slots): ...         # mean base turn from a supply spot to the slots
def heap_bricks(rows, per_row): ...      # the criss-cross heap, bottom first: (u, v, yaw, layer)
def heap_size(need): ...                 # smallest hill-shaped heap holding `need` whole bricks
def choose_pile(lengths, slots, side_y, travel_z, shape): ...  # heap placed within reach: bricks in use on top,
    # stock under them, half/cut pieces in a group beside it (was: loose pile: bricks dropped one by
    # one round a centre beside the structure (outside any enclosure), each flat at a random
    # angle, landing in the free spot nearest the middle; fingers have room round every one
def choose_drop_spot(slots, pallets, side_y, travel_z, pile): ...  # clear ground for drop
def default_centre(shape, robot_side), centre_value(v), ring_problem(x, y, rho, robot_side): ...  # robot inside / outside the circle
def brick_report(lay): ...   # 'full bricks: 9 (BLUE area, 2 rows x 5 columns)', half, cut, spares
def reach_radius(travel_z): ...   # for the green ring
def reach_band(z): ...            # (nearest, farthest) gripper reach at height z, from the IK
def footprint(**kw): ...          # every piece where it was asked, flagged in / out of reach
def fit(**kw) -> (Layout, note):  # plan(); on ReachError the nearest centre (+ heading)
                                  # where it fits, or LayoutError with "the most that fits is N"
def plan(columns, rows, x=None, y=None, yaw_deg, bond, shape, depth, radius, spares,
         supply_spacing, opening, step, supply_style='pallet') -> Layout:
    # x / y None or 'auto' = the shape's default centre
    # check inputs -> slots for the shape -> travel height (clears the wall and the
    # pallet stacks) -> clear of base -> fingers have room -> every slot reachable
    # -> pallets (or pile, or grids)
def describe(layout): ...                 # one-line summary for logs
def main(argv): ...                       # python3 -m brick_arm.layout --shape circle ...
```

### `brick_arm/stations.py` (version 10)

```python
BASE_RADIUS, BASE_LIMIT, STATION_STEP = 0.42, 4.4, 0.25   # m
def slot_rect(s, grow=0.0): ...          # a piece's footprint
def prerequisites(slots): ...            # pieces each piece rests on or must follow
class Clearance: ...                     # cached: is the base clear of the structure at (x, y)?
def path_clear(p, q, rects): ...         # the base can drive from p to q
def base_path(p, q, rects): ...          # straight, or an L (x then y, or y then x)
def reaches(base, slot, travel_z): ...   # the arm lays this piece from there
def candidates(slots, poly=None): ...    # 0.25 m grid, clear, never inside a house
def plan_stations(slots, travel_z, poly=None, start=(0, 0), exclude=()):
    # greedy: start where it stands; then the spot that lays the most pieces
    # whose supports are laid (then the nearest) -> stations, station per
    # piece, build order, paths
def corridor_rects(stations, paths): ... # where the base drives (kept free of supplies)
def side_name(here, there): ...          # "to the left (-x) and forward (+y)"
```

### Version 12 additions

```python
# tracks.py (new): the tracked base, a differential track drive
GAUGE, BELT_WIDTH, END_RADIUS, ROAD_RADIUS, CENTRES = 0.40, 0.09, 0.08, 0.045, 0.44
WHEELS = (sprocket, road_back, road_front, idler) x (left, right)   # 8 joints
def side_speeds(v, w): ...   # v_left = v - w*GAUGE/2, v_right = v + w*GAUGE/2
def body_motion(vl, vr): ... # v = (vl + vr)/2, w = (vr - vl)/GAUGE
def angles(travel): ...      # every wheel: belt travel / its radius
def urdf(): ...              # the tracks' part of the URDF (a test keeps them equal)

# urdf: base_yaw's parent is now `chassis` (the arm turns with the vehicle)
# controllers.yaml: base_controller interpolate_from_desired_state: true

# route.py
def drive_plan(path, start, heading, speed, end_heading=None): ...  # + last turn square
def drive_samples(path, start, heading, travel, speed, end_heading=None): ...

# drive.py
MOTION = belt shares (left, right) per word; forward_left ... back_right are curves
def combine(words): ...       # W + A -> forward_left
def parse(text): ...          # 'speed 300', 'faster', 'slower', drive words
class RealTime: ...           # simulated s per wall s, from /joint_states stamps
def drive_speed(speed, real_mm_s, factor): ...   # sim speed for a real-time speed

# layout.py
def course_walk(slots, start): ...   # along the wall from a piece, then the other way
def start_order(lay, start): ...     # course by course, from the chosen brick
def start_slot_at(lay, x, y): ...    # a click -> the bottom-course slot

# brick_place.py
start_slot param                     # the chosen brick goes first
def drive_by_hand(self): ...         # steps from the commanded state, real time
def square_up(self): ...             # turn on the spot to heading 0 before building
```

### Version 11 additions

```python
# stations.py
GRID, DRIVE_CLEAR, INSIDE_WEIGHT = 0.125, 0.06, 0.6
class Ground: ...                         # grid of free ground round the laid bricks
    def spread(self, start): ...          # Dijkstra: every cell the base can drive to
    def path(self, p, q, reach=None): ... # shortest way round, then straightened
def can_get_out(ground, here, bounds): ...  # not walled in
def plan_stations(slots, travel_z, poly=None, start=(0, 0), exclude=(), done=()):
    # greedy from where it stands, keeping clear of LAID bricks only; inside
    # spots count for less; pieces that would close its way out wait; one
    # step look-ahead: every piece still to lay must stay reachable

# drive.py
DRIVE_TOPIC = '/robot/base_drive'; WORDS = forward back left right stop build
TICK, HOLD_TIMEOUT, LOOK_AHEAD, TURN_RATE, STOP_TIME = 0.1, 0.4, 0.5, 0.9, 0.25
def step(state, word, dt, speed): ...    # base pose and wheel roll after dt
def why_blocked(state, word, clear, limit, speed): ...   # barrier / something in the way

# vision.py
CAMERA_TOPIC = '/wrist_camera'; WIDTH, HEIGHT, HFOV, RATE = 400, 300, 1.4, 5
def camera_pose(q, base=(0, 0)): ...      # from the arm's joints (FK)
def pixel_points(depth, pose): ...        # every pixel -> (x, y, z) on the site
def find_brick(depth, pose, expect, length, width, top_z, hide=()): ...
    # top-face band, height-step edges cut, unlaid plan slots hidden,
    # patch nearest `expect`, smallest rectangle round it (so a square half
    # brick works too) -> Seen(x, y, z, yaw, length, width) or why not

# layout.py / grasp.py / inspection.py
def turn_period(length): ...             # pi; pi / 2 for a square half brick
def held_offset(brick, grip, yaw, period=2 * pi): ...
def slot_turn(yaw, slot): ...            # a half brick turned 90 deg is in place

# urdf: the arm joints start at the home pose (initial_value), so the arm
# never falls onto a joint stop before the controllers come up

# brick_place.py
def drive_by_hand(self): ...             # streams the base while a key is held
def driven_by_hand(self, todo, waiting): ...   # fold the arm, drive, B = build here
def suggest_position(self, todo, waiting): ...
def look(self, expect, top_z, length): ...     # a fresh picture -> find_brick
def check_laid(self, i, n): ...          # look at a brick just laid
```

### `brick_arm/move_base.py` (version 10)

```python
# ros2 run brick_arm move_base --ros-args -p next:=true | -p x:=.. -p y:=.. | -p dx:=.. -p dy:=..
def goal_from(request, position, x=None, y=None, dx=0.0, dy=0.0, use_next=False): ...
def parse_serve_line(line, request): ...   # 10.3: "goal X Y" / "next" -> (x, y);
                                           # 11: "drive WORD" / "build" -> ('drive', WORD)
class MoveBase(Node):   # reads /robot/move_request and /robot/base_position (latched),
    ...                 # publishes the goal on /robot/base_goal once
    def serve_lines(self, stream): ...   # 10.3: serve:=true, one move per line, at once
```

### `brick_arm/params.py`
```python
DEFAULTS = {'wall_shape': ..., 'wall_columns': 0, ...}   # ROS parameter names
def from_layout(lay): ...                 # parameter values for a layout (launch -> nodes)
def plan_from_node(node): ...             # declare the parameters, return layout.plan(...)
```

### `brick_arm/inspection.py` and `brick_arm/wall_inspector.py`
```python
POSITION_TOL, TURN_TOL, MISSING_DIST = 0.008, radians(3), 0.06
def classify(slot, pose): ...             # 'ok' | 'misplaced' | 'missing' | 'tipped'
def inspect(lay, assignments, poses): ... # {'laid', 'ok', 'faults': [...]}

class WallInspector(Node):                # subscribes /model/brick_N/pose, /wall/assignments
    def _on_inspect(self, request, response): ...   # /wall/inspect (std_srvs/Trigger)
    def _publish_status(self): ...                  # /wall/status every second
```

### `brick_arm/wall_input.py`
```python
class Ask: number(), whole(), choice(), yes()   # one question, Enter keeps the default
def ask_structure(ask, answers): ...      # shape, size, arch opening/step, courses, where, bond, supply style (+ grid spacing), spares
def launch_arguments(lay, options): ...   # -> ['wall_shape:=circle', ...]
def run(ask, launch=True): ...            # ask -> plan (out of reach: offer fit(), "Move it there?";
                                          # impossible: ask again) -> confirm
                                          # -> exec `ros2 launch brick_arm sim.launch.py ...`
```

### `brick_arm/wall_gui.py`
```python
FIELDS = [...]                 # the inputs, which shapes use them
def convert(values): ...       # form text -> typed values (ValueError names the field)
def plan_values(values): ...   # -> layout.plan(...)
def course_lines(lay): ...     # 'course 1: 10 pieces (10 full, 0 half), top at ..., laid 1-10'
def slot_info(lay, i): ...     # hover text: course, kind, centre, heading, reach, supply spot
def command(lay, speed, gui, fault, supply_test): ...   # -> ['ros2', 'launch', ...]
def parse_line(line): ...      # simulation log -> placed (+ which supply brick) / working / ...
def handles(vals): ...         # drag handles: 'move' (centre), 'turn' (blue dot), 'size' (orange)
def add_corner(points, x, y): ...        # custom: a clicked corner, square to the last one
def move_corner(points, k, x, y, closed): ...   # drag a corner, its neighbours follow
def shift_corners(points, dx, dy): ...   # drag the whole building
def corner_status(vals): ...   # '4 corners, 4 walls, closed ..., no doorway.'
def jog_goal(base, sent, dx, dy): ...    # one key press: a step from the last target
def handle_at(vals, x, y, r): ...
def drag_update(vals, handle, x, y, grab): ...   # -> form changes: x/y, yaw_deg or columns
class MapView: draw(lay, course, laid, asked)   # reach band (labelled), base, structure,
                               # one course with build order + headings, FULL/HALF grids,
                               # where you asked (red = out of reach) vs where it fits
class App:                     # 1. What to build  2. Check (READY / CAN'T BUILD HERE /
                               # CAN'T BUILD, Move into reach)  3. Build (speed, turned-supply
                               # test, Build / Stop, progress); drag = move / turn / resize,
                               # click = centre, wheel = turn
```

### `brick_arm/models.py`
```python
def brick_colour(n): ...                            # slight colour variation per brick
def brick_model(name, x, y, z, yaw, length, colour): ...  # SDF <model> + PosePublisher
def brick_pose_topic(n): ...                        # /model/brick_N/pose
def marker_model(name, x, y, yaw, sx, sy, rgb): ... # flat visual-only rectangle
def ghost_wall_model(lay): ...                      # see-through planned structure
def zone_models(lay): ...                           # grid style: FULL / HALF pads, a square per cell
def pallet_model(name, pallet, textured): ...       # wooden pallet: runners, deck boards, solid top
def pallet_models(lay, textured): ...               # one per pallet in the layout
def workspace_ring(lay): ...                        # green reach ring
def disturbed_supply(lay): ...                      # supply_test: brick 1 turned 75 deg, ...
def world_sdf(base_world, layout, supply_test): ... # fills <!-- GENERATED_MODELS -->
def brick_lock_plugins(count): ...                  # DetachableJoint per brick
def robot_urdf(base_urdf, controllers_path, count): ...  # fills <!-- BRICK_LOCKS -->
def bridge_arguments(count): ...                    # /clock + pose, attach, detach per brick
```

### `brick_arm/grasp.py`
```python
HOVER = 0.06                              # stop 6 cm above the brick and look again
TIPPED_UP = cos(10 deg); MAX_OFFSET = 0.03; MAX_TURN = 10 deg
def wrap_heading(a): ...                  # [-90, 90) deg: a brick is the same turned 180
@dataclass
class Grasp: grip, hover, above, yaw, wrist, note
def plan_grasp(pose, travel_z, planned_xy) -> (Grasp, None) | (None, reason)
def moved(pose_a, pose_b): ...            # > 5 mm or 2 deg between two looks
def held_offset(brick_pose, gripper_xyz, gripper_yaw): ...   # (along, across, dz, turn) or None
def place_target(x, y, z, yaw, offset): ...                  # gripper pose that lays it exactly
```

### `brick_arm/route.py`
```python
JOINT_SPEED, LINEAR_SPEED, MIN_MOVE_TIME, GRIPPER_TIME, LIMIT_MARGIN   # shared with brick_place
SWEEP, REACH_DOWN, CLEARANCE = ..., ..., 0.04   # what the gripper / held brick must clear
def swing_time(q_from, q_to, speed), linear_time(p_from, p_to, speed): ...  # as brick_place times them
def heading_choices(h), best_heading(x, y, z, h, q_now, speed, also): ...  # nearer wrist turn
def brick_obstacles(poses, lengths, skip), pallet_obstacles(lay): ...       # what to clear
def path_points(q_from, q_to): ...        # grip point along a joint-space swing (FK)
def collision(points, obstacles, ignore_ends): ...
def travel_height(q_from, to_xy, heading, low, high, obstacles, ignore_ends): ...  # lowest clear
def carry_height(pick, heading, slot_xy, low, high, obstacles): ...
def release_height(slot_z, carry_z): ...
def rank_bricks(candidates, poses, slot, q_now, speed): ...   # quickest fetch + lay first
def estimate(lay, speed, optimise=True): ...   # whole build on paper (s of arm motion)
```

### `brick_arm/brick_place.py`
```python
from brick_arm import grasp, kinematics, layout, route
GRIPPER_OPEN = 0.07
GRIPPER_CLOSED = 0.052

# Path generation
def _min_jerk(tau): ...
def joint_path(q_from, q_to, duration): ...    # joint-space swing
def linear_path(p_from, p_to, duration, yaw): ...  # straight line, IK (exact heading) per point
def to_trajectory(joint_names, path): ...      # -> JointTrajectory message

class BrickPlacer(Node):
    def __init__(self):
        # speed, fault_test, fault_slot; self.layout = params.plan_from_node(self)
        # /wall/assignments publisher (latched), /wall/inspect client
        # 2 action clients, attach/detach publisher and pose subscriber per brick,
        # /joint_states subscriber
    # helpers
    def _send(self, client, traj): ...    # run one goal; returns None or the reason it failed
    def _run_arm(self, traj, q_goal): ... # up to 3 tries, re-planned from the measured position
    def _sleep(self, seconds): ...        # sleeps in simulation time
    # motions
    def move_joints(self, q_goal): ...
    def move_to(self, x, y, z, yaw=0.0): ...
    def move_linear(self, p_from, p_to, yaw=0.0): ...
    def set_gripper(self, opening): ...
    def lock(self, n): ...
    def unlock(self, n): ...
    def release_all_bricks(self): ...      # detach every lock for 3 s
    # real brick poses
    def _on_pose(self, n, msg): ...       # store (x, y, z, yaw, up) for brick n
    def brick_pose(self, n, timeout): ... # latest pose, or None
    def _centred(self, pose, grip, yaw): ...  # within 25 mm, 30 mm, 10 deg
    def pick_brick(self, n, travel_z): ...    # grasp.plan_grasp at the real pose, turn the
        # wrist high up, straight down, look again at the hover point, grip, check centred,
        # lock, lift, measure the offset in the fingers (self.held); True when held well
    # inspection and task
    def inspect(self): ...                # call /wall/inspect -> list of faults
    def place_in_slot(self, index, n, shift=None): ...   # gripper target from
        # grasp.place_target(slot, self.held): the brick lands on the slot
    def pick_for_slot(self, index, waiting, label): ...   # first usable brick that fits
    def repair(self, waiting, courses_done, label): ...   # re-pick and re-lay each fault,
        # only when safe (nothing built on it, flat, fingers clear, reachable);
        # otherwise raise RepairStop -> _stop_for_attention(): arm home, log why
    def run(self):
        # release locks -> wait for controllers -> home
        # for each slot: pick a matching brick, lay it (or spoil it for
        # fault_test), log the error, inspect + repair
        # final inspect + repair, home, log the time

def main(): ...                           # exits with the reason if the wall can't be built
```

### `brick_arm/start_physics.py`
```python
# Gazebo's DetachableJoint locks every brick to the gripper when the robot
# appears. Gazebo starts paused; this node runs once the robot is spawned:
class StartPhysics(Node):
    def release(self): ...   # /brick_N/detach for every brick, 3 s wall time
    def unpause(self): ...   # gz service /world/site/control 'pause: false',
                             # then wait until /clock moves (5 tries)
def main(): ...              # exit 0 when the physics runs, else 1 with the reason
```

### `urdf/brick_arm.urdf`
```xml
<robot name="brick_arm">
  <!-- each link: one visual = its collision box, plus visual-only detail
       (floor flange and bolts, motor housings, joint hubs, finger pads);
       colours: signal yellow, motor grey, pedestal grey, rubber black.
       46 cm pedestal, shoulder 70 cm up, upper arm and forearm 1.00 m,
       elbow +-2.8 rad. Motor limits 3.3 / 2.7 / 3.3 / 4.5 / 5.0 rad/s -->
  <link name="world"/>   <joint world_fixed/>
  <link base_link/>      <joint base_yaw    type="revolute" axis="z"/>
  <link shoulder_block/> <joint shoulder    type="revolute" axis="y"/>
  <link upper_arm/>      <joint elbow       type="revolute" axis="y"/>
  <link forearm/>        <joint wrist_pitch type="revolute" axis="y"/>
  <link wrist/>          <joint wrist_roll  type="revolute" axis="z"/>
  <link gripper_hand/>
    <joint left_finger_joint  type="prismatic"/> <link left_finger/>
    <joint right_finger_joint type="prismatic"/> <link right_finger/>
    <joint tool0_fixed/> <link tool0/>
  <ros2_control> GazeboSimSystem, position command per joint </ros2_control>
  <gazebo> gz_ros2_control plugin -> CONTROLLERS_YAML_PATH </gazebo>
  <!-- BRICK_LOCKS -->   (launch adds one DetachableJoint per brick here)
</robot>
```

### `worlds/site.sdf`
```xml
<world name="site">
  physics (2 ms step, dantzig contact solver), Physics / UserCommands / SceneBroadcaster plugins
  scene: blue sky colour, shadows; sun (casts shadows) + soft sky fill light
  ground_plane: collision plane, 80 m textured gravel mesh 1.5 cm below z=0, earth beyond
  work_slab (concrete, top at z=0), safety_barrier (2.9 m), traffic_cones,
  pallets_of_bricks, sand_pile, cement_mixer, mortar_tub, site_cabin,
  site_fence (15 m), trees          -- all static, > 2.5 m from the arm
  <!-- GENERATED_MODELS -->   (launch adds markers and brick_1 … brick_N here)
</world>
```

### `brick_arm/site_world.py` and `brick_arm/site_textures.py`
```python
# site_world.py
def mat(rgb, spec, tex, normal, rough, metal, alpha): ...  # SDF material (PBR maps optional)
def vis(name, geom, pose, material, collide, shadows): ... # one visual (+ collision)
def model(name, pose, body, comment): ...                  # a static model
def site_sdf(): ...            # the whole world text; a test checks site.sdf matches it
def main(argv): ...            # ros2 run brick_arm make_site_world worlds/site.sdf

# site_textures.py (numpy + Pillow)
def noise(n, beta): ...        # periodic 1/f noise -> tileable textures
def specks(n, count, rmin, rmax): ...   # pebbles and pores
def normal_map(name, height, strength): ...
def make_textures(): ...       # gravel, concrete, brick, wood, sand, container, brick_stack
def quad_obj(path, size, tile): ...     # flat mesh whose texture repeats every `tile` m
def main(argv): ...            # ros2 run brick_arm make_site_textures media
```

### `config/gui.config`
```xml
MinimalScene (ogre2, sky-blue background, camera_pose looking at the work area),
scene manager, view control, camera tracking, markers, selection, world control,
world stats (real-time factor), screenshot; no start dialog, no side panels
```

### `config/controllers.yaml`
```yaml
controller_manager:      # update rate, sim time, the 3 controller types
arm_controller:          # 5 arm joints, position command; goal check only (no mid-move abort)
gripper_controller:      # 2 finger joints, position command, tolerances
```

### `launch/sim.launch.py`
```python
def generate_launch_description():
    # declare wall_shape, wall_columns, wall_rows, wall_depth, wall_radius, wall_x,
    # wall_y, wall_yaw, wall_bond, spare_bricks, supply_style, supply_spacing, wall_opening,
    # wall_step, fault_test, fault_slot, speed, auto_fit, supply_test,
    # real_time_factor, physics_step, physics_solver, circle_robot, gui, run_task
    # OpaqueFunction(_setup)

def _setup(context):
    # refuse an out-of-date layout.py (API_VERSION < 3)
    # read inputs -> layout.fit() if auto_fit else layout.plan()
    #   (moved: log NOTE; impossible: stop with the reason)
    # write world, build URDF and bridge args for this layout
    # gazebo PAUSED (gui with config/gui.config, or headless), robot_state_publisher,
    #   bridge, spawn; NOTE suggesting physics_solver:=pgs for > 40 pieces
    # on spawn exit         -> start_physics (release every brick lock, then un-pause)
    # on start_physics exit -> joint_state_broadcaster + wall_inspector + brick_place
    # on broadcaster exit -> arm_controller + gripper_controller
```

### `test/`
```python
# test_kinematics.py: IK -> FK round trip for every target, limits, finger direction, out of reach
# test_layout.py:     10-brick default, running-bond geometry (flush ends, joints over
#                     brick middles), valid/invalid inputs, generated world/URDF/bridge
# test_shapes.py:     every shape: no overlaps, every piece supported, reachable, fingers
#                     have room; circle/curve/box/arch geometry; arch stands at every
#                     stage; stack = whole bricks; supply spacing; inspector; pick
#                     safety (tipped / covered / fingers); wall_input questions
# test_grasp_fit.py:  gripper heading = brick heading at 0..255 deg (checked with FK),
#                     tipped / unreachable refused, offset in the fingers corrected,
#                     rotated supply (75 deg, no touching), reach band, square alias,
#                     fit() moves circle/box/10x2 wall into reach, too big says the most,
#                     footprint, "Move it there?", GUI log reading and course text,
#                     dragging handles (move, turn, resize; circle ring sizes)
# test_route.py:      exact-heading IK vs FK, nearer wrist turn, a brick held either way
#                     round lands exactly, collision check sees a stack under a swing,
#                     fixed travel height clears everything, quick route < 90% of the
#                     plain one, supply beside the structure, quickest brick first and
#                     never a covered one (fingers and gripper hand), release height
```
