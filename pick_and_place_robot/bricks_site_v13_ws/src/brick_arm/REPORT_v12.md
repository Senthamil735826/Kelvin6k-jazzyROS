# Version 12: report in plain language

Version 12 does four things:

1. **The arm is fixed to the vehicle.** In version 11 the arm stood on the
   sliding carriage and the vehicle body turned underneath it, so the arm
   looked "stuck" while the base turned. Now the pedestal and the arm stand
   on the chassis: when the base drives or turns, the arm goes with it.
2. **Tracks instead of wheels.** The base runs on two rubber tracks, like a
   small tracked machine (a differential track drive).
3. **Start brick: Auto or Manual.** You can pick the brick it starts from.
4. **Driving by hand in real time.** The speed you set is the speed you see
   on your clock, even when Gazebo runs slower than real time, and you can
   change it while the robot drives. Driving by hand also responds much
   better (see "Bugs found and fixed").

## 1. The arm on the vehicle

Robot model (`urdf/brick_arm.urdf`), from the ground up:

```
world -> base_x (slide) -> base_y (slide) -> base_link
      -> chassis_yaw (the heading of the whole machine)
      -> chassis: hull, deck, tracks, pedestal
            -> base_yaw -> shoulder -> elbow -> wrist_pitch -> wrist_roll -> gripper
```

In version 11 `base_yaw` hung on `base_link`, so the chassis turned on its
own. Now it hangs on `chassis`.

The arm's angles are now measured from the chassis. So before it builds,
the robot **turns on the spot to face square to the site** (heading 0).
It does this:

* at the end of every automatic drive to a new position;
* when you press **B** (build here) after driving it by hand.

The log says, for example: `turning on the spot -22 deg to face square to
the site before building (left and right tracks run opposite ways)`.

## 2. The track drive

Each side has one rubber track. Its belt runs round a **sprocket** at the
back (driven by that side's motor), an **idler** at the front, and two
**road wheels** that press it onto the ground. Base: 630 x 490 mm, tracks
90 mm wide, 400 mm apart.

| Both tracks | The base |
|---|---|
| same speed, forwards | drives straight forwards |
| same speed, backwards | drives straight back |
| different speeds | drives on a curve |
| opposite directions | turns on the spot |

The maths (`brick_arm/tracks.py`):

```
v = (v_left + v_right) / 2           w = (v_right - v_left) / 0.40 m
```

In Gazebo every sprocket, road wheel and idler turns by exactly
(belt distance / its radius). The sprocket has teeth and every wheel has a
spoke, so you can see them turn. The base **never slides sideways**.

How it really moves in Gazebo: as in version 10.2, two slides and the
heading joint hold the base. brick_place moves all three together, exactly
as the tracks would. So the base goes exactly where it is sent, to the
millimetre, which the arm needs for placing bricks. The belts do not grip
the ground through friction (see Limits).

## 3. Start brick: Auto or Manual

In the window, **2. Build settings -> Start building from**:

* **Auto**: the robot chooses (as before).
* **Manual: click a brick**: click any brick on the plan. A pink **START**
  outline shows it. A brick on a higher course picks the bottom-course
  brick under it.

With a chosen start brick:

1. The robot lays that brick **first**. If it can't reach it from where it
   stands, it asks to be moved (or drives there by itself), the same as
   between positions.
2. Then each course goes on **from there, brick by brick along the wall**:
   * a closed room goes round;
   * an open wall goes to its end, then back from the start to the other end;
   * at a doorway it jumps the gap once and goes on.
3. Each new course starts over the same place.

The launch line gets `start_slot:=N` (N = the slot number the window
shows; 0 = Auto).

## 4. Driving by hand: real time

| Key | Tracks | Base |
|---|---|---|
| W / Up | both forwards | forward |
| S / Down | both backwards | back |
| A / Left | left back, right forwards | turn left on the spot |
| D / Right | left forwards, right back | turn right on the spot |
| W + A, W + D | the inner track slower | curve left / right |
| S + A, S + D | both back, one slower | back on a curve |
| + / - (or E / Q) | | faster / slower by 50 mm/s, at once |
| B / Enter | | build from here |
| N | | drive to the suggested position |

There is also a **Drive speed** slider (50-1000 mm/s) under the keys.

**Real time.** The speed is in millimetres per second **of your clock**.
The robot measures how fast Gazebo runs and asks for more speed in
simulated time when Gazebo is slow. Example: on this PC, Gazebo with the
camera runs at about **0.33 x real time**. Without this, 200 mm/s would
look like 66 mm/s.

The base's slides allow 0.6 m/s of *simulated* time. When Gazebo is slow,
the most you can see is 0.55 m/s x Gazebo's speed. Here that is about
180 mm/s. The log says so, for example: `Gazebo runs at 0.33 x real time,
so the base can do 182 mm/s of real time at most`.

After every key press, the robot says what it really did, measured on your
clock:

```
let go after 2.6 s: the base went 251 mm (96 mm/s real time) and turned +0 deg;
belts ran +251 / +251 mm (left / right)
```

## Checked in Gazebo (on this PC: Gazebo 8.15, WSL)

Your own version-11 simulation was running at the same time. My runs used
their own ROS domain and Gazebo partition, so they did not touch it.

| Run | What | Result |
|---|---|---|
| 1 | House (22 pieces), Fastest, camera on, **Manual start at slot 9**, drives itself to a 2nd position | **22/22, all in place** (worst 0.0 mm). Slot 9 laid first, then 10-13 along the wall. Drove on its tracks to (0.25, 0.25), turning on the spot twice (the last to face square). Camera found 22 of 22, checked 22 of 22 (worst 1.1 mm). 244 s of simulated time. |
| 4 | Hand driving, Gazebo held to real time (it reached 0.31-0.35 x) | speed set 100 mm/s: **96 mm/s** measured on the wall clock; set 400 (more than Gazebo allows here): **171** forward, **165** back; turn on the spot 17 deg/s with the belts -60 / +60 mm; W+A curve: belts 61 / 152 mm; after B: turned -22 deg to face square |
| 5 | Hand driving during the build (Gazebo at real time), then B | after B it turned -7 deg to face square and built the rest from there: **22/22, all in place** (worst 0.0 mm); camera found 22 of 22, checked 22 of 22 (worst 1.1 mm); 421 s of simulated time (27 min on the wall clock at 0.33 x) |
| 7 | Three key presses one after another (final code) | forward 403 mm at **176 mm/s**, left **+30 deg** on the spot (belts -104 / +104 mm), forward 277 mm at **175 mm/s** (the most Gazebo allowed then); B: turned -32 deg square, then laid the next brick 0.0 mm from its slot |

## Bugs found and fixed

| Bug | Since | Fix |
|---|---|---|
| The arm stayed still while the vehicle turned under it | 10.2 | arm and pedestal on the chassis |
| **Hand driving crawled** (25-37 mm/s instead of the speed set; in 11 a 6 s hold moved 6 cm). Every short step was planned from where the base *measured* itself, which lags behind, so each step undid part of the last. | 11 | plan each step from where the base was *sent*, and the base controller goes on from its last command (`interpolate_from_desired_state`) |
| After letting go, the base ran on about 0.2 m | 11 | stop from where the base really is |
| At an obstacle the base crept forward 3 cm at a time while the key was held | 11 | a blocked key stays refused until you let go or press another |
| After driving by hand during a build, **B parked it again** instead of building | 11 | the drive request is cleared before it builds |
| A key pressed just after another was lost: after each drive it waited 0.45 s of *simulated* time (up to 2.6 s on this PC) and ignored keys | 11 | it waits up to 1 s for the next key, then settles by the wall clock and stops waiting the moment a key is pressed |
| Speeds in simulated time: on a slow PC everything looked slow | 11 | driving speed in real time |
| The log line "driving ..." repeated 10 times a second | new in 12 | said once per change |

## Checks

* Unit tests: **581 tests**; in the last full run **580 passed, 1 failed**
  (`python3 -m pytest -q test`). The one failure is an old timing test of
  the window's background checks
  (`test_checks_run_in_the_background_and_old_answers_are_dropped`): it
  fails now and then on this PC on the unchanged v11 too (3 of 15 tries on
  v11, 1 of 15 on v12; that code was not changed). Another old window test
  (`test_window_keys_and_buttons_send_moves_at_once`) sometimes misses its
  first key press because the window does not get focus in time on WSL
  (3 of 5 tries failed on the unchanged v11). In three full runs of
  version 12, every other test passed each time (the first run: all 581
  passed). 20 tests are
  new in `test/test_v12.py`: the tracks in the URDF match `tracks.py`, the
  arm on the chassis, sprocket / road wheels / idler, track speeds and base
  motion, curves, the turn limit, squaring up, the real-time factor and
  speed, speed words, start order (open wall, closed ring, room with a
  doorway), clicking a brick, the launch line, and the window (Manual
  start, W+A curve, + key, tracks drawn).
* flake8: clean. colcon build: OK.

## Limits

* **The tracks do not grip the ground through friction.** The base is held
  by slides and moved exactly as the tracks would move it. Friction-driven
  tracks in Gazebo slip and drift, and the robot would then need to measure
  where it is (odometry, localisation) before it could place bricks to the
  millimetre. That is a possible next step.
* The belt is drawn standing still; the sprockets, road wheels and idlers
  turn.
* The arm stays folded (home pose) while the base drives. It turns with the
  base, 0.95 m above the ground, which is higher than the walls built so
  far (it is not checked against very tall walls).
* At real time, how fast the base can drive depends on how fast your PC
  runs Gazebo (about 180 mm/s here with the camera on). Untick the camera
  or close other simulations to go faster.
* Not checked in Gazebo: S + A / S + D curves (unit-tested only), the
  speed slider by mouse (the same message as the + key, which was checked).

## Files changed or added

| File | Change |
|---|---|
| `brick_arm/tracks.py` | **new**: track geometry, differential drive maths, writes the tracks' URDF |
| `urdf/brick_arm.urdf` | tracks instead of wheels; pedestal and arm on the chassis |
| `config/controllers.yaml` | the base's track joints; `interpolate_from_desired_state` for the base |
| `brick_arm/drive.py` | track speeds, curves, speed words, real-time factor |
| `brick_arm/route.py` | drives end square to the site; belt travel |
| `brick_arm/brick_place.py` | real-time hand driving (fixed), square up, start brick, honest drive reports |
| `brick_arm/layout.py` | start order (walk along each course), start brick from a click |
| `brick_arm/move_base.py` | `drive speed N` |
| `brick_arm/wall_gui.py` | Auto / Manual start, tracks drawn, speed slider and + / - keys, curves |
| `launch/sim.launch.py` | `start_slot` argument |
| `test/test_v12.py` | **new** |
| `test/test_v10.py`, `test_v10_2.py`, `test_v10_3.py`, `test_v11.py`, `test_grasp_fit.py` | updated for tracks |
| `README.md`, `docs/PROCESS.md`, `REPORT_v12.md` | docs |
| `package.xml`, `setup.py` | version 12.0.0 |
