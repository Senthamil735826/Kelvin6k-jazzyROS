"""Driving the tracked base by hand: hold a key, it moves; let go, it stops.

The window (wall_gui) or move_base sends one of these words on
DRIVE_TOPIC, again and again for as long as a key or button is held:

    forward        both tracks forwards                     (W, Up arrow)
    back           both tracks backwards                    (S, Down arrow)
    left           left track back, right track forwards:   (A, Left arrow)
                   turns on the spot to the left
    right          turns on the spot to the right           (D, Right arrow)
    forward_left   a curve: the left track slower           (W + A)
    forward_right  ... the right track slower               (W + D)
    back_left      backing, nose swinging left              (S + A)
    back_right     backing, nose swinging right             (S + D)
    stop           stop now                                 (key let go)
    build          build from here                          (B, Enter)

and, any time (version 12), to change the driving speed while it drives:

    faster / slower    +- SPEED_STEP mm/s                   (+ / -, E / Q)
    speed N            N mm/s                               (the window's slider)

brick_place moves the base a little at a time (TICK s of the wall clock)
while the word keeps coming, like a real machine's dead-man's handle: if no
word comes for HOLD_TIMEOUT s it stops by itself. Before every step it
checks the ground ahead is clear (no laid brick, pallet or supply brick,
inside the safety barrier); if not, it stops and says why.

Real time (version 12): the driving speed is in millimetres per second of
the wall clock, as you see it. Gazebo may run slower (or faster) than real
time; RealTime measures by how much, and drive_speed() asks the base for
the speed in simulated time that gives the speed you set in real time (up
to what the base's slides allow; it says when that is the limit).

The base is a differential track drive (tracks.py); its sprockets, road
wheels and idlers turn exactly as far as each belt runs. Plain Python (no
ROS), so it is tested on its own.
"""

import collections
import math
import threading
from dataclasses import dataclass, replace

from brick_arm import route, tracks

DRIVE_TOPIC = '/robot/base_drive'
# Belt speeds (left, right) as a share of the driving speed, per word.
MOTION = {'forward': (1.0, 1.0), 'back': (-1.0, -1.0),
          'left': (-1.0, 1.0), 'right': (1.0, -1.0),
          'forward_left': (0.4, 1.0), 'forward_right': (1.0, 0.4),
          'back_left': (-1.0, -0.4), 'back_right': (-0.4, -1.0)}
SPEED_WORDS = ('faster', 'slower')
# 'loaded' (version 13): a person has loaded bricks onto the robot's tray.
WORDS = tuple(MOTION) + ('stop', 'build', 'loaded') + SPEED_WORDS
TICK = 0.1             # s (wall clock): one small step of the base
HOLD_TIMEOUT = 0.4     # s: no word for this long and the base stops by itself
LOOK_AHEAD = 0.5       # s of driving: the ground this far ahead must be clear
TURN_RATE = 0.9        # rad/s: turning on the spot (the chassis joint allows 1.0)
STOP_TIME = 0.25       # s: a smooth stop when the key is let go
NEXT_KEY_WAIT = 1.0    # s (wall clock): still driving if another key comes this soon
SPEED_STEP = 50.0      # mm/s: one press of + or -
MIN_DRIVE_MM_S = 50.0
MAX_DRIVE_MM_S = 1000.0
SLIDE_MAX = 0.55       # m/s in simulated time: the base slides allow 0.6


def combine(words):
    """One word for the drive keys held together (e.g. forward + left =
    forward_left); the last one if they cancel out. None if none."""
    words = [w for w in words if w in ('forward', 'back', 'left', 'right')]
    if not words:
        return None
    go = [w for w in words if w in ('forward', 'back')]
    turn = [w for w in words if w in ('left', 'right')]
    if go and turn:
        return f'{go[-1]}_{turn[-1]}'
    return words[-1]


def parse(text):
    """(word, value) from a message: ('forward', None), ('speed', 300.0) ...
    (None, None) if it is not a drive message."""
    words = (text or '').strip().lower().split()
    if len(words) == 1 and words[0] in WORDS:
        return words[0], None
    if len(words) == 2 and words[0] == 'speed':
        try:
            return 'speed', clamp_speed(float(words[1]))
        except ValueError:
            return None, None
    return None, None


def clamp_speed(mm_s):
    return max(MIN_DRIVE_MM_S, min(MAX_DRIVE_MM_S, float(mm_s)))


def next_speed(mm_s, word):
    """The driving speed after 'faster' or 'slower'."""
    step = SPEED_STEP if word == 'faster' else -SPEED_STEP if word == 'slower' else 0.0
    return clamp_speed(mm_s + step)


@dataclass(frozen=True)
class BaseState:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0                       # rad; 0 = facing +x
    travel: tuple = (0.0, 0.0)                 # m each belt has run (left, right)

    def positions(self):
        """Positions for route.BASE_JOINTS."""
        return [self.x, self.y, self.heading] + tracks.angles(self.travel)


def belt_speeds(word, speed=route.DEFAULT):
    """(left, right) belt speeds in m/s for a word ('stop' and others: 0, 0):
    no belt faster than the driving speed, and no turn faster than TURN_RATE."""
    left, right = MOTION.get(word, (0.0, 0.0))
    left, right = left * speed.base, right * speed.base
    w = abs(right - left) / tracks.GAUGE
    if w > TURN_RATE:
        left, right = left * TURN_RATE / w, right * TURN_RATE / w
    return left, right


def rates(word, speed=route.DEFAULT):
    """(forward m/s, turning rad/s) for a word."""
    return tracks.body_motion(*belt_speeds(word, speed))


def step(state, word, dt, speed=route.DEFAULT):
    """The base state after driving `word` for dt seconds, belts included."""
    left, right = belt_speeds(word, speed)
    v, w = tracks.body_motion(left, right)
    h0, h1 = state.heading, state.heading + w * dt
    if abs(w) < 1e-9:
        dx, dy = v * dt * math.cos(h0), v * dt * math.sin(h0)
    else:                                       # an arc (or a turn on the spot)
        r = v / w
        dx, dy = r * (math.sin(h1) - math.sin(h0)), -r * (math.cos(h1) - math.cos(h0))
    return BaseState(state.x + dx, state.y + dy, h1,
                     (state.travel[0] + left * dt, state.travel[1] + right * dt))


def velocities(state, word, speed=route.DEFAULT):
    """Joint velocities for route.BASE_JOINTS while driving `word`."""
    left, right = belt_speeds(word, speed)
    v, w = tracks.body_motion(left, right)
    return [v * math.cos(state.heading), v * math.sin(state.heading), w] + \
        tracks.rates((left, right))


def ahead(state, word, speed=route.DEFAULT, seconds=LOOK_AHEAD):
    """Points (x, y) the base passes over in the next `seconds` of `word`
    (the base itself is round enough that turning on the spot sweeps
    nothing new)."""
    out, s = [], state
    n = 5
    for _ in range(n):
        s = step(s, word, seconds / n, speed)
        out.append((s.x, s.y))
    return out


def why_blocked(state, word, clear, limit, speed=route.DEFAULT):
    """None if `word` can be driven from `state`, else the reason.
    clear(x, y): True if the base standing there keeps clear of everything;
    limit: the base axis stays within +-limit m (the safety barrier)."""
    if word not in MOTION:
        return None
    for x, y in ahead(state, word, speed):
        if abs(x) > limit or abs(y) > limit:
            return f'the safety barrier is ahead (the base stays within +-{limit:g} m)'
        if not clear(x, y):
            return 'something is in the way (a laid brick, a pallet or a supply brick)'
    return None


def describe(state):
    deg = math.degrees(math.atan2(math.sin(state.heading), math.cos(state.heading)))
    return f'({state.x:.2f}, {state.y:.2f}), facing {deg:.0f} deg'


# ------------------------------------------------------------ real time

class RealTime:
    """How fast the simulation runs: simulated seconds per wall-clock second
    over the last WINDOW s (1.0 until it has seen enough)."""
    WINDOW = 2.0

    def __init__(self):
        self.samples = collections.deque()
        self._lock = threading.Lock()

    def feed(self, sim_s, wall_s):
        with self._lock:
            if self.samples and sim_s < self.samples[-1][1]:
                self.samples.clear()               # the simulation was restarted
            self.samples.append((wall_s, sim_s))
            while len(self.samples) > 2 and wall_s - self.samples[0][0] > self.WINDOW:
                self.samples.popleft()

    def factor(self):
        with self._lock:
            if len(self.samples) < 2:
                return 1.0
            (w0, s0), (w1, s1) = self.samples[0], self.samples[-1]
        if w1 - w0 < 0.3:
            return 1.0
        return max(0.02, min(50.0, (s1 - s0) / (w1 - w0)))


def drive_speed(speed, real_mm_s, factor):
    """(route.Speed for the base in simulated time, mm/s of real time it
    gives): drives at real_mm_s as the wall clock sees it when Gazebo runs
    at `factor` x real time, as far as the slides allow (SLIDE_MAX)."""
    sim = min(real_mm_s / 1000 / factor, SLIDE_MAX)
    return replace(speed, base_mm_s=sim * 1000), sim * factor * 1000
