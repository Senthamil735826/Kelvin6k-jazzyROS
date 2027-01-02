"""wall_input: the robot asks what to build, checks it, then starts.

    ros2 run brick_arm wall_input

It asks, one question at a time (press Enter to keep the value in brackets):

  0. (the brick is the standard one: 215 x 102.5 x 65 mm; no question)
  1. shape: straight, curve, circle, box, rectangle, arch, room or custom (your
     own walls, e.g. a house, built from more than one robot position)
  2. how many bricks per course (and, for a rectangle, along the short side;
     for a curve, the bend radius; for an arch, the opening and the step)
  3. how many courses high
  4. where: the centre x, y on the ground and the direction
  5. bond (running or stack), supply (pallets, a pile or a grid), spare bricks,
     speeds (real robot: joints 1.5 rpm, straight moves and the base 200 mm/s;
     faster allowed: joints up to 8 rpm, straight moves up to 800 mm/s),
     Gazebo window

After each answer set it plans the structure with brick_arm.layout and
shows how many bricks it needs, or why the arm can't build it, and asks
again. When you confirm, it starts the simulation with
`ros2 launch brick_arm sim.launch.py ...` and the matching inputs, and also
prints that command so you can run it again later.

`--no-launch` only asks and prints the command.
"""

import argparse
import math
import os
import shlex
import shutil
import sys

from brick_arm import layout, route

SHAPE_HELP = {
    'straight': 'a straight wall',
    'curve': 'a curved wall (an arc)',
    'circle': 'a closed ring',
    'box': 'a square enclosure',
    'rectangle': 'a rectangular enclosure',
    'arch': 'a wall with a stepped (corbelled) arch opening, seen from the front',
    'room': 'a small room: four walls with bonded corners and a doorway',
    'custom': 'your own walls through corner points (a house, an L or U wall); '
              'the robot is moved between positions to build it',
}

BOND_HELP = (
    'Bond: running = every 2nd course shifted half a brick, like a real wall;\n'
    '        a straight/curved/arch wall then needs half bricks at its ends, and\n'
    '        enclosures overlap their corners instead.\n'
    '      stack = every brick straight above the one below; every piece is a\n'
    '        whole brick (enclosure corners are butt-jointed). Weaker: no\n'
    '        overlap ties the courses together. An arch needs running bond.')


def check_layout_module():
    """Clear error instead of an AttributeError when the installed
    brick_arm.layout is an older copy."""
    if getattr(layout, 'API_VERSION', 0) < 7 or 'custom' not in getattr(layout, 'SHAPES', ()):
        raise SystemExit(
            f'brick_arm.layout at {layout.__file__} is out of date (needs API_VERSION 7).\n'
            'Replace src/brick_arm with the new package, then rebuild:\n'
            '  rm -rf build install log && colcon build --symlink-install '
            '&& source install/setup.bash')


class Ask:
    """Question helper; `read` and `write` are swappable for tests."""

    def __init__(self, read=input, write=print):
        self.read = read
        self.write = write

    def _ask(self, prompt, default, convert, check=None):
        while True:
            text = self.read(f'{prompt} [{default}]: ').strip()
            if not text:
                return default
            try:
                value = convert(text)
            except ValueError:
                self.write(f'  "{text}" is not valid, try again')
                continue
            problem = check(value) if check else None
            if problem:
                self.write(f'  {problem}')
                continue
            return value

    def number(self, prompt, default, low=None, high=None):
        def check(v):
            if low is not None and v < low or high is not None and v > high:
                return f'enter a number from {low} to {high}'
            return None
        return self._ask(prompt, default, float, check)

    def whole(self, prompt, default, low, high):
        def check(v):
            return None if low <= v <= high else f'enter a whole number from {low} to {high}'
        return self._ask(prompt, default, int, check)

    def choice(self, prompt, default, options):
        def convert(text):
            text = text.lower()
            for o in options:          # accept a unique start: "rect" -> rectangle
                if o.startswith(text) and sum(p.startswith(text) for p in options) == 1:
                    return o
            raise ValueError(text)
        return self._ask(f'{prompt} ({"/".join(options)})', default, convert)

    def points(self, prompt, default, closed=True):
        def check(text):
            try:
                layout.custom_geometry(text, closed)
            except layout.LayoutError as exc:
                return str(exc)
            return None
        return self._ask(prompt, default, str, check)

    def plan(self, prompt, default):
        """A house drawn with characters, typed line by line and ended with an
        empty line; an empty first line keeps `default`. Asks again with the
        reason if it can't be read."""
        while True:
            self.write(f'{prompt} (end with an empty line; just Enter keeps this one):')
            for row in default.split('\n'):
                self.write('    ' + row)
            rows = []
            while True:
                row = self.read('  | ')
                if not row.strip():
                    break
                rows.append(row.rstrip())
            if not rows:
                return default
            text = '\n'.join(rows)
            try:
                layout.text_plan(text)
            except layout.LayoutError as exc:
                self.write(f'  {exc}; try again')
                continue
            return text

    def yes(self, prompt, default=True):
        def convert(text):
            first = text.lower()[:1]
            if first not in ('y', 'n'):
                raise ValueError(text)
            return first
        return self._ask(prompt + ' (y/n)', 'y' if default else 'n', convert) == 'y'


def ask_structure(ask, answers=None):
    """Ask for every input; `answers` holds the previous answers as defaults.
    Returns the answers dict (layout.plan keyword arguments + run options)."""
    a = dict(answers or {})
    w = ask.write
    w('')
    # Version 10.2: one standard brick, no choice to make.
    a['brick'] = layout.DEFAULT_BRICK
    layout.set_brick(a['brick'])
    w(f'Brick: {layout.BRICK.label()}')
    w('')
    w('What should I build?')
    for name, text in SHAPE_HELP.items():
        w(f'  {name:9s} {text}')
    shape = ask.choice('Shape', a.get('shape', layout.DEFAULT_SHAPE), layout.SHAPES)
    if shape != a.get('shape'):                 # new shape: its own default size and place
        side = a.get('robot_side', layout.DEFAULT_ROBOT_SIDE)
        a['columns'] = layout.default_columns(shape, side)
        a['rows'] = layout.SHAPE_ROWS.get(shape, layout.DEFAULT_ROWS)
        a['x'], a['y'] = layout.default_centre(shape, side)
    a['shape'] = shape
    side = a.get('robot_side', layout.DEFAULT_ROBOT_SIDE)
    if shape == 'circle':
        w('Robot: "inside" = the ring is a work area built round the robot;')
        w('"outside" = the ring is built beside the robot, which stands outside it.')
        new = ask.choice('Robot inside or outside the circle', side, layout.ROBOT_SIDES)
        if new != side:                          # the other side: its own default size and place
            a['columns'] = layout.default_columns(shape, new)
            a['x'], a['y'] = layout.default_centre(shape, new)
        side = new
    a['robot_side'] = side

    if shape == 'custom':
        return ask_custom(ask, a)
    if shape == 'straight':
        a['columns'] = ask.whole('How many bricks long is each course', a['columns'],
                                 1, layout.MAX_COLUMNS)
    elif shape == 'curve':
        a['columns'] = ask.whole('How many bricks long is each course', a['columns'],
                                 1, layout.MAX_COLUMNS)
        a['radius'] = ask.number('Bend radius in m (+ bends round the robot, - away)',
                                 a.get('radius', layout.DEFAULT_RADIUS))
    elif shape == 'circle':
        a['columns'] = ask.whole('How many bricks round the circle', a['columns'],
                                 layout.circle_min_columns(side), layout.MAX_COLUMNS)
    elif shape == 'box':
        a['columns'] = ask.whole('How many bricks along each side', a['columns'],
                                 2, layout.MAX_COLUMNS)
    elif shape == 'arch':
        w('Arch: a wall seen from the front with an opening in the middle. Each')
        w('course steps in over the opening until one brick bridges it (a')
        w('corbelled arch - flat bricks, no mortar). It is not the top-view curve.')
        a['columns'] = ask.whole('How many bricks wide is the wall', a['columns'],
                                 4, layout.MAX_COLUMNS)
        a['opening'] = ask.whole('Opening at the bottom, in bricks',
                                 a.get('opening', layout.DEFAULT_OPENING),
                                 1, max(1, a['columns'] - 2))
        a['step'] = ask.number('How far each course steps in (m)',
                               a.get('step', layout.DEFAULT_STEP), 0.01,
                               round(layout.MAX_STEP, 3))
    elif shape == 'room':
        w('Room: four walls in the running bond, the corners tied together, and a')
        w('doorway in the middle of the wall that faces the robot.')
        a['columns'] = ask.whole('How many bricks along the front and back walls',
                                 a['columns'], 2 * layout.ROOM_SIDE_MIN + 2, layout.MAX_COLUMNS)
        a['depth'] = ask.whole('How many bricks along the side walls',
                               a.get('depth') or layout.SHAPE_DEPTH['room'], 2,
                               layout.MAX_COLUMNS)
        a['door'] = ask.whole('Doorway width, in bricks', min(
            a.get('door', layout.DEFAULT_DOOR), a['columns'] - 2 * layout.ROOM_SIDE_MIN - 1),
            1, a['columns'] - 2 * layout.ROOM_SIDE_MIN - 1)
    else:
        a['columns'] = ask.whole('How many bricks along the long sides', a['columns'],
                                 2, layout.MAX_COLUMNS)
        a['depth'] = ask.whole('How many bricks along the short sides',
                               a.get('depth') or layout.SHAPE_DEPTH['rectangle'], 2,
                               layout.MAX_COLUMNS)
    a['rows'] = ask.whole('How many courses high',
                          a.get('rows', layout.SHAPE_ROWS.get(shape, layout.DEFAULT_ROWS)),
                          1, layout.MAX_ROWS)

    w('Where? The robot base is at (0, 0); x points forward, y to the left.')
    if shape == 'circle' and side == 'inside':
        w('A circle is a work area built round the robot: keep the robot inside it.')
    elif shape == 'circle':
        w('The circle is built beside the robot: keep the robot outside it.')
    cx, cy = layout.default_centre(shape, side)
    a['x'] = ask.number('Centre x in m', a.get('x', cx))
    a['y'] = ask.number('Centre y in m', a.get('y', cy))
    if shape != 'circle':
        a['yaw_deg'] = ask.number('Direction in degrees (0 = along x)',
                                  a.get('yaw_deg', layout.DEFAULT_YAW_DEG), -180, 180)
    if shape == 'room':
        w('A room is always built in the running bond (it ties the corners and the')
        w('door jambs together).')
        a['bond'] = 'running'
    else:
        w(BOND_HELP)
        a['bond'] = ask.choice('Bond', a.get('bond', layout.DEFAULT_BOND), layout.BONDS)
    w('Supply: "pallet" = full pallets of bricks, 8 layers high; the arm takes the top')
    w('brick first; "pile" = a heap on the ground, each layer crossed over the one')
    w('below and every brick a little off line (the arm measures each brick and')
    w('turns to match); "grid" = one brick per spot on the ground.')
    a['supply_style'] = ask.choice('Supply', a.get('supply_style', layout.DEFAULT_SUPPLY_STYLE),
                                   layout.SUPPLY_STYLES)
    if a['supply_style'] == 'grid':
        w('Their spacing is separate from the '
          f'{layout.JOINT_GAP * 1000:.0f} mm joint between bricks in the structure.')
        a['supply_spacing'] = ask.number(
            'Supply spacing, centre to centre in m',
            a.get('supply_spacing', layout.SUPPLY_PITCH),
            round(layout.MIN_SUPPLY_SPACING, 3), layout.MAX_SUPPLY_SPACING)
    a['spares'] = ask.whole('Spare bricks for replacements',
                            a.get('spares', layout.DEFAULT_SPARES), 0, layout.MAX_SPARES)
    return a


def ask_custom(ask, a):
    """The questions for a custom shape (walls through corner points)."""
    w = ask.write
    w('Custom shape: draw the house with characters, one character = one brick')
    w(f'length ({(layout.BRICK_LENGTH + layout.JOINT_GAP) * 1000:.0f} mm): # = wall, D = '
      f'doorway, space = nothing. Walls are')
    w('one character thick; draw only the outside walls. Or give corner points.')
    if ask.yes('Draw it with characters?', not a.get('points') or bool(a.get('plan_text'))):
        a['plan_text'] = ask.plan('House plan', layout.plan_decode(
            a.get('plan_text') or layout.DEFAULT_PLAN))
        a['points'], a['door'] = '', 0
        a['rows'] = ask.whole('How many courses high',
                              a.get('rows', layout.SHAPE_ROWS['custom']), 1, layout.MAX_ROWS)
        a['bond'] = 'running'
        style = a.get('supply_style', layout.DEFAULT_SUPPLY_STYLE)
        a['supply_style'] = ask.choice('Supply', style if style != 'grid' else 'pallet',
                                       ('pallet', 'pile'))
        a['spares'] = ask.whole('Spare bricks for replacements',
                                a.get('spares', layout.DEFAULT_SPARES), 0, layout.MAX_SPARES)
        return a
    a['plan_text'] = ''
    w('Give the corners of the wall centre lines as x,y in m,')
    w('separated by ";". Every wall runs along x or y with square corners (as a')
    w('house plan); the corners are kept on a half-brick grid. The robot stands at')
    w('(0, 0) to start; it builds what it can reach, then asks to be moved.')
    a['points'] = ask.points('Corners', a.get('points') or layout.default_custom_points(),
                             a.get('closed', True))
    a['closed'] = ask.yes('Closed (the last corner joins the first, like a house)?',
                          a.get('closed', True))
    a['door'] = ask.whole('Doorway width in bricks (0 = no door)',
                          a.get('door', layout.DEFAULT_DOOR), 0, layout.MAX_COLUMNS)
    if a['door']:
        walls = len(layout.custom_geometry(a['points'], a['closed'])) - (0 if a['closed'] else 1)
        a['door_wall'] = ask.whole('Which wall has the doorway (1 = from the first corner '
                                   'to the second)', min(a.get('door_wall', 1), walls), 1, walls)
    a['rows'] = ask.whole('How many courses high', a.get('rows', layout.SHAPE_ROWS['custom']),
                          1, layout.MAX_ROWS)
    w('A custom shape is built in the running bond, the corners interlocked.')
    a['bond'] = 'running'
    w('Supply: "pallet" = full pallets beside every robot position; "pile" = a heap.')
    style = a.get('supply_style', layout.DEFAULT_SUPPLY_STYLE)
    a['supply_style'] = ask.choice('Supply', style if style != 'grid' else 'pallet',
                                   ('pallet', 'pile'))
    a['spares'] = ask.whole('Spare bricks for replacements',
                            a.get('spares', layout.DEFAULT_SPARES), 0, layout.MAX_SPARES)
    return a


PLAN_ANSWER_KEYS = ('columns', 'rows', 'x', 'y', 'yaw_deg', 'bond', 'shape', 'depth',
                    'radius', 'spares', 'supply_spacing', 'opening', 'step', 'supply_style',
                    'robot_side', 'door', 'brick', 'points', 'closed', 'door_wall',
                    'plan_text')


def plan_answers(a):
    keys = PLAN_ANSWER_KEYS
    if a.get('shape') != 'custom':
        keys = [k for k in keys if k not in ('points', 'closed', 'door_wall', 'plan_text')]
    return layout.plan(**{k: a[k] for k in keys if k in a})


def launch_arguments(lay, options):
    """`name:=value` launch arguments for this layout and run options."""
    if lay.shape == 'custom':
        args = {'wall_shape': 'custom',
                'custom_points': layout.points_text(lay.points).replace(' ', ''),
                'custom_closed': str(lay.closed).lower(), 'wall_rows': lay.rows,
                'wall_door': lay.door}
        if lay.doors and (len(lay.doors) > 1 or lay.doors[0][2] >= 0):
            args['custom_doors'] = layout.doors_text(lay.doors).replace(' ', '')
        elif lay.door:
            args['door_wall'] = lay.door_wall
        args['spare_bricks'] = lay.spares
        if lay.supply_style != layout.DEFAULT_SUPPLY_STYLE:
            args['supply_style'] = lay.supply_style
        args.update(options)
        return [f'{k}:={v}' for k, v in args.items()]
    args = {
        'wall_shape': lay.shape,
        'wall_columns': lay.columns,
        'wall_rows': lay.rows,
        'wall_x': f'{lay.wall_x:g}',
        'wall_y': f'{lay.wall_y:g}',
        'wall_bond': lay.bond,
    }
    if lay.shape != 'circle':
        args['wall_yaw'] = f'{math.degrees(lay.wall_yaw):g}'
    elif lay.robot_side != layout.DEFAULT_ROBOT_SIDE:
        args['circle_robot'] = lay.robot_side
    if lay.shape in ('rectangle', 'room'):
        args['wall_depth'] = lay.depth
    if lay.shape == 'room':
        args['wall_door'] = lay.door
    if lay.shape == 'curve':
        args['wall_radius'] = f'{lay.radius:g}'
    if lay.shape == 'arch':
        args['wall_opening'] = lay.opening
        args['wall_step'] = f'{lay.step:g}'
    args['spare_bricks'] = lay.spares
    if lay.supply_style != layout.DEFAULT_SUPPLY_STYLE:
        args['supply_style'] = lay.supply_style
    if lay.supply_style == 'grid' and abs(
            lay.supply_spacing - max(layout.SUPPLY_PITCH, layout.MIN_SUPPLY_SPACING)) > 1e-9:
        args['supply_spacing'] = f'{lay.supply_spacing:g}'
    args.update(options)
    return [f'{k}:={v}' for k, v in args.items()]


def run(ask, launch=True, execute=None):
    """The whole conversation. Returns the launch command (a list)."""
    check_layout_module()
    w = ask.write
    w('Brick-laying robot: tell me what to build.')
    answers = None
    while True:
        answers = ask_structure(ask, answers)
        try:
            lay = plan_answers(answers)
        except layout.ReachError as exc:
            if answers.get('shape') == 'custom':
                w(f'\nI can\'t build that: {exc}.')
                w('Let\'s change something (Enter keeps an answer).')
                continue
            w(f'\nI can\'t build that where you asked: {exc}.')
            try:
                lay, _ = layout.fit(**answers)
            except layout.LayoutError as why:
                w(f'{why}.')
                w('Let\'s change something (Enter keeps an answer).')
                continue
            w(f'It fits if the centre is at ({lay.wall_x:g}, {lay.wall_y:g})'
              + ('' if lay.shape == 'circle' else
                 f', heading {math.degrees(lay.wall_yaw):g} deg') + '.')
            if not ask.yes('Move it there?'):
                w('OK, let\'s change something (Enter keeps an answer).')
                continue
            answers.update(x=lay.wall_x, y=lay.wall_y, yaw_deg=math.degrees(lay.wall_yaw))
        except layout.LayoutError as exc:
            w(f'\nI can\'t build that: {exc}.')
            w('Let\'s change something (Enter keeps an answer).')
            continue
        w('')
        w('Plan: ' + layout.describe(lay))
        for line in layout.brick_report(lay):
            w(line)
        w(f'I need {lay.supply_count} bricks in the supply '
          f'({lay.count} pieces to lay' + (f' + {lay.spares} spare' if lay.spares else '')
          + ').')
        for line in layout.station_report(lay):
            w(line)
        if ask.yes('Build this?'):
            break
        w('OK, let\'s change it (Enter keeps an answer).')

    options = {}
    w('Speeds (Enter = the robot\'s real top speeds; you can only go slower):')
    rpm = ask.number('Arm joints, rpm (real robot 1.5, fast 4.5)', route.REAL_JOINT_RPM,
                     route.MIN_JOINT_RPM, route.MAX_JOINT_RPM)
    linear = ask.number('Gripper in straight lines, mm/s (real robot 200, fast 500)',
                        route.REAL_LINEAR_MM_S, route.MIN_LINEAR_MM_S, route.MAX_LINEAR_MM_S)
    if rpm != route.REAL_JOINT_RPM:
        options['joint_speed_rpm'] = f'{rpm:g}'
    if linear != route.REAL_LINEAR_MM_S:
        options['linear_speed'] = f'{linear:g}'
    if len(lay.stations) > 1:
        base = ask.number('Wheeled base, mm/s', route.REAL_BASE_MM_S, route.MIN_LINEAR_MM_S,
                          route.MAX_BASE_MM_S)
        if base != route.REAL_BASE_MM_S:
            options['base_speed'] = f'{base:g}'
        w('When it has built everything it can reach, the robot asks to be moved.')
        if ask.yes('Let it drive to the next position by itself instead?', False):
            options['auto_move'] = 'true'
    if not ask.yes('Show the Gazebo window?'):
        options['gui'] = 'false'
    if ask.yes('Show a brick repair (lay one brick wrong on purpose)?', False):
        options['fault_test'] = ask.choice('Which fault', 'shift', ('shift', 'drop'))
    cmd = ['ros2', 'launch', 'brick_arm', 'sim.launch.py'] + launch_arguments(lay, options)
    w('')
    w('Command (you can run it again later):')
    w('  ' + shlex.join(cmd))
    if launch:
        if shutil.which('ros2') is None:
            w('ros2 is not on PATH; source your ROS setup and run the command above.')
        else:
            w('Starting the simulation ...')
            sys.stdout.flush()
            (execute or (lambda c: os.execvp(c[0], c)))(cmd)
    return cmd


def main(argv=None):
    p = argparse.ArgumentParser(description='Ask what to build, then start the robot.')
    p.add_argument('--no-launch', action='store_true',
                   help='only ask and print the launch command')
    a, _ = p.parse_known_args(argv)     # ignore --ros-args from `ros2 run`
    try:
        run(Ask(), launch=not a.no_launch)
    except (EOFError, KeyboardInterrupt):
        print('\ncancelled')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
