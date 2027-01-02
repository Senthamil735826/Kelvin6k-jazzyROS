"""Start Gazebo, the arm, its controllers, the inspector and the task.

Easiest: let the robot ask you what to build, then it runs this file:
  ros2 run brick_arm wall_input

User input (launch arguments):
  wall_shape:=straight   straight, curve, circle, box, rectangle, arch, room or
                         custom (walls along corner points you give; the robot
                         is moved between positions to build it)
  (version 10.2: one standard brick, 215 x 102.5 x 65 mm; the window and
   wall_input no longer ask. wall_brick:= still exists for old commands.)
  custom_points:="x,y; x,y; ..."  custom only: wall centre-line corners (m),
                         every wall along x or y ('' = a small house)
  custom_closed:=true    custom only: true = the last corner joins the first
                         (a house); false = an open run (an L or U wall)
  door_wall:=1           custom only: the wall with the doorway (1 = from the
                         first corner to the second); wall_door:=0 = no door
  custom_doors:="2:2; 4:1:0.5"  custom only: any number of doorways, each
                         "wall:bricks[:centre m from the wall's first corner]"
  custom_plan:="#######/#.....#/###DD##"  custom only: the house drawn with
                         characters, rows joined by '/', '.' = nothing, # = wall,
                         D = doorway, one character = one brick length; its front
                         wall's middle goes to wall_x, wall_y (auto = 0, 1 m)
  wall_columns:=0        bricks per course along the main run
                         (0 = shape default: straight 5, curve 5, circle 12
                         (10 with circle_robot:=outside), box 3, rectangle 4,
                         arch 6); a circle round the robot needs 11 or more
  wall_rows:=0           courses high (0 = shape default: 2, arch 5)
  wall_depth:=3          rectangle only: bricks along the short sides
  wall_radius:=1.0       curve only: bend radius (m); + bends round the
                         robot, - bends away
  wall_x:=auto           centre x (m; auto = 0.30, or 0 for a circle: a circle is
                         a work area built round the robot, which stands inside it)
  wall_y:=auto           centre y (m; auto = 1.00, or 0 for a circle)
  circle_robot:=inside   circle only: 'inside' = the robot stands inside the
                         ring (a work area round it); 'outside' = the ring is
                         built beside the robot (auto centre 0.30, 1.00)
  wall_yaw:=0.0          direction (deg, 0 = along world x)
  wall_bond:=running     'running' (every 2nd course shifted half a brick)
                         or 'stack'
  spare_bricks:=2        extra whole bricks for replacing a tipped brick
  supply_style:=pallet   'pile': a loose pile on the ground at random angles;
                         'pallet': supply bricks stacked in layers on pallets
                         (the arm takes the top brick first); 'grid': one
                         brick per spot on the ground; 'tray' (version 13,
                         custom shapes): the bricks ride on a tray on the
                         robot, loaded again from the delivery pallets
                         outside the barrier when it is empty
  supply_spacing:=0      grid style: supply bricks centre to centre (m; 0 = the
                         brick's own spacing)
  wall_opening:=2        arch only: opening at the bottom, in bricks
  wall_step:=0.05        arch only: how far each course steps in (m)
  auto_fit:=true         out of reach where asked: move to the nearest place
                         that fits (and say so); false = stop with the reason
  supply_test:=rotated   supply bricks turned (brick 1 by 75 deg) and shifted,
                         to watch the gripper line up with each one

Checking and repair:
  wall_inspector checks every laid brick against its slot; brick_place
  re-lays any misplaced or missing brick. To see it work:
  fault_test:=shift      lay brick fault_slot 3 cm out of line on purpose
  fault_test:=drop       put brick fault_slot on the ground instead
  fault_slot:=2          which slot the fault test spoils

Speed (the defaults are the real robot's speeds; version 10.3 allows faster):
  joint_speed_rpm:=1.5   top speed of every arm joint, rpm (most 8;
                         the window's Fast = 4.5, Fastest = 8)
  linear_speed:=200      top gripper speed in straight lines (picking, laying),
                         mm/s (most 800; Fast = 500, Fastest = 800)
  base_speed:=200        top speed of the wheeled base, mm/s (most 200)

Mobile base:
  auto_move:=false       when everything in reach is built the robot asks to be
                         moved (log, /robot/move_request, the GUI) and waits;
                         move it with the GUI's robot panel or
                         ros2 run brick_arm move_base --ros-args -p next:=true
                         true = it drives to the next position by itself
  start_slot:=0          version 12: the brick to start building from (slot number
                         as the window shows it); 0 = the robot chooses (automatic)

Gazebo:
  physics_step:=0.002    Gazebo physics step in seconds; 0.002 needs about half the
                         CPU of 0.001 and lays bricks just as accurately with the
                         dantzig solver (use 0.001 with physics_solver:=pgs)
  physics_solver:=dantzig  DART contact solver. dantzig (default) is exact but
                         slows down sharply as bricks pile up; pgs (with
                         physics_step:=0.001) stays fast and built an 8 x 6 wall
                         51/51, but let an arch sag: for big plain walls only
  real_time_factor:=1.0  how fast Gazebo may run: 1.0 = real time,
                         0 = as fast as your computer can

Examples:
  ros2 launch brick_arm sim.launch.py wall_columns:=4 wall_rows:=3 wall_x:=0.5 wall_y:=0.9
  ros2 launch brick_arm sim.launch.py wall_shape:=circle wall_columns:=14
  ros2 launch brick_arm sim.launch.py wall_shape:=circle circle_robot:=outside
  ros2 launch brick_arm sim.launch.py wall_shape:=arch supply_style:=pile
  ros2 launch brick_arm sim.launch.py wall_shape:=rectangle wall_columns:=4 wall_depth:=3
  ros2 launch brick_arm sim.launch.py wall_shape:=arch

Order:
  0. check the structure can be built (brick_arm.layout) and stop with a
     reason if not; write a world with the right supply bricks
  1. Gazebo (paused), robot_state_publisher, ROS<->Gazebo bridge
  2. spawn the arm into Gazebo
  3. once spawned: start_physics releases every brick lock (Gazebo locks
     them all to the gripper when the robot appears), then un-pauses Gazebo,
     so no physics step runs while the bricks are locked
  4. once the physics runs: joint_state_broadcaster, wall_inspector and
     brick_place (it releases the bricks again, then waits for the controllers)
  5. once the broadcaster is up: arm_controller and gripper_controller
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from brick_arm import layout, models, params, route


def _centre(context, name):
    text = LaunchConfiguration(name).perform(context)
    try:
        return layout.centre_value(text)
    except ValueError:
        raise RuntimeError(f'{name}:={text} is not a number or auto') from None


def _number(context, name, kind):
    text = LaunchConfiguration(name).perform(context)
    try:
        value = float(text)
    except ValueError:
        raise RuntimeError(f'{name}:={text} is not a number') from None
    if kind is int:
        if value != int(value):
            raise RuntimeError(f'{name}:={text} must be a whole number')
        return int(value)
    return value


def _setup(context):
    if getattr(layout, 'API_VERSION', 0) < 7 or 'custom' not in getattr(layout, 'SHAPES', ()):
        raise RuntimeError(
            f'brick_arm.layout at {layout.__file__} is out of date (no API_VERSION 7). '
            'Replace src/brick_arm with the new package, then: rm -rf build install log '
            '&& colcon build --symlink-install && source install/setup.bash')
    pkg = get_package_share_directory('brick_arm')
    columns = _number(context, 'wall_columns', int)
    rows = _number(context, 'wall_rows', int)
    depth = _number(context, 'wall_depth', int)
    radius = _number(context, 'wall_radius', float)
    wall_x = _centre(context, 'wall_x')
    wall_y = _centre(context, 'wall_y')
    wall_yaw = _number(context, 'wall_yaw', float)
    spares = _number(context, 'spare_bricks', int)
    supply_spacing = _number(context, 'supply_spacing', float)
    supply_style = LaunchConfiguration('supply_style').perform(context).strip().lower()
    robot_side = LaunchConfiguration('circle_robot').perform(context).strip().lower()
    opening = _number(context, 'wall_opening', int)
    step = _number(context, 'wall_step', float)
    door = _number(context, 'wall_door', int)
    mortar = LaunchConfiguration('mortar').perform(context).strip().lower() in (
        'true', '1', 'yes')
    bond = LaunchConfiguration('wall_bond').perform(context)
    shape = LaunchConfiguration('wall_shape').perform(context)
    fault_test = LaunchConfiguration('fault_test').perform(context).strip().lower()
    if fault_test not in ('', 'none', 'shift', 'drop'):
        raise RuntimeError("fault_test must be '', 'shift' or 'drop'")
    fault_slot = _number(context, 'fault_slot', int)
    supply_test = LaunchConfiguration('supply_test').perform(context).strip().lower()
    if supply_test not in ('', 'none', 'rotated'):
        raise RuntimeError("supply_test must be '' or 'rotated'")
    auto_fit = LaunchConfiguration('auto_fit').perform(context).strip().lower() in (
        'true', '1', 'yes')
    speed = route.Speed(_number(context, 'joint_speed_rpm', float),
                        _number(context, 'linear_speed', float),
                        _number(context, 'base_speed', float))
    if speed.problem():
        raise RuntimeError(speed.problem())
    auto_move = LaunchConfiguration('auto_move').perform(context).strip().lower() in (
        'true', '1', 'yes')
    try:
        start_slot = max(0, int(float(LaunchConfiguration('start_slot').perform(context))))
    except ValueError:
        start_slot = 0
    brick = LaunchConfiguration('wall_brick').perform(context).strip()
    points = LaunchConfiguration('custom_points').perform(context).strip()
    closed = layout.bool_value(LaunchConfiguration('custom_closed').perform(context))
    door_wall = _number(context, 'door_wall', int)
    doors = LaunchConfiguration('custom_doors').perform(context).strip()
    plan_text = LaunchConfiguration('custom_plan').perform(context).strip()
    rtf = _number(context, 'real_time_factor', float)
    if rtf < 0:
        raise RuntimeError('real_time_factor must be 0 (as fast as possible) or more')
    physics_step = _number(context, 'physics_step', float)
    lo, hi = models.PHYSICS_STEPS
    if not lo <= physics_step <= hi:
        raise RuntimeError(f'physics_step:={physics_step:g} must be between {lo:g} and {hi:g}')
    physics_solver = LaunchConfiguration('physics_solver').perform(context).strip().lower()
    if physics_solver not in models.PHYSICS_SOLVERS:
        raise RuntimeError(f"physics_solver:={physics_solver} must be one of "
                           f"{', '.join(models.PHYSICS_SOLVERS)}")

    try:
        inputs = dict(columns=columns, rows=rows, x=wall_x, y=wall_y, yaw_deg=wall_yaw,
                      bond=bond, shape=shape, depth=depth, radius=radius, spares=spares,
                      supply_spacing=supply_spacing, opening=opening, step=step,
                      supply_style=supply_style, robot_side=robot_side, door=door,
                      brick=brick, points=points, closed=closed, door_wall=door_wall,
                      doors=doors, plan_text=plan_text)
        if auto_fit:
            lay, moved_note = layout.fit(**inputs)
        else:
            lay, moved_note = layout.plan(**inputs), None
    except layout.LayoutError as exc:
        raise RuntimeError(f'cannot build this structure: {exc}') from None
    structure = params.from_layout(lay)

    # World with this layout's bricks, written to a temporary file.
    with open(os.path.join(pkg, 'worlds', 'site.sdf')) as f:
        world_text = models.set_physics_solver(models.set_physics_step(models.set_real_time_factor(
            models.world_sdf(f.read(), lay, supply_test, os.path.join(pkg, 'media')), rtf),
            physics_step), physics_solver)
    world_dir = tempfile.mkdtemp(prefix='brick_arm_')
    world = os.path.join(world_dir, 'site.sdf')
    with open(world, 'w') as f:
        f.write(world_text)

    controllers = os.path.join(pkg, 'config', 'controllers.yaml')
    tray = lay.supply_style == 'tray'        # version 13: the bricks ride on the robot
    with open(os.path.join(pkg, 'urdf', 'brick_arm.urdf')) as f:
        robot_description = models.robot_urdf(f.read(), controllers, lay.supply_count, tray)

    gui = LaunchConfiguration('gui')
    # Gazebo window layout: camera on the work area, sky, real-time factor shown.
    gui_config = os.path.join(pkg, 'config', 'gui.config')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'),
                             'launch', 'gz_sim.launch.py')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        # Started paused (no -r): start_physics un-pauses once the locks are off.
        launch_arguments={'gz_args': f'-v 3 --gui-config {gui_config} {world}',
                          'on_exit_shutdown': 'true'}.items(),
        condition=IfCondition(gui),
    )
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-s -v 3 {world}',
                          'on_exit_shutdown': 'true'}.items(),
        condition=UnlessCondition(gui),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'brick_arm'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=models.bridge_arguments(lay.supply_count, tray),
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    start_physics = Node(
        package='brick_arm',
        executable='start_physics',
        parameters=[{'brick_count': lay.supply_count, 'world': 'site', 'tray': tray,
                     'tray_keep': ','.join(str(n) for n in lay.tray)}],
        output='screen',
    )

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )

    jsb_spawner = spawner('joint_state_broadcaster')
    arm_spawner = spawner('arm_controller')
    gripper_spawner = spawner('gripper_controller')
    base_spawner = spawner('base_controller')

    brick_place = Node(
        package='brick_arm',
        executable='brick_place',
        parameters=[{'use_sim_time': True, 'joint_speed_rpm': speed.joint_rpm,
                     'linear_speed': speed.linear_mm_s, 'base_speed': speed.base_mm_s,
                     'auto_move': auto_move, 'mortar': mortar,
                     'start_slot': start_slot,
                     'fault_test': fault_test, 'fault_slot': fault_slot, **structure}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('run_task')),
    )

    wall_inspector = Node(
        package='brick_arm',
        executable='wall_inspector',
        parameters=[{'use_sim_time': True, **structure}],
        output='screen',
    )

    return [
        LogInfo(msg=f'{layout.describe(lay)}; brick {layout.BRICK.label()}; joints '
                    f'{speed.joint_rpm:g} rpm, gripper {speed.linear_mm_s:g} mm/s, base '
                    f'{speed.base_mm_s:g} mm/s; real_time_factor '
                    f'{rtf:g}, physics step {physics_step * 1000:g} ms, {physics_solver} '
                    f'contact solver; world: {world}'),
        LogInfo(msg='\n'.join(layout.brick_report(lay))),
        LogInfo(msg=f'NOTE - structure moved into reach: {moved_note}' if moved_note
                else 'structure built where you asked'),
        *([LogInfo(msg=f'NOTE - {lay.count} pieces: with the dantzig solver Gazebo slows '
                       f'down as the bricks pile up. For a plain wall, '
                       f'physics_solver:=pgs physics_step:=0.001 is much faster (not for '
                       f'arches: their overhangs sag with pgs)')]
          if lay.count > models.BIG_BUILD and physics_solver == 'dantzig' else []),
        *([LogInfo(msg='NOTE - supply_test:=rotated: on pallets the bricks lie packed in '
                       'lines with no room to turn, so they stay straight; add '
                       'supply_style:=grid to see turned supply bricks')]
          if supply_test == 'rotated' and lay.pallets else []),
        gazebo,
        gazebo_headless,
        robot_state_publisher,
        bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[start_physics])),
        RegisterEventHandler(OnProcessExit(
            target_action=start_physics, on_exit=[jsb_spawner, wall_inspector, brick_place])),
        RegisterEventHandler(OnProcessExit(
            target_action=jsb_spawner, on_exit=[arm_spawner, gripper_spawner, base_spawner])),
    ]


def generate_launch_description():
    def arg(name, default, description):
        return DeclareLaunchArgument(name, default_value=str(default), description=description)

    return LaunchDescription([
        arg('wall_shape', layout.DEFAULT_SHAPE,
            'What to build: straight, curve, circle, box, rectangle, arch, room or custom'),
        arg('wall_brick', layout.DEFAULT_BRICK,
            'Brick type: ' + ', '.join(layout.BRICK_TYPES) + ' or custom:LxWxH[:joint] (mm)'),
        arg('custom_points', '', "Custom shape: wall corners 'x,y; x,y; ...' in m, walls "
            "along x or y ('' = a small house)"),
        arg('custom_closed', 'true', 'Custom shape: true = closed (a house), false = open'),
        arg('door_wall', layout.DEFAULT_DOOR_WALL, 'Custom shape: the wall with the doorway '
            '(1 = from the first corner to the second)'),
        arg('custom_doors', '', "Custom shape: doorways 'wall:bricks[:centre]; ...'"),
        arg('custom_plan', '', "Custom shape: a house drawn with characters, rows joined "
            "by '/': # wall, D doorway, . nothing"),
        arg('wall_columns', 0, 'Bricks per course along the main run (0 = shape default)'),
        arg('wall_rows', 0, 'Courses high (0 = shape default: 2, arch 5, room 4)'),
        arg('wall_depth', 0, 'Rectangle or room: bricks along the short sides '
            '(0 = default: rectangle 3, room 4)'),
        arg('wall_door', layout.DEFAULT_DOOR, 'Room or custom: doorway width in bricks '
            '(room: in the side facing the robot; custom: 0 = no door)'),
        arg('wall_radius', layout.DEFAULT_RADIUS,
            'Curve: bend radius in m (+ round the robot, - away)'),
        arg('wall_x', 'auto', 'Centre x on the ground (m); auto = the shape default '
            '(a circle goes round the robot)'),
        arg('wall_y', 'auto', 'Centre y on the ground (m); auto = the shape default'),
        arg('circle_robot', layout.DEFAULT_ROBOT_SIDE, "Circle: 'inside' (the robot stands "
            "inside the ring) or 'outside' (the ring is built beside the robot)"),
        arg('wall_yaw', layout.DEFAULT_YAW_DEG, 'Direction (deg, 0 = along world x)'),
        arg('wall_bond', layout.DEFAULT_BOND, "'running' (half-brick offset) or 'stack'"),
        arg('spare_bricks', layout.DEFAULT_SPARES,
            f'Extra whole bricks ready for replacements (0-{layout.MAX_SPARES})'),
        arg('supply_style', layout.DEFAULT_SUPPLY_STYLE,
            "'pallet' (full pallets, 8 layers), 'pile' (a criss-cross heap on the ground), "
            "'grid' (one per spot on the ground) or 'tray' (custom shapes: the bricks "
            "ride on the robot)"),
        arg('supply_spacing', 0,
            'Grid style: supply bricks centre-to-centre (m; 0 = auto for the brick)'),
        arg('auto_fit', 'true', 'If the structure is out of reach where you asked, move it '
            'to the nearest place where it fits (false: stop with the reason)'),
        arg('supply_test', '', "'rotated': supply bricks turned (brick 1 by 75 deg) and "
            'shifted, to test the gripper alignment'),
        arg('wall_opening', layout.DEFAULT_OPENING, 'Arch: opening at the bottom (bricks)'),
        arg('wall_step', layout.DEFAULT_STEP, 'Arch: how far each course steps in (m)'),
        arg('fault_test', '', "'shift' or 'drop': spoil one brick to show the repair"),
        arg('fault_slot', 2, 'Which slot fault_test spoils'),
        arg('joint_speed_rpm', route.REAL_JOINT_RPM,
            f'Top arm joint speed, rpm ({route.MIN_JOINT_RPM:g}-{route.MAX_JOINT_RPM:g})'),
        arg('linear_speed', route.REAL_LINEAR_MM_S,
            f'Top gripper speed in straight lines, mm/s ({route.MIN_LINEAR_MM_S:g}-'
            f'{route.MAX_LINEAR_MM_S:g})'),
        arg('base_speed', route.REAL_BASE_MM_S,
            f'Top speed of the wheeled base, mm/s ({route.MIN_LINEAR_MM_S:g}-'
            f'{route.MAX_BASE_MM_S:g})'),
        arg('auto_move', 'false', 'true: drive the base to the next position by itself '
            '(false: ask to be moved and wait)'),
        arg('start_slot', '0', 'the brick to start from (slot number as the window shows it; '
            '0 = the robot chooses where to start)'),
        arg('real_time_factor', 0, 'Gazebo speed vs real time (0 = as fast as the computer '
            'can, 1 = real time)'),
        arg('mortar', 'true', 'Hold each brick still once it is laid and checked, like mortar '
            'setting (false: laid bricks stay loose)'),
        arg('physics_step', 0.002, 'Physics step in s (0.002 = default, half the CPU of 0.001)'),
        arg('physics_solver', 'dantzig',
            'Contact solver: dantzig (exact) or pgs (fast for big plain walls, with '
            'physics_step:=0.001)'),
        arg('run_task', 'true', 'Start the brick-laying task automatically'),
        arg('gui', 'true', 'Show the Gazebo window (false = server only)'),
        OpaqueFunction(function=_setup),
    ])
