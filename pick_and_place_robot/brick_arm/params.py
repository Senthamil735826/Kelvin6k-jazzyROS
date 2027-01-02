"""The structure inputs as ROS parameters, shared by brick_place and
wall_inspector so both nodes always plan the same structure."""

import math

from rcl_interfaces.msg import ParameterDescriptor

from brick_arm import layout

# Parameter name -> default. wall_columns 0 = the shape's default.
DEFAULTS = {
    'wall_shape': layout.DEFAULT_SHAPE,
    'wall_columns': 0,
    'wall_rows': 0,                      # 0 = the shape's default
    'wall_depth': 0,
    'wall_radius': layout.DEFAULT_RADIUS,
    'wall_x': 'auto',                    # auto = the shape's default centre
    'wall_y': 'auto',
    'wall_yaw': layout.DEFAULT_YAW_DEG,
    'wall_bond': layout.DEFAULT_BOND,
    'spare_bricks': layout.DEFAULT_SPARES,
    'supply_spacing': 0.0,               # 0 = auto for the brick (grid style)
    'supply_style': layout.DEFAULT_SUPPLY_STYLE,
    'circle_robot': layout.DEFAULT_ROBOT_SIDE,  # circle: robot 'inside' or 'outside' it
    'wall_opening': layout.DEFAULT_OPENING,
    'wall_step': layout.DEFAULT_STEP,
    'wall_door': layout.DEFAULT_DOOR,     # room / custom: doorway width in bricks
    'wall_brick': layout.DEFAULT_BRICK,   # brick type (layout.BRICK_TYPES or custom:LxWxH)
    'custom_points': '',                  # custom: wall corners 'x,y; x,y; ...' ('' = house)
    'custom_closed': True,                # custom: the last corner joins the first
    'door_wall': layout.DEFAULT_DOOR_WALL,  # custom: which wall has the doorway
    'custom_doors': '',                   # custom: every doorway 'wall:bricks[:centre]; ...'
    'custom_plan': '',                    # custom: a house drawn with characters, rows '/'
}


def from_layout(lay):
    """Parameter values that make plan_from_node() return this layout."""
    return {
        'wall_shape': lay.shape,
        'wall_columns': lay.columns,
        'wall_rows': lay.rows,
        'wall_depth': lay.depth,
        'wall_radius': lay.radius if lay.shape == 'curve' else layout.DEFAULT_RADIUS,
        'wall_x': lay.wall_x,
        'wall_y': lay.wall_y,
        'wall_yaw': math.degrees(lay.wall_yaw),
        'wall_bond': lay.bond,
        'spare_bricks': lay.spares,
        'supply_spacing': lay.supply_spacing,
        'supply_style': lay.supply_style,
        'circle_robot': lay.robot_side,
        'wall_opening': lay.opening if lay.shape == 'arch' else layout.DEFAULT_OPENING,
        'wall_step': lay.step if lay.shape == 'arch' else layout.DEFAULT_STEP,
        'wall_door': lay.door if lay.shape in ('room', 'custom') else layout.DEFAULT_DOOR,
        'wall_brick': lay.brick or layout.BRICK.key,
        'custom_points': layout.points_text(lay.points) if lay.points else '',
        'custom_closed': bool(lay.closed),
        'door_wall': lay.door_wall or layout.DEFAULT_DOOR_WALL,
        'custom_doors': layout.doors_text(lay.doors) if lay.doors else '',
        'custom_plan': '',                # the points and doors above already say it all
    }


def plan_from_node(node):
    """Declare the structure parameters on `node` and plan the structure.
    Raises layout.LayoutError with a readable reason."""
    any_type = ParameterDescriptor(dynamic_typing=True)  # accept 1 or 1.0
    v = {name: node.declare_parameter(name, default, any_type).value
         for name, default in DEFAULTS.items()}
    return layout.plan(int(v['wall_columns']) or None, int(v['wall_rows']) or None,
                       layout.centre_value(v['wall_x']), layout.centre_value(v['wall_y']),
                       float(v['wall_yaw']),
                       str(v['wall_bond']), str(v['wall_shape']), int(v['wall_depth']),
                       float(v['wall_radius']), int(v['spare_bricks']),
                       supply_spacing=float(v['supply_spacing']),
                       opening=int(v['wall_opening']), step=float(v['wall_step']),
                       supply_style=str(v['supply_style']),
                       robot_side=str(v['circle_robot']), door=int(v['wall_door']),
                       brick=str(v['wall_brick']), points=str(v['custom_points']),
                       closed=layout.bool_value(v['custom_closed']),
                       door_wall=int(v['door_wall']), doors=str(v['custom_doors']),
                       plan_text=str(v['custom_plan']))
