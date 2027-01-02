"""Generate the Gazebo/ROS pieces that depend on the wall inputs.

The number of bricks is not fixed any more, so these are built at launch
time from a layout.Layout:

  * world_sdf():      site.sdf plus the environment: see-through planned
                      structure, the supply pallets (or full/half supply
                      areas on the ground), reach ring, bricks
  * robot_urdf():     brick_arm.urdf plus one DetachableJoint lock per brick
  * bridge_arguments(): /clock, and pose + attach/detach for each brick
"""


import math
import os

from brick_arm import layout as L

WORLD_PLACEHOLDER = '<!-- GENERATED_MODELS -->'
MEDIA_PLACEHOLDER = '@MEDIA@'           # site.sdf: path of the media folder
URDF_LOCK_PLACEHOLDER = '<!-- BRICK_LOCKS -->'
URDF_CONTROLLERS_PLACEHOLDER = 'CONTROLLERS_YAML_PATH'


def brick_name(n):
    return f'brick_{n}'


def brick_colour(n):
    """Slightly different clay red for each brick, so the wall looks real.
    Deterministic, so every run looks the same."""
    h = (n * 2654435761) % 1000 / 1000.0   # cheap hash in [0, 1)
    k = (n * 40503) % 1000 / 1000.0
    r = 0.58 + 0.14 * h
    g = 0.20 + 0.08 * k
    b = 0.12 + 0.05 * (1 - h)
    return r, g, b


# Each brick's pose reaches brick_place and wall_inspector this many times a
# second (simulation time). 10 Hz halves the work of reading 80 bricks' poses
# compared with 20 Hz; brick_place waits for a pose newer than its last move
# wherever it measures a brick, so none is read stale.
POSE_RATE = 10


def brick_model(name, x, y, z, yaw=0.0, length=None, colour=(0.66, 0.24, 0.14),
                textured=False):
    """A brick of the type in use (layout.set_brick): its real size, its mass
    from the clay's density (a half brick or cut piece weighs its share), the
    inertia of a solid block, and clay-on-clay friction with almost no
    bounce. textured=True gives it a clay surface (grain and pores) tinted
    by `colour`; the texture paths start with MEDIA_PLACEHOLDER."""
    length = length or L.BRICK_LENGTH
    lx, ly, lz = length, L.BRICK_WIDTH, L.BRICK_HEIGHT
    mu = L.BRICK_FRICTION
    m = L.BRICK_MASS * length / L.BRICK_LENGTH
    ixx = m / 12 * (ly ** 2 + lz ** 2)
    iyy = m / 12 * (lx ** 2 + lz ** 2)
    izz = m / 12 * (lx ** 2 + ly ** 2)
    size = f'{lx:.4f} {ly:.4f} {lz:.4f}'
    return f'''
    <model name="{name}">
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>
      <link name="link">
        <inertial>
          <mass>{m:.6f}</mass>
          <inertia>
            <ixx>{ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{iyy:.6f}</iyy><iyz>0</iyz><izz>{izz:.6f}</izz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>{size}</size></box></geometry>
          <surface>
            <friction>
              <ode><mu>{mu}</mu><mu2>{mu}</mu2></ode>
              <torsional><coefficient>{mu}</coefficient></torsional>
            </friction>
            <bounce><restitution_coefficient>0.02</restitution_coefficient></bounce>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material>
            <ambient>{colour[0] * .85:.3f} {colour[1] * .85:.3f} {colour[2] * .85:.3f} 1</ambient>
            <diffuse>{colour[0]:.3f} {colour[1]:.3f} {colour[2]:.3f} 1</diffuse>
            <specular>0.04 0.04 0.04 1</specular>{_clay(textured)}
          </material>
        </visual>
      </link>
      <!-- Publishes this brick's world pose on /model/{name}/pose -->
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_model_pose>true</publish_model_pose>
        <publish_link_pose>false</publish_link_pose>
        <publish_collision_pose>false</publish_collision_pose>
        <publish_visual_pose>false</publish_visual_pose>
        <publish_nested_model_pose>false</publish_nested_model_pose>
        <use_pose_vector_msg>false</use_pose_vector_msg>
        <update_frequency>{POSE_RATE}</update_frequency>
      </plugin>
    </model>'''


def brick_pose_topic(n):
    return f'/model/{brick_name(n)}/pose'


def hold_topic(n):
    """Publish here to fix brick n where it lies (waiting supply, or mortar)."""
    return f'/{brick_name(n)}/hold'


def free_topic(n):
    """Publish here to let brick n go (just before the arm picks it)."""
    return f'/{brick_name(n)}/free'


def anchor_model(count, skip=()):
    """A static anchor with one detachable joint per brick. Gazebo makes the
    joints when it loads the world, so every supply brick starts held still
    where it lies: a waiting brick costs the physics almost nothing (a
    finished 51-brick wall ran 67 times faster held than loose, a full
    pallet of 96 bricks 2 to 3.5 times faster). brick_place frees a brick just
    before picking it, and with mortar on holds each laid brick again once
    the inspector has passed it, like mortar setting.

    Version 13: the bricks in `skip` (those that start on the robot's tray)
    get no anchor joint: they are held by their tray lock from the start. A
    brick held by the anchor and locked to the robot at the same time joins
    the robot to a fixed point (Gazebo welds them together), and the arm
    then cannot move or the physics crawls."""
    skip = set(skip)
    plugins = ''.join(f'''
      <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
        <parent_link>link</parent_link>
        <child_model>{brick_name(n)}</child_model>
        <child_link>link</child_link>
        <attach_topic>{hold_topic(n)}</attach_topic>
        <detach_topic>{free_topic(n)}</detach_topic>
        <suppress_child_warning>true</suppress_child_warning>
      </plugin>''' for n in range(1, count + 1) if n not in skip)
    return f'''
    <!-- Holds every waiting brick still until the arm takes it (models.anchor_model) -->
    <model name="supply_anchor">
      <static>true</static>
      <pose>0 0 -0.5 0 0 0</pose>
      <link name="link"/>{plugins}
    </model>'''


def stock_model(stock, textured=False):
    """The bricks delivered but not used by this build (under the bricks in
    use on a full pallet, or the lower part of the heap), as one fixed model:
    they look and collide like bricks but cost the physics nothing."""
    if not stock:
        return ''
    body = []
    for i, (x, y, z, yaw, length) in enumerate(stock):
        size = f'{length:.4f} {L.BRICK_WIDTH:.4f} {L.BRICK_HEIGHT:.4f}'
        pose = f'<pose>{x:.4f} {y:.4f} {z - L.PALLET_SPAWN_GAP:.4f} 0 0 {yaw:.5f}</pose>'
        r, g, b = brick_colour(1000 + i)
        body.append(f'''
        <collision name="c{i}">{pose}<geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="v{i}">{pose}<geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{r * .85:.3f} {g * .85:.3f} {b * .85:.3f} 1</ambient>
            <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
            <specular>0.04 0.04 0.04 1</specular>{_clay(textured)}</material>
        </visual>''')
    return f'''
    <!-- {len(stock)} bricks of stock: delivered, not used by this build -->
    <model name="stock_bricks">
      <static>true</static>
      <link name="link">{''.join(body)}
      </link>
    </model>'''


def marker_model(name, x, y, yaw, size_x, size_y, rgb):
    """Flat, visual-only rectangle on the ground (no collision)."""
    r, g, b = rgb
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} 0.001 0 0 {yaw:.6f}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{size_x:.4f} {size_y:.4f} 0.002</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
      </link>
    </model>'''


ZONE_COLOURS = {'full': (0.20, 0.40, 0.75), 'half': (0.90, 0.55, 0.10)}
GHOST_RGBA = (0.35, 0.75, 1.0, 0.40)       # light blue glass: the planned structure
GHOST_GROW = 0.004                         # ghost 2 mm bigger all round than a brick
GHOST_FLAG = 0x2      # version 11: the ghost's visibility flag; the wrist camera's mask leaves
#                       it out (a real camera would not see a plan, so it must not here)
CAMERA_MASK = 0xFFFFFFFF & ~GHOST_FLAG


def _box_visual(name, x, y, z, yaw, sx, sy, sz, rgb, alpha=1.0, flags=None):
    r, g, b = rgb
    transparent = alpha < 1.0
    flag = '' if flags is None else f'\n          <visibility_flags>{flags}</visibility_flags>'
    return f'''
        <visual name="{name}">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>{flag}
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <cast_shadows>{'false' if transparent else 'true'}</cast_shadows>
          <transparency>{1 - alpha:.2f}</transparency>
          <material>
            <ambient>{r:.3f} {g:.3f} {b:.3f} {alpha:.2f}</ambient>
            <diffuse>{r:.3f} {g:.3f} {b:.3f} {alpha:.2f}</diffuse>
          </material>
        </visual>'''


def _static_model(name, visuals):
    """A static, visual-only model (nothing can bump into it)."""
    return f'''
    <model name="{name}">
      <static>true</static>
      <link name="link">{''.join(visuals)}
      </link>
    </model>'''


def ghost_wall_model(lay):
    """The planned structure as see-through bricks, so you can see where
    every piece will go before the arm lays it."""
    r, g, b, a = GHOST_RGBA
    return _static_model('wall_plan_ghost', [
        _box_visual(f'slot_{i + 1}', s.x, s.y, s.z, s.yaw, s.length + GHOST_GROW,
                    L.BRICK_WIDTH + GHOST_GROW, L.BRICK_HEIGHT + GHOST_GROW, (r, g, b), a,
                    GHOST_FLAG)
        for i, s in enumerate(lay.slots)])


def zone_models(lay):
    """One coloured pad per supply area with a darker square under every grid
    cell: blue for full bricks, orange for half bricks and cut pieces."""
    out = []
    counts = {}
    for z in lay.zones:
        counts[z.name] = counts.get(z.name, 0) + 1
        rgb = ZONE_COLOURS[z.name]
        xs = [c[0] for c in z.cells]
        ys = [c[1] for c in z.cells]
        pad = (lay.supply_spacing - L.BRICK_WIDTH) / 2
        vis = [_box_visual('pad', (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, 0.001,
                           0.0, max(xs) - min(xs) + L.BRICK_LENGTH + 2 * pad,
                           max(ys) - min(ys) + L.BRICK_WIDTH + 2 * pad, 0.002, rgb, 0.55)]
        dark = tuple(c * 0.55 for c in rgb)
        for i, (x, y) in enumerate(z.cells):
            vis.append(_box_visual(f'cell_{i + 1}', x, y, 0.0025, 0.0, L.BRICK_LENGTH + 0.03,
                                   L.BRICK_WIDTH + 0.03, 0.002, dark, 0.9))
        out.append(_static_model(f'supply_{z.name}_area_{counts[z.name]}', vis))
    return out


PALLET_WOOD = (0.74, 0.58, 0.40)


def pallet_model(name, pallet, textured=False):
    """A wooden pallet (static, solid) for one stack of supply bricks: three
    runners under a deck of boards, top at layout.PALLET_HEIGHT."""
    length, width, top = L.PALLET_LENGTH, L.PALLET_WIDTH, L.PALLET_HEIGHT
    r, g, b = PALLET_WOOD
    tex = (f'<pbr><metal><albedo_map>{MEDIA_PLACEHOLDER}/textures/wood.png</albedo_map>'
           f'<roughness>0.9</roughness><metalness>0</metalness></metal></pbr>'
           if textured else '')
    mat = (f'<material><ambient>{r * .9:.3f} {g * .9:.3f} {b * .9:.3f} 1</ambient>'
           f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
           f'<specular>0.02 0.02 0.02 1</specular>{tex}</material>')

    def board(vname, x, y, z, sx, sy, sz):
        return (f'\n        <visual name="{vname}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>'
                f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
                f'{mat}</visual>')
    deck = 0.025
    runner = top - 2 * deck
    parts = []
    for i, v in enumerate((-1, 0, 1)):
        y = v * (width / 2 - 0.045)
        parts.append(board(f'bottom_{i}', 0, y, deck / 2, length, 0.09, deck))
        parts.append(board(f'runner_{i}', 0, y, deck + runner / 2, length, 0.08, runner))
    boards = 7
    for i in range(boards):
        x = (i - (boards - 1) / 2) * (length - 0.09) / (boards - 1)
        parts.append(board(f'deck_{i}', x, 0, top - deck / 2, 0.09, width, deck))
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{pallet.x:.4f} {pallet.y:.4f} 0 0 0 {pallet.yaw:.6f}</pose>
      <link name="link">
        <collision name="collision">
          <pose>0 0 {top / 2:.4f} 0 0 0</pose>
          <geometry><box><size>{length:.4f} {width:.4f} {top:.4f}</size></box></geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>{''.join(parts)}
      </link>
    </model>'''


def pallet_models(lay, textured=False):
    """One pallet model per pallet in the layout."""
    return [pallet_model(f'supply_pallet_{i}', p, textured)
            for i, p in enumerate(lay.pallets, start=1)]


def workspace_ring(lay, segments=48, centre=(0.0, 0.0), name='workspace_reach_ring',
                   rgb=(0.2, 0.7, 0.3)):
    """Thin ring on the ground at the arm's reach for supply bricks, round
    the base standing at `centre`."""
    reach = L.reach_radius(lay.travel_z)
    vis = []
    seg = 2 * math.pi * reach / segments * 0.6
    cx, cy = centre
    for i in range(segments):
        t = 2 * math.pi * i / segments
        vis.append(_box_visual(f'seg_{i}', cx + reach * math.cos(t), cy + reach * math.sin(t),
                               0.001, t + math.pi / 2, seg, 0.015, 0.002, rgb, 0.8))
    return _static_model(name, vis)


STATION_RGB = (0.95, 0.55, 0.10)    # orange: where the robot is to be moved to


def station_models(lay):
    """For a structure built from more than one robot position: an orange
    square pad where the base is to stand for each later position, a dashed
    orange line along the way there, and the arm's reach from there."""
    if len(lay.stations) < 2:
        return []
    out = []
    here = lay.stations[0]
    for k, (x, y) in enumerate(lay.stations):
        if k == 0:
            continue
        vis = []
        d = 0.70
        for i, (dx, dy, sx, sy) in enumerate(((0, d / 2, d, 0.03), (0, -d / 2, d, 0.03),
                                             (d / 2, 0, 0.03, d), (-d / 2, 0, 0.03, d))):
            vis.append(_box_visual(f'edge_{i}', x + dx, y + dy, 0.0015, 0.0, sx, sy, 0.003,
                                   STATION_RGB, 0.9))
        # a number of short bars in the middle: the position's number
        for i in range(k + 1):
            vis.append(_box_visual(f'count_{i}', x - 0.06 * k / 2 + 0.06 * i, y, 0.0015, 0.0,
                                   0.025, 0.14, 0.003, STATION_RGB, 0.9))
        pts = [here] + list(lay.station_paths[k])
        n = 0
        for a, b2 in zip(pts, pts[1:]):
            length = math.dist(a, b2)
            heading = math.atan2(b2[1] - a[1], b2[0] - a[0])
            dashes = int(length / 0.2)
            for j in range(dashes):
                u = (j + 0.5) * length / max(dashes, 1)
                vis.append(_box_visual(f'dash_{n}', a[0] + u * math.cos(heading),
                                       a[1] + u * math.sin(heading), 0.0012, heading, 0.1,
                                       0.02, 0.002, STATION_RGB, 0.7))
                n += 1
        out.append(_static_model(f'robot_position_{k + 1}', vis))
        out.append(workspace_ring(lay, centre=(x, y), name=f'robot_position_{k + 1}_reach',
                                  rgb=STATION_RGB))
        here = (x, y)
    return out


TEST_TURNS = (75, -60, 30, 90, -45, 15, -80, 60, -20, 45, -75, 5)   # deg


def disturbed_supply(lay):
    """Supply poses for the 'rotated' supply test: brick n is turned by
    TEST_TURNS (brick 1 by 75 deg) and shifted up to 15 mm, as if the bricks
    had been put down by hand. A turn or shift that would make a brick touch
    a neighbour, or leave no room for the open fingers, is made smaller.
    Returns [(x, y, yaw)] in brick order."""
    from brick_arm.inspection import pick_hazard
    out = []
    lengths = {n: lay.piece_length(n) for n in range(1, lay.supply_count + 1)}
    z = {n: lay.supply_height(n) for n in lengths}
    for n, (x, y) in enumerate(lay.supply, start=1):
        h = (n * 2654435761) % 1000 / 1000.0
        k = (n * 40503) % 1000 / 1000.0
        base = lay.supply_heading(n)
        turn = math.radians(TEST_TURNS[(n - 1) % len(TEST_TURNS)])
        dx, dy = (h - 0.5) * 0.03, (k - 0.5) * 0.03
        for scale in (1.0, 0.5, 0.25, 0.0):
            pose = (x + dx * scale, y + dy * scale, base + turn * scale)
            poses = {m: (p[0], p[1], z[m], p[2], 1.0)
                     for m, p in enumerate(out + [pose], start=1)}
            for m, (u, v) in enumerate(lay.supply[n:], start=n + 1):
                poses[m] = (u, v, z[m], lay.supply_heading(m), 1.0)
            body = L.rect_corners(pose[0], pose[1], pose[2], lengths[n], L.BRICK_WIDTH, 0.01)
            touching = any(L.rects_overlap(body, L.rect_corners(
                p[0], p[1], p[3], lengths[m], L.BRICK_WIDTH, 0.01))
                for m, p in poses.items() if m != n and abs(p[2] - z[n]) < 0.03)
            if not touching and all(pick_hazard(m, poses, lengths) is None for m in poses):
                break
        out.append(pose)
    return out


def _clay(textured):
    if not textured:
        return ''
    tex = f'{MEDIA_PLACEHOLDER}/textures'
    return (f'\n            <pbr><metal><albedo_map>{tex}/brick.png</albedo_map>'
            f'<normal_map>{tex}/brick_normal.png</normal_map>'
            f'<roughness>0.95</roughness><metalness>0</metalness></metal></pbr>')


def world_sdf(base_world, lay, supply_test='', media_dir=None):
    """site.sdf text with the environment for this layout: the see-through
    planned structure, its footprint, the full and half supply areas with
    their bricks in rows and columns, and the arm's reach on the ground.
    media_dir: the folder with textures/ and meshes/ (the installed
    share/brick_arm/media); with it the bricks get a clay texture and the
    site's MEDIA_PLACEHOLDER paths point there. Without it the result keeps
    the placeholder (the scenery then shows plain colours)."""
    if WORLD_PLACEHOLDER not in base_world:
        raise ValueError(f'site.sdf is missing {WORLD_PLACEHOLDER}')
    parts = [workspace_ring(lay)] + station_models(lay)
    parts += zone_models(lay)
    parts += pallet_models(lay, textured=media_dir is not None)
    # Yellow outline of the structure: one marker under each bottom piece.
    for i, s in enumerate((s for s in lay.slots if s.course == 0), start=1):
        parts.append(marker_model(
            f'wall_footprint_marker_{i}', s.x, s.y, s.yaw,
            s.length + 0.02, L.BRICK_WIDTH + 0.04, (0.8, 0.75, 0.25)))
    parts.append(ghost_wall_model(lay))
    if supply_test == 'rotated':
        poses = disturbed_supply(lay)
    elif supply_test in ('', 'none', None):
        poses = [(x, y, lay.supply_heading(n)) for n, (x, y) in enumerate(lay.supply, 1)]
    else:
        raise ValueError("supply_test must be '' or 'rotated'")
    for n, (x, y, yaw) in enumerate(poses, start=1):
        parts.append(brick_model(brick_name(n), x, y, lay.supply_height(n), yaw=yaw,
                                 length=lay.piece_length(n), colour=brick_colour(n),
                                 textured=media_dir is not None))
    parts.append(stock_model(lay.stock, textured=media_dir is not None))
    parts.append(anchor_model(lay.supply_count, lay.tray))   # after the bricks it holds
    text = base_world.replace(WORLD_PLACEHOLDER, ''.join(parts))
    if media_dir is not None:
        text = text.replace(MEDIA_PLACEHOLDER, os.path.abspath(media_dir))
    return text


def set_real_time_factor(world_text, factor):
    """Set how fast Gazebo may run: 1.0 = real time, 2.0 = twice real time,
    0 = as fast as the computer can."""
    import re
    if factor < 0:
        raise ValueError('real_time_factor must be 0 or more')
    pattern = r'<real_time_factor>[^<]*</real_time_factor>'
    if not re.search(pattern, world_text):
        raise ValueError('site.sdf has no <real_time_factor>')
    return re.sub(pattern, f'<real_time_factor>{factor:g}</real_time_factor>', world_text)


PHYSICS_STEPS = (0.0005, 0.004)          # allowed physics step range, seconds
PHYSICS_SOLVERS = ('dantzig', 'pgs')     # DART contact solvers; dantzig is the default
BIG_BUILD = 40                           # pieces: above this, suggest pgs for a plain wall


def set_physics_solver(world_text, solver):
    """Choose DART's contact solver.
    'dantzig' (the default) is exact: every shape was built with it, but it
    slows down sharply as bricks pile up (a finished 51-brick wall ran at
    0.007 x real time, and a build of it nearly stopped at the 45th brick).
    'pgs' stays fast with many bricks (the same wall at about 0.9 x real
    time). With physics_step 0.001 it built an 8 x 6 wall (51/51, worst
    0.5 mm), but it let an arch's overhanging courses sag 10-20 mm, so it is
    for big plain walls only."""
    import re
    if solver not in PHYSICS_SOLVERS:
        raise ValueError(f"physics_solver must be one of {', '.join(PHYSICS_SOLVERS)}")
    pattern = r'<solver_type>[^<]*</solver_type>'
    if not re.search(pattern, world_text):
        raise ValueError('site.sdf has no <solver_type>')
    return re.sub(pattern, f'<solver_type>{solver}</solver_type>', world_text)


def set_physics_step(world_text, step):
    """Set Gazebo's physics step. 0.002 s (the default) needs about half the
    CPU of 0.001 s and lays bricks just as accurately with the dantzig solver.
    With the pgs solver use 0.001 s: at 0.002 s the lower bricks of an 8 x 6
    wall crept up to 12 mm while the upper courses were laid."""
    import re
    lo, hi = PHYSICS_STEPS
    if not lo <= step <= hi:
        raise ValueError(f'physics_step must be between {lo:g} and {hi:g} s')
    pattern = r'<max_step_size>[^<]*</max_step_size>'
    if not re.search(pattern, world_text):
        raise ValueError('site.sdf has no <max_step_size>')
    return re.sub(pattern, f'<max_step_size>{step:g}</max_step_size>', world_text)


def brick_lock_plugins(count):
    blocks = []
    for n in range(1, count + 1):
        name = brick_name(n)
        blocks.append(f'''
  <gazebo>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>gripper_hand</parent_link>
      <child_model>{name}</child_model>
      <child_link>link</child_link>
      <attach_topic>/{name}/attach</attach_topic>
      <detach_topic>/{name}/detach</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>''')
    return ''.join(blocks)


def tray_attach_topic(n):
    """Version 13: publish here to fix brick n to the robot's tray (it then
    rides with the robot)."""
    return f'/{brick_name(n)}/tray_attach'


def tray_detach_topic(n):
    return f'/{brick_name(n)}/tray_detach'


def tray_lock_plugins(count):
    """Version 13: one lock per brick between the chassis (the tray is part
    of it) and the brick. Like every DetachableJoint it is made when the
    robot appears; start_physics releases it, and brick_place locks only
    the bricks that lie on the tray."""
    blocks = []
    for n in range(1, count + 1):
        name = brick_name(n)
        blocks.append(f'''
  <gazebo>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>chassis</parent_link>
      <child_model>{name}</child_model>
      <child_link>link</child_link>
      <attach_topic>{tray_attach_topic(n)}</attach_topic>
      <detach_topic>{tray_detach_topic(n)}</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>''')
    return ''.join(blocks)


def robot_urdf(base_urdf, controllers_path, count, tray=False):
    """brick_arm.urdf text with the controllers path and one lock per brick
    (two with tray=True: the gripper's and the tray's)."""
    for token in (URDF_LOCK_PLACEHOLDER, URDF_CONTROLLERS_PLACEHOLDER):
        if token not in base_urdf:
            raise ValueError(f'brick_arm.urdf is missing {token}')
    locks = brick_lock_plugins(count) + (tray_lock_plugins(count) if tray else '')
    return (base_urdf
            .replace(URDF_CONTROLLERS_PLACEHOLDER, controllers_path)
            .replace(URDF_LOCK_PLACEHOLDER, locks))


def bridge_arguments(count, tray=False):
    args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for n in range(1, count + 1):
        # Each brick's real pose, so brick_place can pick it where it really
        # is and check where it was laid. (The combined /world/<w>/pose/info
        # topic loses the model names when bridged, so it can't be used.)
        args.append(f'{brick_pose_topic(n)}@geometry_msgs/msg/PoseStamped[gz.msgs.Pose')
        args.append(f'/{brick_name(n)}/attach@std_msgs/msg/Empty]gz.msgs.Empty')
        args.append(f'/{brick_name(n)}/detach@std_msgs/msg/Empty]gz.msgs.Empty')
        args.append(f'{hold_topic(n)}@std_msgs/msg/Empty]gz.msgs.Empty')
        args.append(f'{free_topic(n)}@std_msgs/msg/Empty]gz.msgs.Empty')
        if tray:
            args.append(f'{tray_attach_topic(n)}@std_msgs/msg/Empty]gz.msgs.Empty')
            args.append(f'{tray_detach_topic(n)}@std_msgs/msg/Empty]gz.msgs.Empty')
    return args
