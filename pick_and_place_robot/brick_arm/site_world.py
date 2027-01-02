"""The building site around the arm, as Gazebo SDF.

site_sdf() returns the text of worlds/site.sdf: 80 x 80 m of textured
ground, a fenced 30 x 30 m site, a concrete work slab under the arm, a low
safety barrier, pallets of bricks, a mortar station, a site cabin, a brick
house going up with its scaffold, the site road with a van, a skip, a timber
stack, cement bags, a water tank, a wheelbarrow, a portable toilet, a site
board and trees.
All scenery is static and stays more than 2.9 m from the base, a metre
beyond the arm's 1.9 m reach. Texture and mesh paths start with @MEDIA@, which
sim.launch.py replaces with the installed media folder.

Regenerate the file after editing this module (from src/brick_arm):
    ros2 run brick_arm make_site_world worlds/site.sdf
"""
import math
import sys

M = '@MEDIA@'          # replaced with the installed media folder at launch


def mat(rgb, spec=0.05, tex=None, normal=None, rough=0.85, metal=0.0, alpha=None):
    r, g, b = rgb
    pbr = ''
    if tex or normal or metal or rough != 0.85:
        pbr = '<pbr><metal>'
        if tex:
            pbr += f'<albedo_map>{M}/textures/{tex}.png</albedo_map>'
        if normal:
            pbr += f'<normal_map>{M}/textures/{normal}.png</normal_map>'
        pbr += f'<roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr>'
    tr = '' if alpha is None else f'<transparency>{1 - alpha}</transparency>'
    return (f'<material><ambient>{r * .9:.3f} {g * .9:.3f} {b * .9:.3f} 1</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>{spec} {spec} {spec} 1</specular>{pbr}</material>{tr}')


def vis(name, geom, pose, material, collide=False, shadows=True):
    x, y, z, ro, pi, ya = pose
    p = f'<pose>{x:.3f} {y:.3f} {z:.3f} {ro:.4f} {pi:.4f} {ya:.4f}</pose>'
    out = (f'\n        <visual name="{name}">{p}<geometry>{geom}</geometry>{material}'
           + ('' if shadows else '<cast_shadows>false</cast_shadows>') + '</visual>')
    if collide:
        out += f'\n        <collision name="{name}_c">{p}<geometry>{geom}</geometry></collision>'
    return out


def box(sx, sy, sz):
    return f'<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>'


def cyl(r, length):
    return f'<cylinder><radius>{r:.3f}</radius><length>{length:.3f}</length></cylinder>'


def sph(r):
    return f'<sphere><radius>{r:.3f}</radius></sphere>'


GRAVEL_Z = -0.015      # the gravel lies 1.5 cm below the slab (no z-fighting)


def model(name, pose, body, comment):
    x, y, z, yaw = pose
    if name not in ('work_slab', 'safety_barrier'):
        z += GRAVEL_Z      # scenery off the slab stands on the gravel
    return (f'\n    <!-- {comment} -->\n    <model name="{name}"><static>true</static>'
            f'<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{body}\n    </link></model>\n')


YELLOW = (0.93, 0.70, 0.05)
BARRIER = 4.4           # m: the safety barrier round the work cell (stations.WORK_CELL)
BLACK = (0.08, 0.08, 0.08)
GALV = (0.62, 0.64, 0.66)
ORANGE = (0.95, 0.42, 0.06)


BRICKWORK = ((0.86, 0.52, 0.40), 0.05, 'brick_stack')   # laid brick walls
TIMBER = (0.78, 0.62, 0.42)
ASPHALT = (0.22, 0.22, 0.23)
BLUE = (0.10, 0.30, 0.65)
WHITE = (0.93, 0.93, 0.91)


def _wall(name, x0, y0, yaw, length, height, steps=0, gaps=(), t=0.22, base=0.0):
    """A brick wall from (x0, y0) along yaw, `height` high; with steps > 0
    it is still going up: the last `steps` courses rack back (a half brick a
    course) like real brickwork left for the next day. gaps = [(start, end,
    sill)]: door (sill 0) and window openings along the wall, each with a
    concrete lintel over it. The wall stands on z = base. Returns visuals
    (+ a collision for its first piece)."""
    out = ''
    c, s_ = math.cos(yaw), math.sin(yaw)
    course = 0.075
    pieces = [(0.0, length, 0.0, height - steps * course)]
    for k in range(steps):                      # racking back, one course at a time
        inset = (k + 1) * 0.11
        pieces.append((inset, length - inset, height - (steps - k) * course,
                       height - (steps - k - 1) * course))
    segs = []
    for a0, a1, z0, z1 in pieces:
        cuts = sorted(g for g in gaps if g[0] < a1 and g[1] > a0)
        start = a0
        for g0, g1, sill in cuts:
            top = min(z1, sill + (2.0 if sill == 0 else 1.1))
            if g0 > start:
                segs.append((start, g0, z0, z1))
            if sill > z0:
                segs.append((g0, g1, z0, min(sill, z1)))
            if top < z1:
                segs.append((g0, g1, max(top, z0), z1))
            start = g1
        if start < a1:
            segs.append((start, a1, z0, z1))
    for i, (a0, a1, z0, z1) in enumerate(segs):
        if a1 - a0 < 0.05 or z1 - z0 < 0.01:
            continue
        m = (a0 + a1) / 2
        out += vis(f'{name}_{i}', box(a1 - a0, t, z1 - z0),
                   (x0 + c * m, y0 + s_ * m, base + (z0 + z1) / 2, 0, 0, yaw), mat(*BRICKWORK),
                   collide=(i == 0))
    for j, (g0, g1, sill) in enumerate(gaps):
        top = sill + (2.0 if sill == 0 else 1.1)
        if top + 0.15 <= height - steps * course:
            m = (g0 + g1) / 2
            out += vis(f'{name}_lintel_{j}', box(g1 - g0 + 0.3, t + 0.01, 0.15),
                       (x0 + c * m, y0 + s_ * m, base + top + 0.075, 0, 0, yaw),
                       mat((0.72, 0.72, 0.70), 0.05, 'concrete'))
    return out


def _house():
    """A small brick house going up: footings, walls at different heights
    (one still racked back), door and window openings with lintels, and a
    scaffold with boards, guard rails and a ladder along the front."""
    w, d = 7.0, 5.0
    body = vis('footing', box(w + 0.6, d + 0.6, 0.25), (0, 0, 0.11, 0, 0, 0),
               mat((0.70, 0.70, 0.68), 0.05, 'concrete', 'concrete_normal', 0.9))
    body += vis('floor_slab', box(w - 0.4, d - 0.4, 0.05), (0, 0, 0.24, 0, 0, 0),
                mat((0.62, 0.62, 0.60), 0.05, 'concrete'))
    z = 0.235                                   # top of the footing
    hx, hy = w / 2 - 0.11, d / 2 - 0.11
    walls = [
        ('front', -hx, -hy, 0.0, w - 0.22, 1.65, 4, ((1.2, 2.1, 0.0), (3.4, 4.8, 0.9))),
        ('left', -hx, hy, -math.pi / 2, d - 0.22, 2.4, 0, ((1.4, 2.6, 0.9),)),
        ('back', hx, hy, math.pi, w - 0.22, 2.4, 0, ((1.5, 2.7, 0.9), (4.3, 5.5, 0.9))),
        ('right', hx, -hy, math.pi / 2, d - 0.22, 1.2, 6, ()),
    ]
    for name, x0, y0, yaw, length, height, steps, gaps in walls:
        body += _wall(name, x0, y0, yaw, length, height, steps, gaps, base=z)
    # Scaffold along the front: standards, ledgers, boards, guard rails, ladder.
    sy = -d / 2 - 0.85
    xs = [-w / 2 + 0.2 + i * (w - 0.4) / 4 for i in range(5)]
    for i, sx in enumerate(xs):
        for j, dy in enumerate((0.0, 0.75)):
            body += vis(f'std_{i}_{j}', cyl(0.024, 3.4), (sx, sy + dy, z + 1.7, 0, 0, 0),
                        mat(GALV, 0.5, rough=0.4, metal=0.8))
            body += vis(f'base_{i}_{j}', box(0.15, 0.15, 0.02), (sx, sy + dy, 0.01, 0, 0, 0),
                        mat(TIMBER, 0.02, 'wood'))
    for k, hz in enumerate((1.0, 2.0, 3.0)):
        for j, dy in enumerate((0.0, 0.75)):
            body += vis(f'ledger_{k}_{j}', cyl(0.024, w - 0.3),
                        (0, sy + dy, z + hz, 0, math.pi / 2, 0),
                        mat(GALV, 0.5, rough=0.4, metal=0.8))
        if k < 2:
            for b_ in range(3):
                body += vis(f'board_{k}_{b_}', box(w - 0.3, 0.22, 0.04),
                            (0, sy + 0.14 + b_ * 0.235, z + hz + 0.045, 0, 0, 0),
                            mat(TIMBER, 0.02, 'wood'))
    body += vis('guard_rail', cyl(0.024, w - 0.3), (0, sy, z + 2.95, 0, math.pi / 2, 0),
                mat(YELLOW, 0.3, rough=0.5))
    body += vis('toe_board', box(w - 0.3, 0.03, 0.15), (0, sy, z + 2.12, 0, 0, 0),
                mat(TIMBER, 0.02, 'wood'))
    for k in range(4):                          # braces
        body += vis(f'brace_{k}', cyl(0.02, 2.3), (xs[k] + 0.85, sy, z + 1.5, 0, 0.75, 0),
                    mat(GALV, 0.5, rough=0.4, metal=0.8))
    lx = w / 2 + 0.25
    for j, dy in enumerate((-0.22, 0.22)):      # ladder up to the first lift
        body += vis(f'ladder_side_{j}', box(0.06, 0.04, 2.6),
                    (lx + 0.35, sy + 0.37 + dy, z + 1.25, 0, -0.25, 0),
                    mat((0.75, 0.75, 0.72), 0.4, rough=0.4, metal=0.6))
    for r in range(8):
        body += vis(f'ladder_rung_{r}', cyl(0.015, 0.44),
                    (lx + 0.66 - r * 0.075, sy + 0.37, z + 0.15 + r * 0.29, math.pi / 2, 0, 0),
                    mat((0.75, 0.75, 0.72), 0.4, rough=0.4, metal=0.6))
    # Bricks waiting on the scaffold and a stack by the door.
    body += vis('scaffold_bricks', box(0.45, 0.33, 0.26), (1.0, sy + 0.4, z + 1.2, 0, 0, 0),
                mat((1, 1, 1), 0.05, 'brick_stack', rough=0.9))
    body += vis('door_bricks', box(0.9, 1.0, 0.55), (-2.4, -d / 2 - 2.3, 0.28, 0, 0, 0.1),
                mat((1, 1, 1), 0.05, 'brick_stack', rough=0.9), collide=True)
    return body


def building_site():
    """The rest of a working building site, all static and well outside the
    reach: a brick house going up with its scaffold, the site road from the
    gate, a parked van, a skip, a timber stack, a pallet of cement bags, a
    water tank, a wheelbarrow, a portable toilet and a site board."""
    parts = []
    # The house under construction.
    parts.append(model('house_under_construction', (1.0, 10.5, 0, 0), _house(),
                       'a small brick house going up, with a scaffold along the front'))
    # Site road: compacted hardcore from the gate to the work area.
    body = vis('road', box(11.0, 3.6, 0.02), (0, 0, 0.012, 0, 0, 0),
               mat(ASPHALT, 0.05, 'concrete', rough=0.95), shadows=False)
    body += vis('turn_pad', box(3.6, 3.6, 0.02), (-3.0, 3.0, 0.012, 0, 0, 0),
                mat(ASPHALT, 0.05, 'concrete', rough=0.95), shadows=False)
    for i in range(10):                         # kerb edging
        for side in (-1, 1):
            body += vis(f'kerb_{i}_{side}', box(1.0, 0.12, 0.10),
                        (-4.95 + i * 1.1, side * 1.86, 0.05, 0, 0, 0),
                        mat((0.68, 0.68, 0.66), 0.05, 'concrete'))
    parts.append(model('site_road', (10.0, 0.0, 0, 0), body, 'site road from the gate'))
    # Van parked by the road.
    body = (vis('van_body', box(4.2, 1.9, 1.5), (0, 0, 1.15, 0, 0, 0),
                mat(WHITE, 0.6, rough=0.3, metal=0.2), collide=True)
            + vis('van_bonnet', box(0.9, 1.85, 0.75), (2.5, 0, 0.78, 0, 0, 0),
                  mat(WHITE, 0.6, rough=0.3, metal=0.2))
            + vis('van_windscreen', box(0.05, 1.7, 0.6), (2.08, 0, 1.45, 0, 0.35, 0),
                  mat((0.12, 0.18, 0.25), 0.9, rough=0.08, metal=0.3))
            + vis('van_stripe', box(4.21, 1.91, 0.12), (0, 0, 0.95, 0, 0, 0),
                  mat(ORANGE, 0.4, rough=0.45)))
    for i, (wx, wy) in enumerate(((1.9, 0.85), (1.9, -0.85), (-1.3, 0.85), (-1.3, -0.85))):
        body += vis(f'van_wheel_{i}', cyl(0.36, 0.25), (wx, wy, 0.36, math.pi / 2, 0, 0),
                    mat(BLACK, 0.1))
    parts.append(model('site_van', (9.5, 4.2, 0, math.pi), body, 'parked site van'))
    # Skip with rubble.
    body = (vis('skip_floor', box(2.0, 1.5, 0.1), (0, 0, 0.12, 0, 0, 0), mat(YELLOW, 0.3))
            + vis('skip_front', box(0.08, 1.5, 1.0), (1.18, 0, 0.6, 0, -0.35, 0),
                  mat(YELLOW, 0.3, rough=0.5), collide=True)
            + vis('skip_back', box(0.08, 1.5, 1.0), (-1.18, 0, 0.6, 0, 0.35, 0),
                  mat(YELLOW, 0.3, rough=0.5))
            + vis('skip_side_a', box(2.7, 0.08, 0.95), (0, 0.76, 0.6, 0, 0, 0),
                  mat(YELLOW, 0.3, rough=0.5))
            + vis('skip_side_b', box(2.7, 0.08, 0.95), (0, -0.76, 0.6, 0, 0, 0),
                  mat(YELLOW, 0.3, rough=0.5))
            + vis('rubble', '<ellipsoid><radii>1.2 0.65 0.45</radii></ellipsoid>',
                  (0, 0, 0.75, 0, 0, 0), mat((0.62, 0.50, 0.44), 0.02, 'brick_stack', rough=1.0))
            + vis('skip_runner_a', box(2.2, 0.12, 0.08), (0, 0.5, 0.04, 0, 0, 0), mat(BLACK))
            + vis('skip_runner_b', box(2.2, 0.12, 0.08), (0, -0.5, 0.04, 0, 0, 0), mat(BLACK)))
    parts.append(model('skip', (8.5, -6.8, 0, 0.15), body, 'skip with broken bricks'))
    # Timber stack on bearers.
    body = ''
    for i in range(3):
        body += vis(f'bearer_{i}', box(0.1, 1.2, 0.1), (-1.6 + i * 1.6, 0, 0.05, 0, 0, 0),
                    mat(TIMBER, 0.02, 'wood'))
    for layer in range(5):
        for j in range(6):
            body += vis(f'plank_{layer}_{j}', box(3.6, 0.15, 0.05),
                        (0.02 * (layer % 2), -0.45 + j * 0.18, 0.125 + layer * 0.055, 0, 0, 0),
                        mat(TIMBER, 0.02, 'wood'))
    parts.append(model('timber_stack', (-9.0, -1.5, 0, 0.1), body, 'stack of timber'))
    # Pallet of cement bags by the mixer.
    body = vis('bag_pallet', box(1.0, 1.2, 0.14), (0, 0, 0.07, 0, 0, 0),
               mat((0.7, 0.56, 0.38), 0.02, 'wood'))
    for layer in range(4):
        for j in range(3):
            for i in range(2):
                yaw = 0.0 if layer % 2 == 0 else 0.04
                body += vis(f'bag_{layer}_{j}_{i}', box(0.46, 0.36, 0.11),
                            (-0.24 + i * 0.48, -0.38 + j * 0.38, 0.2 + layer * 0.115, 0, 0, yaw),
                            mat((0.78, 0.76, 0.70), 0.05, rough=0.95))
    parts.append(model('cement_bags', (-5.6, 4.6, 0, 0.5), body, 'pallet of cement bags'))
    # Water tank (IBC) in its cage.
    body = (vis('ibc_tank', box(1.1, 0.95, 0.95), (0, 0, 0.62, 0, 0, 0),
                mat((0.92, 0.92, 0.88), 0.4, rough=0.4), collide=True)
            + vis('ibc_base', box(1.2, 1.0, 0.14), (0, 0, 0.07, 0, 0, 0), mat(GALV, 0.4))
            + vis('ibc_tap', cyl(0.05, 0.15), (0.62, 0, 0.25, 0, math.pi / 2, 0), mat(BLACK)))
    for i, z in enumerate((0.15, 0.62, 1.1)):
        body += vis(f'ibc_cage_{i}', box(1.22, 1.02, 0.03), (0, 0, z, 0, 0, 0),
                    mat(GALV, 0.5, rough=0.4, metal=0.8))
    parts.append(model('water_tank', (-6.4, 0.8, 0, 0.0), body, 'water tank (IBC)'))
    # Wheelbarrow by the mixer.
    body = (vis('barrow_tray', box(0.75, 0.6, 0.22), (0.05, 0, 0.55, 0, 0.15, 0), mat(GALV, 0.5,
                                                                                      metal=0.6))
            + vis('barrow_wheel', cyl(0.18, 0.08), (0.55, 0, 0.18, math.pi / 2, 0, 0), mat(BLACK))
            + vis('barrow_handle_a', cyl(0.02, 1.3), (-0.1, 0.25, 0.45, 0, 1.35, 0), mat(BLUE))
            + vis('barrow_handle_b', cyl(0.02, 1.3), (-0.1, -0.25, 0.45, 0, 1.35, 0), mat(BLUE))
            + vis('barrow_leg_a', box(0.03, 0.03, 0.35), (-0.25, 0.25, 0.18, 0, 0, 0), mat(BLUE))
            + vis('barrow_leg_b', box(0.03, 0.03, 0.35), (-0.25, -0.25, 0.18, 0, 0, 0), mat(BLUE)))
    parts.append(model('wheelbarrow', (-5.0, -1.7, 0, 2.4), body, 'wheelbarrow'))
    # Portable toilet near the cabin.
    body = (vis('loo', box(1.1, 1.1, 2.2), (0, 0, 1.1, 0, 0, 0), mat(BLUE, 0.3, rough=0.5),
                collide=True)
            + vis('loo_roof', box(1.2, 1.2, 0.08), (0, 0, 2.24, 0, 0, 0), mat(WHITE, 0.3))
            + vis('loo_door', box(0.04, 0.8, 1.9), (0.56, 0, 1.05, 0, 0, 0),
                  mat((0.08, 0.25, 0.55), 0.3, rough=0.5)))
    parts.append(model('portable_toilet', (-11.2, 9.6, 0, -0.25), body, 'portable toilet'))
    # Site board at the gate (blue board, white and yellow safety panels).
    body = (vis('board', box(0.06, 2.4, 1.4), (0, 0, 1.6, 0, 0, 0), mat(BLUE, 0.3, rough=0.5))
            + vis('board_post_a', box(0.1, 0.1, 2.3), (-0.06, 1.0, 1.15, 0, 0, 0),
                  mat(TIMBER, 0.02, 'wood'))
            + vis('board_post_b', box(0.1, 0.1, 2.3), (-0.06, -1.0, 1.15, 0, 0, 0),
                  mat(TIMBER, 0.02, 'wood')))
    for i in range(4):
        colour = YELLOW if i % 2 == 0 else WHITE
        body += vis(f'panel_{i}', box(0.07, 0.5, 0.5), (0.0, -0.84 + i * 0.56, 1.75, 0, 0, 0),
                    mat(colour, 0.3, rough=0.5))
    body += vis('panel_strip', box(0.07, 2.2, 0.25), (0.0, 0, 1.15, 0, 0, 0), mat(WHITE, 0.3))
    parts.append(model('site_board', (14.4, -4.2, 0, 0.0), body, 'site board at the gate'))
    return parts


def site_sdf():
    """The text of worlds/site.sdf."""
    parts = []

    # Concrete work slab under the arm, its top exactly at z = 0 where the bricks
    # rest (visual only; the collision is the ground plane).
    parts.append(model('work_slab', (0, 0, 0.0, 0),
                       vis('slab', f'<mesh><uri>{M}/meshes/slab_10m.obj</uri></mesh>',
                           (0, 0, 0, 0, 0, 0),
                           mat((0.80, 0.80, 0.78), 0.1, 'concrete', 'concrete_normal', 0.9)),
                       'concrete work slab 10 x 10 m'))

    # Low yellow/black safety barriers round the work cell (BARRIER m out: the
    # robot's base and its pallets stay inside), gap at -y.
    body = ''
    k = 0
    for side in range(4):
        a = side * math.pi / 2
        for s in range(-8, 9):
            t = s * 0.55
            if side == 3 and abs(t) < 0.9:
                continue          # entrance
            cx = BARRIER * math.cos(a) - t * math.sin(a)
            cy = BARRIER * math.sin(a) + t * math.cos(a)
            colour = YELLOW if s % 2 == 0 else BLACK
            body += vis(f'rail_{k}', box(0.55, 0.06, 0.12), (cx, cy, 0.45, 0, 0, a + math.pi / 2),
                        mat(colour, 0.3, rough=0.5))
            k += 1
        for s in (-8, -4, 0, 4, 8):
            t = s * 0.55
            if side == 3 and abs(t) < 0.9:
                continue
            cx = BARRIER * math.cos(a) - t * math.sin(a)
            cy = BARRIER * math.sin(a) + t * math.cos(a)
            body += vis(f'post_{k}', cyl(0.03, 0.5), (cx, cy, 0.25, 0, 0, 0),
                        mat(GALV, 0.5, rough=0.4, metal=0.8))
            body += vis(f'foot_{k}', box(0.35, 0.35, 0.04), (cx, cy, 0.02, 0, 0, 0),
                        mat((0.15, 0.15, 0.15), 0.05))
            k += 1
    parts.append(model('safety_barrier', (0, 0, 0, 0), body,
                       'low yellow and black safety barrier round the work area'))

    # Traffic cones at the entrance
    body = ''
    for i, (cx, cy) in enumerate(((-1.0, -4.9), (1.0, -4.9), (-1.0, -5.45), (1.0, -5.45))):
        body += vis(f'cone_base_{i}', box(0.34, 0.34, 0.03), (cx, cy, 0.015, 0, 0, 0), mat(BLACK))
        for j, (r, z, c) in enumerate(((0.13, 0.12, ORANGE), (0.10, 0.27, (0.95, 0.95, 0.95)),
                                       (0.075, 0.39, ORANGE), (0.05, 0.5, ORANGE))):
            body += vis(f'cone_{i}_{j}', cyl(r, 0.13 if j < 3 else 0.09), (cx, cy, z, 0, 0, 0),
                        mat(c, 0.3, rough=0.5))
    parts.append(model('traffic_cones', (0, 0, 0, 0), body, 'traffic cones at the entrance'))

    # Pallets of new bricks waiting for the robot
    body = ''
    for i, (cx, cy, yaw) in enumerate(((4.9, -5.3, 0.0), (4.9, -6.7, 0.05), (6.25, -5.4, -0.04),
                                       (6.25, -6.8, 0.02))):
        c, s = math.cos(yaw), math.sin(yaw)
        for j, dy in enumerate((-0.5, 0.0, 0.5)):
            body += vis(f'pallet_{i}_block_{j}', box(1.0, 0.12, 0.10),
                        (cx - s * dy, cy + c * dy, 0.05, 0, 0, yaw),
                        mat((0.7, 0.56, 0.38), 0.02, 'wood'))
        body += vis(f'pallet_{i}_deck', box(1.0, 1.2, 0.03), (cx, cy, 0.115, 0, 0, yaw),
                    mat((0.75, 0.6, 0.42), 0.02, 'wood'), collide=True)
        h = 0.55 if i != 3 else 0.30
        body += vis(f'stack_{i}', box(0.92, 1.12, h), (cx, cy, 0.13 + h / 2, 0, 0, yaw),
                    mat((1, 1, 1), 0.05, 'brick_stack', rough=0.9), collide=True)
    parts.append(model('pallets_of_bricks', (0, 0, 0, 0), body, 'pallets of new bricks'))

    # Sand pile and cement mixer (mortar station)
    parts.append(model('sand_pile', (-6.1, -5.4, 0, 0),
                       vis('sand', '<ellipsoid><radii>1.5 1.2 0.7</radii></ellipsoid>',
                           (0, 0, 0, 0, 0, 0),
                           mat((0.95, 0.9, 0.8), 0.02, 'sand', rough=1.0), collide=True),
                       'sand pile'))
    body = (vis('frame', box(0.9, 0.6, 0.08), (0, 0, 0.45, 0, 0, 0),
                mat((0.2, 0.3, 0.6), 0.3, rough=0.5))
            + vis('leg_a', box(0.06, 0.06, 0.45), (0.35, 0.25, 0.22, 0, 0, 0), mat((0.2, 0.3, 0.6)))
            + vis('leg_b', box(0.06, 0.06, 0.45), (0.35, -0.25, 0.22, 0, 0, 0),
                  mat((0.2, 0.3, 0.6)))
            + vis('wheel_a', cyl(0.2, 0.08), (-0.3, 0.34, 0.2, math.pi / 2, 0, 0), mat(BLACK, 0.1))
            + vis('wheel_b', cyl(0.2, 0.08), (-0.3, -0.34, 0.2, math.pi / 2, 0, 0), mat(BLACK, 0.1))
            + vis('drum', cyl(0.38, 0.7), (0.05, 0, 0.95, 0, -0.75, 0),
                  mat(ORANGE, 0.4, rough=0.45),
                  collide=True)
            + vis('drum_mouth', cyl(0.26, 0.15), (0.32, 0, 1.25, 0, -0.75, 0),
                  mat(ORANGE, 0.4, rough=0.45))
            + vis('motor', box(0.3, 0.25, 0.25), (-0.3, 0, 0.62, 0, 0, 0),
                  mat((0.25, 0.25, 0.27), 0.3)))
    parts.append(model('cement_mixer', (-5.6, 2.7, 0, 0.6), body, 'cement mixer'))
    # Mortar tub next to the mixer
    parts.append(model('mortar_tub', (-5.0, 3.85, 0, 0.3),
                       vis('tub', box(0.7, 0.5, 0.25), (0, 0, 0.125, 0, 0, 0),
                           mat(BLACK, 0.2, rough=0.6))
                       + vis('mortar', box(0.62, 0.42, 0.02), (0, 0, 0.2, 0, 0, 0),
                             mat((0.55, 0.55, 0.52), 0.02, 'concrete')),
                       'mortar tub'))

    # Site cabin (shipping container office)
    body = (vis('shell', box(6.06, 2.44, 2.59), (0, 0, 1.295, 0, 0, 0),
                mat((0.9, 0.95, 0.9), 0.2, 'container', 'container_normal', 0.6, 0.3), collide=True)
            + vis('door', box(0.9, 0.04, 2.0), (1.6, -1.23, 1.05, 0, 0, 0),
                  mat((0.85, 0.85, 0.82), 0.2))
            + vis('window_a', box(1.2, 0.04, 0.9), (-0.6, -1.23, 1.6, 0, 0, 0),
                  mat((0.15, 0.22, 0.3), 0.9, rough=0.1, metal=0.3))
            + vis('window_b', box(1.2, 0.04, 0.9), (-2.2, -1.23, 1.6, 0, 0, 0),
                  mat((0.15, 0.22, 0.3), 0.9, rough=0.1, metal=0.3))
            + vis('step', box(1.0, 0.5, 0.2), (1.6, -1.5, 0.1, 0, 0, 0), mat((0.4, 0.4, 0.4))))
    parts.append(model('site_cabin', (-7.0, 7.0, 0, -0.25), body, 'site cabin'))

    # Perimeter fence (temporary mesh panels) at 15 m, gate at +x
    body = ''
    k = 0
    F = 15.0
    for side in range(4):
        a = side * math.pi / 2
        for s in range(-6, 6):
            t = (s + 0.5) * 2.5
            if side == 0 and -1 <= s <= 0:
                continue
            cx = F * math.cos(a) - t * math.sin(a)
            cy = F * math.sin(a) + t * math.cos(a)
            body += vis(f'panel_{k}', box(2.45, 0.02, 1.9), (cx, cy, 1.05, 0, 0, a + math.pi / 2),
                        mat((0.55, 0.58, 0.6), 0.2, alpha=0.35), shadows=False)
            body += vis(f'frame_{k}', box(2.45, 0.04, 0.04), (cx, cy, 2.0, 0, 0, a + math.pi / 2),
                        mat(GALV, 0.5, rough=0.4, metal=0.8))
            body += vis(f'foot_{k}', box(0.6, 0.2, 0.12),
                        (cx - 1.25 * -math.sin(a), cy - 1.25 * math.cos(a),
                        0.06, 0, 0, a), mat((0.2, 0.2, 0.2)))
            k += 1
    parts.append(model('site_fence', (0, 0, 0, 0), body, 'temporary site fence, 30 x 30 m'))

    parts += building_site()

    # Trees outside the fence
    body = ''
    for i in range(14):
        a = i * 2 * math.pi / 14 + 0.3
        r = 21 + 4 * ((i * 37) % 7) / 7
        cx, cy = r * math.cos(a), r * math.sin(a)
        h = 3.5 + (i % 4) * 0.8
        green = (0.18 + 0.03 * (i % 3), 0.38 + 0.04 * (i % 4), 0.14)
        body += vis(f'trunk_{i}', cyl(0.18, h), (cx, cy, h / 2, 0, 0, 0), mat((0.35, 0.25, 0.16)))
        body += vis(f'crown_{i}', sph(1.6 + 0.2 * (i % 3)), (cx, cy, h + 0.9, 0, 0, 0),
                    mat(green, 0.02))
        body += vis(f'crown2_{i}', sph(1.2), (cx + 0.7, cy - 0.4, h + 0.2, 0, 0, 0),
                    mat(green, 0.02))
    parts.append(model('trees', (0, 0, 0, 0), body, 'trees outside the fence'))

    return f'''<?xml version="1.0"?>
<!--
  Brick-laying site: a 30 x 30 m fenced building site on 80 x 80 m of
  textured ground, with a concrete work slab under the arm, a low safety
  barrier, pallets of bricks, a mortar station, a site cabin and trees,
  under a clear sky with a low sun that casts shadows.

  All scenery is static and stays more than 2.9 m from the arm, a metre
  beyond its 1.9 m reach. sim.launch.py adds the bricks, the supply areas and the
  see-through planned structure (brick_arm/models.py) and replaces
  {M} with the installed media folder (textures and meshes).
  Generated by brick_arm/site_world.py (ros2 run brick_arm make_site_world).
-->
<sdf version="1.9">
  <world name="site">

    <physics name="default_physics" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <!-- DART's exact contact solver. sim.launch.py physics_solver:=pgs
           (with physics_step:=0.001) is far faster for a big plain wall -->
      <dart>
        <solver>
          <solver_type>dantzig</solver_type>
        </solver>
      </dart>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.42 0.42 0.45 1</ambient>
      <background>0.62 0.76 0.92 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <!-- Afternoon sun from the south-west, warm, casting shadows -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>1.0 0.95 0.86 1</diffuse>
      <specular>0.35 0.33 0.3 1</specular>
      <direction>0.45 0.55 -0.70</direction>
    </light>
    <!-- Soft sky light from the other side, no shadows -->
    <light type="directional" name="sky_fill">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.25 0.28 0.33 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>-0.5 -0.4 -0.6</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface>
            <friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
          </surface>
        </collision>
        <!-- 80 x 80 m of gravel, the texture repeats every 2 m -->
        <visual name="gravel">
          <pose>0 0 {GRAVEL_Z} 0 0 0</pose>
          <geometry><mesh><uri>{M}/meshes/ground_80m.obj</uri></mesh></geometry>
          {mat((0.95, 0.93, 0.9), 0.03, 'ground_gravel', 'ground_gravel_normal', 1.0)}
        </visual>
        <!-- beyond it, plain earth to the horizon -->
        <visual name="earth">
          <pose>0 0 -0.04 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
          {mat((0.42, 0.40, 0.33), 0.0)}
        </visual>
      </link>
    </model>
{''.join(parts)}
    <!-- sim.launch.py inserts the supply bricks and ground markers here,
         worked out from the wall inputs (see brick_arm/layout.py). -->
    <!-- GENERATED_MODELS -->

  </world>
</sdf>
'''


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    out = argv[0] if argv else 'worlds/site.sdf'
    text = site_sdf()
    with open(out, 'w') as f:
        f.write(text)
    print(f'wrote {out} ({len(text)} bytes)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
