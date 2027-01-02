"""The building site, its textures and the Gazebo window layout, and the
faster arm. Runs without ROS: python3 -m pytest test/"""
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from brick_arm import kinematics as k  # noqa: E402
from brick_arm import layout as L  # noqa: E402
from brick_arm import models  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), '..')
MEDIA = os.path.join(ROOT, 'media')


def _read(*parts):
    with open(os.path.join(ROOT, *parts)) as f:
        return f.read()


def _pose(el):
    p = el.find('pose')
    return [float(v) for v in p.text.split()] if p is not None else [0.0] * 6


def test_site_media_paths_are_filled_in_and_exist():
    text = models.world_sdf(_read('worlds', 'site.sdf'), L.plan(), media_dir=MEDIA)
    assert models.MEDIA_PLACEHOLDER not in text
    paths = set(re.findall(r'>(/[^<>]+\.(?:png|obj))<', text))
    assert any(p.endswith('ground_gravel.png') for p in paths)
    assert any(p.endswith('ground_80m.obj') for p in paths)
    for p in paths:
        assert os.path.isfile(p), p


def test_bricks_get_a_clay_texture_only_with_media():
    lay = L.plan()
    plain = ET.fromstring(models.world_sdf(_read('worlds', 'site.sdf'), lay)).find('world')
    assert plain.find("model[@name='brick_1']//pbr") is None
    textured = ET.fromstring(models.world_sdf(_read('worlds', 'site.sdf'), lay,
                                              media_dir=MEDIA)).find('world')
    albedo = textured.find("model[@name='brick_1']//pbr/metal/albedo_map")
    assert albedo is not None and albedo.text.endswith('textures/brick.png')


def test_scenery_is_static_outside_the_arms_reach_and_named_apart():
    world = ET.fromstring(_read('worlds', 'site.sdf')).find('world')
    near, far = L.reach_band(L.resting_height(0))
    for m in world.findall('model'):
        name = m.get('name')
        assert not name.startswith('brick_'), name       # brick_N are the real bricks
        assert m.find('static').text == 'true', name
        if name in ('ground_plane', 'work_slab'):
            continue
        mx, my, _, _, _, myaw = _pose(m)
        for v in m.iter('visual'):
            vx, vy = _pose(v)[:2]
            x = mx + vx * math.cos(myaw) - vy * math.sin(myaw)
            y = my + vx * math.sin(myaw) + vy * math.cos(myaw)
            assert math.hypot(x, y) > far + 1.0, (name, v.get('name'), x, y)


def test_slab_is_at_brick_level_and_the_gravel_below_it():
    world = ET.fromstring(_read('worlds', 'site.sdf')).find('world')
    assert _pose(world.find("model[@name='work_slab']"))[2] == 0.0
    gravel = world.find("model[@name='ground_plane']/link/visual[@name='gravel']")
    assert -0.03 < _pose(gravel)[2] < -0.005        # far enough below: no flicker


def test_meshes_tile_the_texture():
    for name, size, tile in (('ground_80m.obj', 80.0, 2.0), ('slab_10m.obj', 10.0, 2.0)):
        text = _read('media', 'meshes', name)
        vs = [list(map(float, ln.split()[1:])) for ln in text.splitlines()
              if ln.startswith('v ')]
        vts = [list(map(float, ln.split()[1:])) for ln in text.splitlines()
               if ln.startswith('vt ')]
        assert max(abs(c) for v in vs for c in v[:2]) == size / 2
        assert max(c for vt in vts for c in vt) == size / tile


def test_gazebo_window_layout():
    text = _read('config', 'gui.config')
    pose = [float(v) for v in re.search(r'<camera_pose>([^<]+)<', text).group(1).split()]
    # The camera stands outside the barrier and looks down at the work area.
    assert math.hypot(pose[0], pose[1]) > 2.9 and 0.2 < pose[4] < 0.8
    assert 'show_again="false"' in text and 'WorldStats' in text
    launch = _read('launch', 'sim.launch.py')
    assert '--gui-config' in launch and "'media'" in launch


def test_robot_detail_is_visual_only():
    """Extra visuals make the arm look industrial; the first visual of each
    link is still the collision shape, so the physics is unchanged."""
    robot = ET.fromstring(_read('urdf', 'brick_arm.urdf'))
    for link in robot.findall('link'):
        visuals, collisions = link.findall('visual'), link.findall('collision')
        if not collisions:
            continue
        first, coll = visuals[0], collisions[0]
        shape = [(g.tag, g.attrib) for g in first.find('geometry')]
        assert shape == [(g.tag, g.attrib) for g in coll.find('geometry')], link.get('name')
        assert first.find('origin').attrib == coll.find('origin').attrib
    assert len(robot.findall('.//visual')) > 20


def test_joints_are_planned_at_one_and_a_half_rpm():
    """Version 10: every joint is planned at 1.5 rpm (0.157 rad/s), well under
    its motor limit (the motor can recover from an end stop faster)."""
    from brick_arm import route
    for name in k.JOINT_NAMES:
        assert route.joint_speed(name, route.DEFAULT) == pytest.approx(1.5 * 2 * math.pi / 60)
        assert k.JOINT_VELOCITY_LIMITS[name] * route.LIMIT_MARGIN > route.DEFAULT.joint


def test_physics_step_default_and_option():
    import pytest
    text = _read('worlds', 'site.sdf')
    assert '<max_step_size>0.002</max_step_size>' in text
    assert '<max_step_size>0.001</max_step_size>' in models.set_physics_step(text, 0.001)
    with pytest.raises(ValueError):
        models.set_physics_step(text, 0.01)
    assert "arg('physics_step', 0.002" in _read('launch', 'sim.launch.py')


def test_exact_contact_solver_by_default_pgs_on_request():
    """dantzig (exact) built every shape; pgs is much faster for a big plain
    wall but let an arch sag, so it is only used when asked for, and the
    launch suggests it for a big structure."""
    import pytest
    text = _read('worlds', 'site.sdf')
    assert text.count('<solver_type>dantzig</solver_type>') == 1
    assert '<solver_type>pgs</solver_type>' in models.set_physics_solver(text, 'pgs')
    with pytest.raises(ValueError):
        models.set_physics_solver(text, 'ode')
    launch = _read('launch', 'sim.launch.py')
    assert "arg('physics_solver', 'dantzig'" in launch and 'set_physics_solver' in launch
    assert 'lay.count > models.BIG_BUILD' in launch


def test_site_sdf_matches_its_generator():
    from brick_arm import site_world
    assert site_world.site_sdf() == _read('worlds', 'site.sdf')


def test_gazebo_starts_paused_until_the_locks_are_off():
    """Gazebo locks every brick to the gripper when the robot appears. The
    world starts paused, start_physics releases every lock and un-pauses it,
    and only then do the controllers and brick_place start."""
    launch = _read('launch', 'sim.launch.py')
    assert "'-r " not in launch and '-r -' not in launch      # no auto-run
    assert "OnProcessExit(target_action=spawn, on_exit=[start_physics])" in launch
    assert ('target_action=start_physics, on_exit=[jsb_spawner, wall_inspector, '
            'brick_place]') in launch
    setup = _read('setup.py')
    assert "'start_physics = brick_arm.start_physics:main'" in setup
    node = _read('brick_arm', 'start_physics.py')     # (rclpy is not needed to read it)
    assert "f'/world/{world}/control'" in node and "'pause: false'" in node
    assert "f'/brick_{n}/detach'" in node
