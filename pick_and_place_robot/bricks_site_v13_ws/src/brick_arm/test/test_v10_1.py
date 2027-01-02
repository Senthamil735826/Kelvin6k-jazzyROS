"""Version 10.1: houses drawn with characters (text plans), any number of
doorways, and the rebuilt window."""

import os

import pytest

from brick_arm import layout, params, wall_input
from brick_arm.wall_input import Ask

M = None


def setup_module(_module):
    global M
    layout.set_brick('uk')
    M = layout.BRICK_LENGTH + layout.JOINT_GAP


def teardown_module(_module):
    layout.set_brick(layout.DEFAULT_BRICK)


def test_every_example_plan_reads_and_plans():
    for name, text in layout.PLAN_EXAMPLES.items():
        lay = layout.plan(shape='custom', plan_text=layout.plan_encode(text), rows=2,
                          brick='uk', supply_style='pallet', spares=0)
        assert lay.count > 0, name
        assert lay.plan, name
        assert len(lay.stations) >= 1


def test_small_house_plan_corners_size_and_door():
    read = layout.text_plan(layout.PLAN_EXAMPLES['Small house'])
    assert read['closed']
    assert read['size'] == (7, 4)
    xs = sorted({p[0] for p in read['points']})
    ys = sorted({p[1] for p in read['points']})
    assert xs[-1] - xs[0] == pytest.approx(6 * M)
    assert ys[-1] - ys[0] == pytest.approx(3 * M)
    assert min(ys) == pytest.approx(layout.PLAN_FRONT_Y)     # front wall at y = 1 m
    assert (xs[0] + xs[-1]) / 2 == pytest.approx(0.0)
    (wall, count, at), = read['doors']
    assert count == 2
    a, b = layout.custom_geometry(read['points'])[wall - 1:wall + 1]
    assert a[1] == pytest.approx(b[1]) == pytest.approx(layout.PLAN_FRONT_Y)  # in the front


def test_plan_front_goes_where_asked():
    read = layout.text_plan(layout.PLAN_EXAMPLES['Small house'], front=(0.5, 1.4))
    assert min(p[1] for p in read['points']) == pytest.approx(1.4)
    xs = [p[0] for p in read['points']]
    assert (min(xs) + max(xs)) / 2 == pytest.approx(0.5)


def test_doorway_gap_is_where_the_d_characters_are():
    text = ('#########\n'
            '#       #\n'
            '#DD######')
    lay = layout.plan(shape='custom', plan_text=layout.plan_encode(text), rows=1,
                      brick='uk', supply_style='pallet', spares=0)
    front = [s for s in lay.slots if abs(s.y - layout.PLAN_FRONT_Y) < 1e-6]
    left_x = min(p[0] for p in lay.points)
    # the D's are characters 1 and 2: their middle is 1.5 bricks from the corner
    covered = [(s.x - s.length / 2, s.x + s.length / 2) for s in front]
    mid = left_x + 1.5 * M
    assert not any(a < mid < b for a, b in covered)
    gap = min(a for a, b in covered if a > mid) - max(b for a, b in covered if b < mid)
    assert gap == pytest.approx(layout.door_width(2), abs=0.02)


def test_three_doorways_are_all_left_open():
    lay = layout.plan(shape='custom', plan_text=layout.plan_encode(
        layout.PLAN_EXAMPLES['Two doors']), rows=2, brick='uk', supply_style='pallet',
        spares=0)
    assert len(lay.doors) == 3
    assert layout.half_brick_places(lay)['jamb'] == 6
    assert 'doorways' in layout.bond_report(lay)[1]


def test_open_plan_has_no_door_and_half_bricks_at_its_ends():
    lay = layout.plan(shape='custom', plan_text=layout.plan_encode(
        layout.PLAN_EXAMPLES['Garden wall (open)']), rows=2, brick='uk',
        supply_style='pallet', spares=0)
    assert not lay.closed
    assert lay.doors == ()
    assert layout.half_brick_places(lay) == {'end': 2, 'jamb': 0, 'run': 0}


@pytest.mark.parametrize('brick', ['uk', 'us', 'india', 'de_nf', 'au'])
def test_plans_keep_every_joint_lapped_for_real_bricks(brick):
    for name, text in layout.PLAN_EXAMPLES.items():
        read = layout.text_plan(text)
        layout.set_brick(brick)
        try:
            slots = layout.custom_slots(read['points'], read['closed'], 3,
                                        doors=read['doors'])
            offsets = [o for o, _ in layout.joint_offsets(slots)]
            assert min(offsets) >= layout.BRICK_LENGTH / 4 - 1e-6, (brick, name)
            assert layout.support_problem(slots) is None, (brick, name)
        finally:
            layout.set_brick('uk')


@pytest.mark.parametrize('text, line, column, words', [
    ('###\n# #\n####', 3, 3, 'T or a cross'),
    ('##\n##', 1, 1, 'two characters thick'),
    ('#####\n#   #\n#####\n\n  #', 5, 3, 'on its own'),
    ('#####\n#   #\n###a#', 3, 4, 'not a plan character'),
    ('D####\n#   #\n#####', 1, 1, 'corner'),
    ('#####\n#   #\n#####\n\n### ', 5, 1, 'not joined'),
])
def test_bad_plans_say_which_character_is_wrong(text, line, column, words):
    with pytest.raises(layout.PlanError) as err:
        layout.text_plan(text)
    assert (err.value.line, err.value.column) == (line, column)
    assert words in str(err.value)


def test_empty_plan_is_refused():
    with pytest.raises(layout.PlanError):
        layout.text_plan('   \n\n')


def test_plan_encode_decode_round_trip():
    text = layout.PLAN_EXAMPLES['U-shaped house']
    one = layout.plan_encode(text)
    assert '\n' not in one and ' ' not in one
    assert layout.text_plan(layout.plan_decode(one)) == layout.text_plan(text)


def test_doors_text_round_trip():
    doors = [(1, 1, 0.45), (2, 2, -1.0), (3, 1, 0.45)]
    assert layout.parse_doors(layout.doors_text(doors)) == doors
    with pytest.raises(layout.LayoutError):
        layout.parse_doors('2')


def test_doorways_too_close_together_are_refused():
    pts = '0,1; 2.25,1; 2.25,2; 0,2'
    with pytest.raises(layout.LayoutError, match='between them'):
        layout.custom_slots(pts, True, 1, doors=[(1, 1, 0.9), (1, 1, 1.2)])
    # exactly one whole brick between them is fine
    assert layout.custom_slots(pts, True, 1, doors=[(1, 1, 0.9), (1, 1, 1.35)])


def test_node_parameters_rebuild_the_same_plan():
    lay = layout.plan(shape='custom', plan_text=layout.plan_encode(
        layout.PLAN_EXAMPLES['Two doors']), rows=2, brick='uk', supply_style='pallet',
        spares=0)
    v = params.from_layout(lay)
    assert v['custom_doors'] and v['custom_plan'] == ''
    again = layout.plan(None, v['wall_rows'], shape='custom', points=v['custom_points'],
                        closed=v['custom_closed'], doors=v['custom_doors'],
                        door=v['wall_door'], door_wall=v['door_wall'], brick='uk',
                        supply_style='pallet', spares=0)
    assert again.slots == lay.slots
    assert again.supply == lay.supply


def test_launch_arguments_carry_every_doorway():
    lay = layout.plan(shape='custom', plan_text=layout.plan_encode(
        layout.PLAN_EXAMPLES['Two doors']), rows=2, brick='uk', supply_style='pallet',
        spares=0)
    args = wall_input.launch_arguments(lay, {})
    doors = [a for a in args if a.startswith('custom_doors:=')]
    assert doors and ' ' not in doors[0]
    assert layout.parse_doors(doors[0].split(':=')[1]) == list(lay.doors)


def test_launch_file_takes_a_plan():
    text = open(os.path.join(os.path.dirname(__file__), '..', 'launch',
                             'sim.launch.py')).read()
    assert "arg('custom_plan'" in text and "arg('custom_doors'" in text
    assert 'plan_text=plan_text' in text


def test_terminal_questions_take_a_drawn_plan():
    answers = iter(['', '#####', '#   #', '##D##', '', '2', '', ''])
    out = []
    a = wall_input.ask_custom(Ask(read=lambda _p: next(answers), write=out.append), {})
    assert a['plan_text'] == '#####\n#   #\n##D##'
    assert a['rows'] == 2
    lay = wall_input.plan_answers(dict(a, shape='custom', brick='uk'))
    assert len(lay.doors) == 1


def test_terminal_plan_question_asks_again_after_a_mistake():
    answers = iter(['###', '# #', '####', '', '', ])
    out = []
    text = Ask(read=lambda _p: next(answers), write=out.append).plan('Plan', 'DEFAULT')
    assert text == 'DEFAULT'
    assert any('T or a cross' in line for line in out)
