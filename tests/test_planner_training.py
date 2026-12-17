import random

from feedback_pipeline.planner_training import assign_folds, draw


def samples():
    events = [dict(kind='pdm', group='e%d' % i, trigger='stuck' if i < 8 else 'collision') for i in range(12)]
    return events * 3 + [dict(kind='normal', group='n%d' % i) for i in range(10)]


def test_every_group_is_held_out_once_and_triggers_are_spread():
    folds = assign_folds(samples(), 4)
    assert len(folds) == 22
    for fold in range(4):
        held = [name for name, f in folds.items() if f == fold and name[0] == 'e']
        assert len(held) == 3 and sum(int(n[1:]) < 8 for n in held) == 2


def test_groups_count_equally_whatever_their_length():
    picked = draw({'long': ['l'] * 99, 'short': ['s']}, 2000, random.Random(0))
    assert 900 < picked.count('s') < 1100
    assert draw(None, 0, random.Random(0)) == []
