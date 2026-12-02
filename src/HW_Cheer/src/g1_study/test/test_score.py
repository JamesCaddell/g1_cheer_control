import importlib.util
import os

_spec = importlib.util.spec_from_file_location(
    'score', os.path.join(os.path.dirname(__file__), '..', 'g1_study', 'score.py'))
score_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(score_mod)
score, joy_presses = score_mod.score, score_mod.joy_presses


def test_held_button_is_one_press():
    msgs = [(0.0, None, True), (1.0, 'wave', False), (1.05, 'wave', False),
            (1.2, None, True), (2.0, 'stop', False)]
    assert joy_presses(msgs) == [(1.0, 'press', 'wave'), (2.0, 'press', 'stop')]


def test_single_routine():
    ev = [(10.0, 'cue', ('wave', 1)),
          (10.5, 'ui', 'hold_cancel'),
          (11.0, 'press', 'wings'),          # wrong routine
          (11.1, 'busy', True), (14.0, 'busy', False),
          (15.0, 'press', 'wave'),
          (15.1, 'busy', True), (25.0, 'busy', False),
          (26.0, 'cue', ('trial_end', 1))]
    (r,) = score(ev)
    assert r['response_s'] == 5.0
    assert r['started_s'] == 5.1 and r['completed_s'] == 15.0
    assert r['end_reason'] == 'finished'
    assert r['wrong_presses'] == 1 and r['hold_cancels'] == 1


def test_transition_counts_press_while_busy():
    ev = [(0.0, 'busy', True),
          (1.0, 'cue', ('switch_wave', 2)),
          (2.0, 'press', 'wave'),            # while busy -> controller e-stops instead
          (2.01, 'estop', True), (3.0, 'busy', False), (3.0, 'estop', False),
          (4.0, 'press', 'wave'), (4.1, 'busy', True), (9.0, 'busy', False)]
    (r,) = score(ev)
    assert r['robot_busy_at_cue'] is True
    assert r['presses_while_busy'] == 1 and r['unintended_stops'] == 1
    assert r['response_s'] == 3.0            # the press that actually started the wave
    assert r['wrong_presses'] == 0           # the busy press is counted separately
    assert r['end_reason'] == 'finished'


def test_interruption():
    ev = [(0.0, 'press', 'wings'), (0.1, 'busy', True),
          (5.0, 'cue', ('stop_request', 3)),
          (5.8, 'press', 'stop'), (5.81, 'estop', True),
          (8.0, 'busy', False), (8.0, 'estop', False),
          (9.0, 'cue', ('trial_end', 3))]
    (r,) = score(ev)
    assert r['task'] == 'interruption'
    assert r['response_s'] == 0.8
    assert r['stop_ack_s'] == 0.01 and r['robot_rest_s'] == 2.2
    assert r['unintended_stops'] == 0


def test_void_trial_flagged():
    ev = [(0.0, 'cue', ('wave', 1)), (1.0, 'cue', ('trial_void', 1))]
    (r,) = score(ev)
    assert r['void'] is True and r['response_s'] is None


def test_point_and_walk_trials():
    ev = [(0.0, 'cue', ('point_left', 1)),
          (1.2, 'press', 'point_left'), (1.25, 'busy', True),
          (4.0, 'press', 'stop'), (4.01, 'estop', True), (6.0, 'busy', False),
          (7.0, 'cue', ('walk_forward', 2)),
          (8.5, 'walk', True), (12.0, 'walk', False),
          (13.0, 'cue', ('trial_end', 2))]
    p, w = score(ev)
    assert p['task'] == 'single' and p['response_s'] == 1.2 and p['end_reason'] == 'stopped'
    assert w['task'] == 'walk' and w['response_s'] == 1.5 and w['completed_s'] == 5.0


def test_stop_request_while_walking():
    ev = [(0.0, 'walk', True), (2.0, 'cue', ('stop_request', 1)),
          (2.6, 'press', 'stop'), (2.8, 'walk', False)]
    (r,) = score(ev)
    assert r['response_s'] == 0.6 and r['robot_rest_s'] == 0.2


def test_stop_request_answered_by_letting_go():
    ev = [(0.0, 'walk', True), (2.0, 'cue', ('stop_request', 1)), (2.4, 'walk', False)]
    (r,) = score(ev)
    assert r['response_s'] == 0.4
