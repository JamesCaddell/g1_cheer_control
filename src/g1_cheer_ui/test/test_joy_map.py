import importlib.util
import os

_spec = importlib.util.spec_from_file_location(
    'joy_map', os.path.join(os.path.dirname(__file__), '..', 'g1_cheer_ui', 'joy_map.py'))
joy_map = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(joy_map)


def test_every_action_round_trips():
    for action in joy_map.ACTIONS:
        assert joy_map.decode(*joy_map.press(action)) == action


def test_neutral_is_release():
    axes, buttons = joy_map.neutral()
    assert len(buttons) == joy_map.NUM_BUTTONS
    assert joy_map.is_neutral(buttons)
    assert joy_map.decode(axes, buttons) is None


def test_study_buttons_are_single_buttons():
    # Same map on the Xbox pad and the touchscreen
    assert joy_map.press('wave')[1][joy_map.Y] == 1
    assert joy_map.press('wings')[1][joy_map.X] == 1
    assert joy_map.press('stop')[1][joy_map.B] == 1


def test_short_joy_message_does_not_crash():
    assert joy_map.decode([0.0], [0, 1]) == 'stop'


def test_walk_stick_holds_deadman_and_is_not_a_gesture():
    axes, buttons = joy_map.stick(turn_right=0.5, forward=1.0)
    assert buttons[joy_map.LB] == 1 and sum(buttons) == 1
    assert axes[joy_map.LEFT_Y] == 1.0
    assert axes[joy_map.RIGHT_X] == -0.5          # right turn = negative on Joy
    assert axes[joy_map.RT] == joy_map.TRIGGER_REST
    assert joy_map.decode(axes, buttons) is None   # JoyHandler ignores it
    assert not joy_map.is_neutral(buttons)


def test_stick_clamps():
    axes, _ = joy_map.stick(turn_right=-3, forward=-2)
    assert axes[joy_map.LEFT_Y] == -1.0 and axes[joy_map.RIGHT_X] == 1.0
