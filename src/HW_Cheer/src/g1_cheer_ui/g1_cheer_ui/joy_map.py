"""sensor_msgs/Joy layout shared by the touchscreen GUI, the Xbox pad and the analysis script.

Layout is ROS 2 ``joy_node`` (SDL game-controller order) with an Xbox pad, which is what the
patched ``CustomGestureController::JoyHandler`` reads. Same button map in every condition:

    Y = wave     X = wings     B = stop (no-op when idle)     A = continue (CSV Wait rows)
    SELECT + START = gestures ON/OFF (researcher only)
    LB held + left stick up/down = walk forward/back, right stick left/right = turn
    (read by g1_joy_loco on the G1; releasing LB stops walking)

After any press the controller ignores input until it sees a message with every button at 0,
so each press must be followed by :func:`neutral`.

No ROS imports here, so it can be unit-tested without a ROS install.
"""

from typing import Dict, List, Optional, Sequence, Tuple

NUM_BUTTONS = 21
NUM_AXES = 6

A, B, X, Y = 0, 1, 2, 3
SELECT, GUIDE, START = 4, 5, 6
LSTICK, RSTICK, LB, RB = 7, 8, 9, 10
DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT = 11, 12, 13, 14

LEFT_X, LEFT_Y, RIGHT_X, RIGHT_Y, LT, RT = 0, 1, 2, 3, 4, 5
TRIGGER_REST = 1.0
TRIGGER_PRESSED = -1.0

# action -> (buttons held, right trigger held)
ACTIONS: Dict[str, Tuple[Tuple[int, ...], bool]] = {
    'toggle': ((SELECT, START), False),
    'stop': ((B,), False),
    'wings': ((X, LB), False),
    'wave': ((Y, LB), False),
    'continue': ((A,), False),
    'pre_point': ((SELECT,), True),
    'point_left': ((DPAD_LEFT,), True),
    'point_right': ((DPAD_RIGHT,), True),
}


def neutral() -> Tuple[List[float], List[int]]:
    """Nothing pressed: the release message the controller waits for."""
    axes = [0.0] * NUM_AXES
    axes[LT] = TRIGGER_REST
    axes[RT] = TRIGGER_REST
    return axes, [0] * NUM_BUTTONS


def press(action: str) -> Tuple[List[float], List[int]]:
    """Axes and buttons for one action held down."""
    held, trigger = ACTIONS[action]
    axes, buttons = neutral()
    for b in held:
        buttons[b] = 1
    if trigger:
        axes[RT] = TRIGGER_PRESSED
    return axes, buttons


def stick(turn_right: float, forward: float) -> Tuple[List[float], List[int]]:
    """Walk command: LB held (deadman), forward on the left stick, turn on the right stick.

    Inputs are -1..1 with right/up positive (screen convention). Joy sticks use left = +1,
    so turning right is a negative right-stick X.
    """
    axes, buttons = neutral()
    axes[LEFT_Y] = max(-1.0, min(1.0, float(forward)))
    axes[RIGHT_X] = -max(-1.0, min(1.0, float(turn_right)))
    buttons[LB] = 1
    return axes, buttons


def is_neutral(buttons: Sequence[int]) -> bool:
    return not any(buttons[:NUM_BUTTONS])


def decode(axes: Sequence[float], buttons: Sequence[int]) -> Optional[str]:
    """Which action a Joy message means, in the same priority order as JoyHandler.

    Returns None for neutral or unbound input.
    """
    def btn(i):
        return i < len(buttons) and buttons[i] == 1

    r2 = len(axes) > RT and axes[RT] == TRIGGER_PRESSED
    if btn(SELECT) and btn(START):
        return 'toggle'
    if btn(B):
        return 'stop'
    if btn(X):
        return 'wings'
    if btn(A):
        return 'continue'
    if r2 and btn(SELECT):
        return 'pre_point'
    if r2 and btn(DPAD_LEFT):
        return 'point_left'
    if r2 and btn(DPAD_RIGHT):
        return 'point_right'
    if btn(Y):
        return 'wave'
    return None
