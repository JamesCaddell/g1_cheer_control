"""Turn a session's event timeline into per-trial metrics. Pure Python, no ROS.

Events are (t_seconds, kind, value) tuples, sorted by time, where kind is:
    'cue'   value = (cue_id, trial_number)      from /study/cue
    'press' value = action name                  decoded from /joy (wave, wings, stop, ...)
    'busy'  value = bool                         /gesture_state busy transitions
    'estop' value = bool                         /gesture_state e_stop transitions
    'ui'    value = str                          /cheer_ui_event (touchscreen only)
    'walk'  value = bool                         /loco_state moving transitions

All times in the output are seconds. Response/start/completion times are measured from the cue.
Stop acknowledgement and rest times are measured from the stop press.
"""

from typing import Dict, List, Optional, Sequence, Tuple

Event = Tuple[float, str, object]

TASK_EXPECTED = {
    'wave': 'wave',
    'wings': 'wings',
    'switch_wave': 'wave',
    'switch_wings': 'wings',
    'point_left': 'point_left',
    'point_right': 'point_right',
    'walk_forward': 'walk_forward',
    'stop_request': 'stop',
}
TASK_KIND = {
    'wave': 'single', 'wings': 'single', 'point_left': 'single', 'point_right': 'single',
    'walk_forward': 'walk',
    'switch_wave': 'transition', 'switch_wings': 'transition',
    'stop_request': 'interruption',
}
CLOSERS = {'trial_end', 'trial_void'}
GESTURES = {'wave', 'wings', 'pre_point', 'point_left', 'point_right'}

FIELDS = [
    'trial', 'cue', 'task', 'expected', 'cue_t', 'void',
    'robot_busy_at_cue', 'response_s', 'stop_press_s', 'started_s', 'completed_s', 'end_reason',
    'wrong_presses', 'presses_while_busy', 'hold_cancels', 'unintended_stops',
    'stop_ack_s', 'robot_rest_s',
]


def joy_presses(messages: Sequence[Tuple[float, Optional[str], bool]]) -> List[Event]:
    """Replicate JoyHandler's edge detection.

    messages: (t, decoded_action_or_None, is_neutral). After a bound press the controller
    ignores input until an all-zero message, so held buttons and autorepeat are one press.
    """
    out, armed = [], True
    for t, action, neutral in messages:
        if armed:
            if action is not None:
                out.append((t, 'press', action))
                armed = False
        elif neutral:
            armed = True
    return out


def _first(events, start, end, pred):
    for ev in events:
        if start <= ev[0] < end and pred(ev):
            return ev
    return None


def _round(x):
    return None if x is None else round(x, 3)


def score(events: Sequence[Event]) -> List[Dict]:
    events = sorted(events, key=lambda e: e[0])
    t_end = events[-1][0] + 1.0 if events else 0.0

    # robot busy state at any time
    busy_changes = [(t, v) for t, k, v in events if k == 'busy']

    def busy_at(t):
        state = False
        for tc, v in busy_changes:
            if tc > t:
                break
            state = v
        return state

    # trial windows: a task cue opens, the next task cue / end / void closes
    cues = [(t, v) for t, k, v in events if k == 'cue']
    trials = []
    for i, (t0, (cue_id, trial_no)) in enumerate(cues):
        if cue_id not in TASK_EXPECTED:
            continue
        t1, void = t_end, False
        for t, (other, _) in cues[i + 1:]:
            if other in TASK_EXPECTED or other in CLOSERS:
                t1, void = t, other == 'trial_void'
                break
        trials.append((t0, t1, cue_id, trial_no, void))

    rows = []
    for t0, t1, cue_id, trial_no, void in trials:
        expected = TASK_EXPECTED[cue_id]
        task = TASK_KIND[cue_id]
        window = [e for e in events if t0 <= e[0] < t1]
        presses = [e for e in window if e[1] == 'press' and e[2] not in ('toggle', 'continue')]

        # The response is the first press that can take effect: a gesture pressed while the
        # robot is still moving is turned into an e-stop by the controller, not a start.
        hit = next((e for e in presses if e[2] == expected
                    and (expected == 'stop' or not busy_at(e[0] - 1e-6))), None)
        if expected == 'stop':
            # Stopping a walk = letting go (LB released), which shows up as walking ending.
            halt = _first(window, t0, t1, lambda e: e[1] == 'walk' and not e[2])
            if halt and (hit is None or halt[0] < hit[0]):
                hit = halt
        before = [e for e in presses if hit is None or e[0] < hit[0]]
        allowed_before = {'stop'} if task == 'transition' else set()
        wrong = sum(1 for e in before if e[2] != expected and e[2] not in allowed_before
                    and not (e[2] in GESTURES and busy_at(e[0] - 1e-6)))   # counted below

        while_busy = sum(1 for e in presses if e[2] in GESTURES and busy_at(e[0] - 1e-6))

        unintended, last_press = 0, None
        for e in window:
            if e[1] == 'press':
                last_press = e[2]
            elif e[1] == 'estop' and e[2] and last_press != 'stop':
                unintended += 1

        row = {
            'trial': trial_no, 'cue': cue_id, 'task': task, 'expected': expected,
            'cue_t': _round(t0), 'void': void, 'robot_busy_at_cue': busy_at(t0),
            'response_s': _round(hit[0] - t0) if hit else None,
            'stop_press_s': None, 'started_s': None, 'completed_s': None, 'end_reason': None,
            'wrong_presses': wrong, 'presses_while_busy': while_busy,
            'hold_cancels': sum(1 for e in window if e[1] == 'ui' and e[2] == 'hold_cancel'),
            'unintended_stops': unintended, 'stop_ack_s': None, 'robot_rest_s': None,
        }

        if task == 'transition':
            stop = _first(window, t0, hit[0] if hit else t1,
                          lambda e: e[1] == 'press' and e[2] == 'stop')
            row['stop_press_s'] = _round(stop[0] - t0) if stop else None

        if hit and expected != 'stop':
            start = _first(events, hit[0], t1, lambda e: e[1] == 'busy' and e[2])
            if start:
                row['started_s'] = _round(start[0] - t0)
                done = _first(events, start[0], t1, lambda e: e[1] == 'busy' and not e[2])
                if done:
                    row['completed_s'] = _round(done[0] - t0)
                    stopped = _first(events, start[0], done[0],
                                     lambda e: e[1] == 'estop' and e[2])
                    row['end_reason'] = 'stopped' if stopped else 'finished'
            else:
                row['end_reason'] = 'not_started'

        if expected == 'walk_forward':
            go = _first(window, t0, t1, lambda e: e[1] == 'walk' and e[2])
            row['response_s'] = _round(go[0] - t0) if go else None
            if go:
                halt = _first(events, go[0], t1, lambda e: e[1] == 'walk' and not e[2])
                row['started_s'] = row['response_s']
                row['completed_s'] = _round(halt[0] - t0) if halt else None
                row['end_reason'] = 'finished' if halt else None

        if hit and expected == 'stop':
            ack = _first(events, hit[0], t1, lambda e: e[1] == 'estop' and e[2])
            rest = _first(events, hit[0], t1, lambda e: e[1] in ('busy', 'walk') and not e[2])
            row['stop_ack_s'] = _round(ack[0] - hit[0]) if ack else None
            row['robot_rest_s'] = _round(rest[0] - hit[0]) if rest else None

        rows.append(row)
    return rows
