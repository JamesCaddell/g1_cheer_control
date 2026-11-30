#!/usr/bin/env python3
"""Read session bags and write per-trial metrics.

    ros2 run g1_study analyze ~/study_data            # every session
    ros2 run g1_study analyze ~/study_data/P07        # one participant
    ros2 run g1_study analyze ~/study_data/P07/<session>

Writes events.csv (raw timeline, for auditing) and trials.csv into each session folder, and
all_trials.csv (one row per trial, with participant/condition/order) into the folder given.
Questionnaires are not handled here; they are scored separately.
"""

import argparse
import csv
import json
import os
import sys

import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

from g1_cheer_ui import joy_map
from g1_study.score import FIELDS, joy_presses, score

META_FIELDS = ['participant', 'condition', 'interface', 'condition_order',
               'position_in_order', 'phase', 'git_commit']


def read_events(bag_dir):
    with open(os.path.join(bag_dir, 'metadata.yaml')) as f:
        storage_id = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage_id),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}

    events, joy, t_first = [], [], None
    last_busy = last_estop = last_walk = None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()     # t_ns = receive time on the Pi
        t_first = t_ns if t_first is None else t_first
        t = (t_ns - t_first) / 1e9
        if topic not in ('/joy', '/study/cue', '/gesture_state', '/cheer_ui_event',
                         '/loco_state'):
            continue
        msg = deserialize_message(data, types[topic])
        if topic == '/joy':
            joy.append((t, joy_map.decode(msg.axes, msg.buttons),
                        joy_map.is_neutral(msg.buttons)))
        elif topic == '/study/cue':
            cue_id, _, rest = msg.data.partition(';trial=')
            events.append((t, 'cue', (cue_id, int(rest) if rest.isdigit() else None)))
        elif topic == '/cheer_ui_event':
            events.append((t, 'ui', msg.data))
        elif topic == '/loco_state':
            try:
                moving = bool(json.loads(msg.data).get('moving'))
            except json.JSONDecodeError:
                continue
            if moving != last_walk:
                events.append((t, 'walk', moving))
                last_walk = moving
        else:
            try:
                state = json.loads(msg.data)
            except json.JSONDecodeError:
                continue
            busy, estop = bool(state.get('busy')), bool(state.get('e_stop'))
            if busy != last_busy:
                events.append((t, 'busy', busy))
                last_busy = busy
            if estop != last_estop:
                events.append((t, 'estop', estop))
                last_estop = estop
    events += joy_presses(joy)
    return sorted(events, key=lambda e: e[0])


def find_sessions(root):
    for dirpath, dirnames, filenames in os.walk(os.path.expanduser(root)):
        if 'meta.yaml' in filenames and 'bag' in dirnames:
            yield dirpath


def write_csv(path, fields, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('path', help='data root, participant folder or session folder')
    opts = parser.parse_args(args)

    combined = []
    sessions = sorted(find_sessions(opts.path))
    if not sessions:
        sys.exit(f'No sessions (meta.yaml + bag/) found under {opts.path}')
    for session in sessions:
        with open(os.path.join(session, 'meta.yaml')) as f:
            meta = yaml.safe_load(f)
        try:
            events = read_events(os.path.join(session, 'bag'))
        except Exception as e:     # one bad bag shouldn't stop the rest
            print(f'SKIP {session}: {e}')
            continue
        write_csv(os.path.join(session, 'events.csv'), ['t', 'kind', 'value'],
                  [{'t': round(t, 3), 'kind': k, 'value': v} for t, k, v in events])
        rows = score(events)
        write_csv(os.path.join(session, 'trials.csv'), FIELDS, rows)
        for r in rows:
            combined.append({**{k: meta.get(k) for k in META_FIELDS},
                             'session': os.path.basename(session), **r})
        print(f'{os.path.basename(session)}: {len(rows)} trials')

    out = os.path.join(os.path.expanduser(opts.path), 'all_trials.csv')
    write_csv(out, META_FIELDS + ['session'] + FIELDS, combined)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
