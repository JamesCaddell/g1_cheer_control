"""One study session = one condition for one participant, on the physical G1.

    ros2 launch g1_study session.launch.py participant:=P07 condition:=C2 order:=BCA

Runs on the Pi. The gesture controller runs on the G1 (UNCW-G1-Humanoid-Robot repo) and is
reached over DDS. This starts the operator interface for the condition (Xbox joy_node for C1,
touchscreen for C2/C3) and a bag recorder on the Pi, and writes meta.yaml. Every topic is
stamped with the Pi's receive time, so presses, cues and robot state share one clock.
Ctrl-C ends the session and closes the bag. Run the cue console in a second terminal.

Data: <data_root>/<participant>/<YYYYmmdd-HHMMSS>_<condition>_<phase>/{bag/, meta.yaml}
Participant IDs only (P01..P999). Never put names anywhere in this tree.
"""

import datetime
import itertools
import os
import re
import subprocess

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONDITIONS = {'C1': 'xbox', 'C2': 'touch', 'C3': 'touch'}
LETTER = {'A': 'C1', 'B': 'C2', 'C': 'C3'}
VALID_ORDERS = {''.join(p) for p in itertools.permutations('ABC')}
PHASES = {'practice', 'test'}

TOPICS = [
    '/joy',                 # every operator press, Xbox or touchscreen
    '/wirelesscontroller',  # Unitree remote, in case it is used
    '/cheer_ui_event',      # touchscreen selections, holds, cancels, stops
    '/study/cue',           # researcher cues (task start, stop request)
    '/gesture_state',       # controller busy / e_stop / armed, 20 Hz
    '/gesture_status',
    '/loco_state',          # g1_joy_loco walking state (if it runs on the G1)
    '/rosout',              # controller warnings ("STOP (joy)", CSV errors)
]


def _git_info():
    here = os.path.dirname(os.path.realpath(__file__))
    try:
        commit = subprocess.check_output(['git', '-C', here, 'rev-parse', 'HEAD'],
                                         text=True, stderr=subprocess.DEVNULL).strip()
        dirty = bool(subprocess.check_output(['git', '-C', here, 'status', '--porcelain'],
                                             text=True, stderr=subprocess.DEVNULL).strip())
        return commit, dirty
    except (subprocess.CalledProcessError, FileNotFoundError):
        return 'unknown', None


def _setup(context):
    arg = {k: LaunchConfiguration(k).perform(context) for k in (
        'participant', 'condition', 'order', 'phase', 'data_root', 'gesture_dir',
        'controller_package', 'controller_executable', 'record_lowstate', 'start_controller',
        'enable_walk')}

    errors = []
    if not re.fullmatch(r'P\d{2,3}', arg['participant']):
        errors.append(f"participant must look like P07 (got '{arg['participant']}')")
    if arg['condition'] not in CONDITIONS:
        errors.append(f"condition must be C1, C2 or C3 (got '{arg['condition']}')")
    if arg['order'] not in VALID_ORDERS:
        errors.append(f"order must be a permutation of ABC (got '{arg['order']}')")
    if arg['phase'] not in PHASES:
        errors.append(f"phase must be one of {sorted(PHASES)}")
    start_controller = arg['start_controller'].lower() == 'true'
    if start_controller and not os.path.isdir(arg['gesture_dir']):
        errors.append(f"gesture_dir is not a folder: '{arg['gesture_dir']}'")
    if errors:
        raise RuntimeError('Session not started:\n  - ' + '\n  - '.join(errors))

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    session = f"{stamp}_{arg['condition']}_{arg['phase']}"
    session_dir = os.path.join(os.path.expanduser(arg['data_root']), arg['participant'], session)
    os.makedirs(session_dir, exist_ok=False)

    commit, dirty = _git_info()
    order_conditions = [LETTER[c] for c in arg['order']]
    meta = {
        'participant': arg['participant'],
        'condition': arg['condition'],
        'interface': CONDITIONS[arg['condition']],
        'condition_order': arg['order'],
        'position_in_order': order_conditions.index(arg['condition']) + 1,
        'phase': arg['phase'],
        'robot': 'physical',
        'started_local': datetime.datetime.now().isoformat(timespec='seconds'),
        'ros_distro': os.environ.get('ROS_DISTRO', 'unknown'),
        'rmw': os.environ.get('RMW_IMPLEMENTATION', 'default'),
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
        'git_commit': commit,
        'git_dirty': dirty,
        'gesture_dir': arg['gesture_dir'],
        'walk_enabled_on_touchscreen': arg['enable_walk'].lower() == 'true',
    }
    with open(os.path.join(session_dir, 'meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    topics = TOPICS + (['/lowstate'] if arg['record_lowstate'].lower() == 'true' else [])
    actions = [
        LogInfo(msg=f'SESSION {arg["participant"]} {arg["condition"]} -> {session_dir}'),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(session_dir, 'bag')]
                       + topics, output='screen'),
    ]
    if dirty:
        actions.append(LogInfo(msg='WARNING: uncommitted changes in the repo; tag a clean '
                                   'commit before collecting real data.'))
    if start_controller:
        actions.append(Node(
            package=arg['controller_package'], executable=arg['controller_executable'],
            name='custom_gesture_controller', output='screen',
            parameters=[{'gesture_dir': arg['gesture_dir']}]))

    if CONDITIONS[arg['condition']] == 'xbox':
        actions.append(Node(package='joy', executable='joy_node', name='joy_node',
                            output='screen',
                            parameters=[{'device_id': 0, 'deadzone': 0.1,
                                         'autorepeat_rate': 20.0}]))
    else:
        actions.append(Node(package='g1_cheer_ui', executable='cheer_gui',
                            name='g1_cheer_touchscreen', output='screen',
                            parameters=[{'fullscreen': True,
                                         'enable_walk': arg['enable_walk'].lower() == 'true'}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('participant', description='Participant number, e.g. P07'),
        DeclareLaunchArgument('condition', description='C1 (Xbox), C2 (touch), C3 (touch + interruption)'),
        DeclareLaunchArgument('order', description='Latin-square order, e.g. BCA (A=C1, B=C2, C=C3)'),
        DeclareLaunchArgument('phase', default_value='test'),
        DeclareLaunchArgument('data_root', default_value='~/study_data'),
        DeclareLaunchArgument('gesture_dir', default_value=os.environ.get('G1_GESTURE_DIR', '')),
        DeclareLaunchArgument('controller_package', default_value='g1_gestures'),
        DeclareLaunchArgument('controller_executable', default_value='g1_gesture_control'),
        DeclareLaunchArgument('start_controller', default_value='false',
                              description='Only for bench tests with the controller on the Pi'),
        DeclareLaunchArgument('enable_walk', default_value='true',
                              description='Show the hold-to-walk pad on the touchscreen'),
        DeclareLaunchArgument('record_lowstate', default_value='false',
                              description='Also record raw /lowstate (500 Hz; use an SSD)'),
        OpaqueFunction(function=_setup),
    ])
