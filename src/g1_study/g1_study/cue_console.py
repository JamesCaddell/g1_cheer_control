#!/usr/bin/env python3
"""Researcher cue console. Run on the Pi (e.g. over ssh) during a session.

Each key publishes a cue on /study/cue and speaks the same prompt to the operator, so every
condition (Xbox and touchscreen) gets an identical, timestamped start signal. The bag on the Pi
records the cue, so cue -> press -> robot timing is on one clock.

Audio: plays prompts/<cue>.wav if present, else uses espeak-ng, else prints only.
"""

import argparse
import os
import shutil
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

try:
    from ament_index_python.packages import get_package_share_directory
    PROMPT_DIR = os.path.join(get_package_share_directory('g1_study'), 'prompts')
except Exception:  # running from source
    PROMPT_DIR = os.path.join(os.path.dirname(__file__), '..', 'prompts')

from g1_cheer_ui import joy_map

# key -> (cue id, spoken prompt). Task cues open a new trial.
TASK_CUES = {
    '1': ('wave', 'Please start the wave.'),
    '2': ('wings', 'Please start wings up.'),
    '3': ('switch_wave', 'Please switch to the wave.'),
    '4': ('switch_wings', 'Please switch to wings up.'),
    '5': ('point_left', 'Please point left.'),
    '6': ('point_right', 'Please point right.'),
    'w': ('walk_forward', 'Please walk forward.'),
    's': ('stop_request', 'Stop the robot now.'),
}
MARK_CUES = {
    'e': ('trial_end', None),
    'x': ('trial_void', None),   # researcher discards the current trial (e.g. robot fault)
    'm': ('marker', None),
}

HELP = """
  1 wave   2 wings   3 switch->wave   4 switch->wings   5 point L   6 point R
  w walk forward   s STOP REQUEST
  e end trial   x void trial   m marker   o gestures ON/OFF (admin)   q quit
"""


class CueNode(Node):
    def __init__(self, audio: bool):
        super().__init__('study_cue_console')
        self.cue_pub = self.create_publisher(String, '/study/cue', 10)
        self.joy_pub = self.create_publisher(Joy, 'joy', 10)
        self.audio = audio
        self.trial = 0
        self.t0 = time.monotonic()

    def cue(self, cue_id, prompt=None, new_trial=False):
        if new_trial:
            self.trial += 1
        if prompt:
            self._speak(cue_id, prompt)       # start audio first, publish right after
        self.cue_pub.publish(String(data=f'{cue_id};trial={self.trial}'))
        print(f'\r[{time.monotonic() - self.t0:7.1f}s] trial {self.trial:>2}  {cue_id}\r')

    def toggle_gestures(self):
        for axes, buttons in (joy_map.press('toggle'), joy_map.neutral()):
            msg = Joy()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'cue_console'
            msg.axes, msg.buttons = [float(a) for a in axes], [int(b) for b in buttons]
            self.joy_pub.publish(msg)
            time.sleep(0.15)
        self.cue_pub.publish(String(data=f'admin_toggle;trial={self.trial}'))
        print('\r  sent gestures ON/OFF toggle (check the GUI / controller log)\r')

    def _speak(self, cue_id, prompt):
        if not self.audio:
            return
        wav = os.path.join(PROMPT_DIR, f'{cue_id}.wav')
        if os.path.isfile(wav) and shutil.which('aplay'):
            subprocess.Popen(['aplay', '-q', wav])
        elif shutil.which('espeak-ng'):
            subprocess.Popen(['espeak-ng', '-s', '150', prompt])


def _getch():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-audio', action='store_true')
    opts, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = CueNode(audio=not opts.no_audio)
    print(HELP)
    try:
        while rclpy.ok():
            key = _getch().lower()
            if key in ('q', '\x03'):
                break
            if key in TASK_CUES:
                node.cue(*TASK_CUES[key], new_trial=True)
            elif key in MARK_CUES:
                node.cue(MARK_CUES[key][0])
            elif key == 'o':
                node.toggle_gestures()
            elif key in ('h', '?'):
                print(HELP.replace('\n', '\r\n'))
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
