#!/usr/bin/env python3
"""Touchscreen cheer controller for the physical G1 (study build).

Publishes sensor_msgs/Joy straight to the patched gesture controller, exactly like the Xbox pad,
so every study condition goes through the same JoyHandler. Robot state comes back on
/gesture_state (JSON std_msgs/String). Every operator action is published on /cheer_ui_event
so the session bag records it.

Flow: tap a routine -> preview loops -> hold START 5 s -> routine command sent ->
keep holding while it runs -> releasing START (or STOP MOTION) sends the stop press.
"""

import json
import os
import queue
import signal
import sys
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from PyQt6.QtCore import QElapsedTimer, QTimer, Qt, QUrl
from PyQt6.QtMultimedia import QMediaPlayer
from PyQt6.QtMultimediaWidgets import QVideoWidget
from PyQt6.QtWidgets import (QApplication, QButtonGroup, QHBoxLayout, QLabel, QMainWindow,
                             QPushButton, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget)

from g1_cheer_ui import joy_map

HOLD_TO_START_MS = 5000
STATE_TIMEOUT_S = 1.0

# Only routines in the approved protocol. key -> (label, joy action, preview file)
ROUTINES = {
    'wings': ('DANCE 1\nWINGS UP', 'wings', 'dance1_wings_up.mp4'),
    'wave': ('DANCE 2\nWAVE', 'wave', 'dance2_wave.mp4'),
}


class CheerJoyNode(Node):
    """ROS side. All publishing happens on the ROS thread; the GUI only queues actions."""

    def __init__(self):
        super().__init__('g1_cheer_touchscreen')
        self.release_ms = int(self.declare_parameter('release_ms', 150).value)
        heartbeat_hz = float(self.declare_parameter('heartbeat_hz', 5.0).value)
        self.fullscreen = bool(self.declare_parameter('fullscreen', True).value)
        joy_topic = self.declare_parameter('joy_topic', 'joy').value
        # false = run without /gesture_state (unpatched controller): START is never gated
        self.require_state = bool(self.declare_parameter('require_state', True).value)

        self.joy_pub = self.create_publisher(Joy, joy_topic, 10)
        self.event_pub = self.create_publisher(String, '/cheer_ui_event', 10)
        self.create_subscription(String, '/gesture_state', self._on_state, 10)

        self._actions = queue.Queue()
        self._events = queue.Queue()
        self._release_at = None          # monotonic time to send neutral, while a press is held
        self._last_neutral = 0.0
        self._heartbeat_s = 1.0 / heartbeat_hz if heartbeat_hz > 0 else None

        self._lock = threading.Lock()
        self._state = {}
        self._state_time = 0.0

        self.create_timer(0.01, self._tick)

    # ---- called from the Qt thread ----
    def queue_action(self, action: str):
        self._actions.put(action)

    def log_event(self, text: str):
        self._events.put(text)

    def robot_state(self):
        with self._lock:
            fresh = (time.monotonic() - self._state_time) < STATE_TIMEOUT_S
            return dict(self._state), fresh

    # ---- ROS thread ----
    def _tick(self):
        while not self._events.empty():
            self.event_pub.publish(String(data=self._events.get_nowait()))

        now = time.monotonic()
        if self._release_at is not None:
            if now >= self._release_at:
                self._publish(*joy_map.neutral())
                self._release_at = None
            return                           # never send a new press before the release

        try:
            action = self._actions.get_nowait()
        except queue.Empty:
            if self._heartbeat_s and now - self._last_neutral >= self._heartbeat_s:
                self._publish(*joy_map.neutral())
            return

        self._publish(*joy_map.press(action))
        self.event_pub.publish(String(data=f'joy:{action}'))
        self.get_logger().info(f'sent {action}')
        self._release_at = now + self.release_ms / 1000.0

    def _publish(self, axes, buttons):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'cheer_gui'
        msg.axes = [float(a) for a in axes]
        msg.buttons = [int(b) for b in buttons]
        self.joy_pub.publish(msg)
        if joy_map.is_neutral(msg.buttons):
            self._last_neutral = time.monotonic()

    def _on_state(self, msg: String):
        try:
            state = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._state = state
            self._state_time = time.monotonic()


def _grow(widget):
    """Let a button grow with the screen (layout is tuned for 1024x600 and up)."""
    widget.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
    return widget


def _label(text, size, weight=700):
    lbl = QLabel(text)
    lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
    lbl.setWordWrap(True)
    lbl.setStyleSheet(f'font-size: {size}px; font-weight: {weight}; padding: 2px;')
    return lbl


class CheerWindow(QMainWindow):
    def __init__(self, node: CheerJoyNode):
        super().__init__()
        self.node = node
        self.selected = None             # key into ROUTINES
        self.preview_ready = False
        self.robot_ready = False
        self.hold_triggered = False      # routine command has been sent for this hold
        self.hold_elapsed = QElapsedTimer()

        self.setWindowTitle('G1 Cheer Control')
        self.setMinimumSize(760, 440)
        self.resize(1024, 600)

        root = QWidget()
        main = QVBoxLayout(root)
        main.setContentsMargins(10, 8, 10, 10)
        main.setSpacing(6)
        main.addWidget(_label('G1 CHEER CONTROL', 24, 800))
        self.robot_label = _label('WAITING FOR ROBOT', 15)
        main.addWidget(self.robot_label)

        content = QHBoxLayout()
        content.setSpacing(10)

        # ---- left: routines + start ----
        left = QVBoxLayout()
        self.start_button = QPushButton('HOLD 5 SEC\nTO START')
        self.start_button.setMinimumSize(190, 90)
        self.start_button.setEnabled(False)
        self.start_button.setStyleSheet(
            'QPushButton { font-size: 18px; font-weight: 800; background-color: #2e7d32;'
            ' color: white; border-radius: 8px; }'
            'QPushButton:disabled { background-color: #555; color: #bbb; }')
        self.start_button.pressed.connect(self.begin_hold)
        self.start_button.released.connect(self.end_hold)
        left.addWidget(_grow(self.start_button), 3)
        left.addWidget(_label('DANCE ROUTINES', 13))

        self.dance_group = QButtonGroup(self)
        self.dance_group.setExclusive(True)
        self.dance_buttons = {}
        for key, (text, _, _) in ROUTINES.items():
            btn = QPushButton(text)
            btn.setCheckable(True)
            btn.setMinimumSize(190, 70)
            btn.setStyleSheet(
                'QPushButton { font-size: 16px; font-weight: 650; padding: 4px;'
                ' border: 2px solid #9e9e9e; border-radius: 8px; background: #fafafa; }'
                'QPushButton:checked { background: #1565c0; color: white;'
                ' border: 3px solid #0d47a1; }')
            btn.clicked.connect(lambda _=False, k=key: self.select(k))
            self.dance_group.addButton(btn)
            self.dance_buttons[key] = btn
            left.addWidget(_grow(btn), 2)

        # ---- centre: preview ----
        centre = QVBoxLayout()
        self.selection_label = _label('SELECT A DANCE TO PREVIEW', 15)
        centre.addWidget(self.selection_label)
        self.preview_label = QLabel('Preview will appear here')
        self.preview_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview_label.setStyleSheet('font-size: 16px; background-color: #111; color: white;')
        self.video_widget = QVideoWidget()
        self.preview_stack = QStackedWidget()
        self.preview_stack.setMinimumSize(360, 260)
        self.preview_stack.setStyleSheet(
            'border: 2px solid #808080; border-radius: 10px; background-color: #111;')
        self.preview_stack.addWidget(self.preview_label)
        self.preview_stack.addWidget(self.video_widget)
        self.player = QMediaPlayer(self)
        self.player.setVideoOutput(self.video_widget)
        self.player.mediaStatusChanged.connect(self._media_status)
        self.player.errorOccurred.connect(self._media_error)
        centre.addWidget(self.preview_stack, 1)
        self.action_label = _label('Select a routine, review the preview, then hold START.', 13, 400)
        centre.addWidget(self.action_label)

        # ---- right: stop ----
        right = QVBoxLayout()
        right.addWidget(_label('SOFTWARE MOTION STOP', 12))
        self.stop_button = QPushButton('STOP\nMOTION')
        self.stop_button.setMinimumSize(190, 160)
        self.stop_button.setStyleSheet(
            'font-size: 26px; font-weight: 900; background-color: #c62828; color: white;'
            ' border: 3px solid #8e0000; border-radius: 12px;')
        self.stop_button.clicked.connect(self.stop_pressed)
        right.addWidget(_grow(self.stop_button), 1)

        content.addLayout(left, 0)
        content.addLayout(centre, 1)
        content.addLayout(right, 0)
        main.addLayout(content, 1)
        self.setCentralWidget(root)

        self.hold_timer = QTimer(self)
        self.hold_timer.setInterval(100)
        self.hold_timer.timeout.connect(self.update_hold)

        self.state_timer = QTimer(self)
        self.state_timer.timeout.connect(self.refresh_robot)
        self.state_timer.start(100)

    # ---------- selection & preview ----------
    def select(self, key):
        if self.hold_triggered or self.hold_timer.isActive():
            return                       # can't change routine mid-hold
        self.selected = key
        self.dance_buttons[key].setChecked(True)
        self.node.log_event(f'select:{key}')
        name = ROUTINES[key][0].replace('\n', ' - ')
        self.preview_ready = self.show_preview(ROUTINES[key][2])
        self.selection_label.setText(f'{name} SELECTED')
        self.action_label.setText(
            'Review the preview. Then press and hold START for 5 seconds. '
            'Keep holding while the routine runs.' if self.preview_ready
            else 'Preview missing for this routine.')
        self._update_start()

    def show_preview(self, filename):
        self.player.stop()
        path = os.path.join(get_package_share_directory('g1_cheer_ui'), 'media', filename)
        if not os.path.isfile(path):
            self.preview_stack.setCurrentWidget(self.preview_label)
            self.preview_label.setText('MP4 PREVIEW NOT FOUND')
            return False
        self.preview_stack.setCurrentWidget(self.video_widget)
        self.player.setSource(QUrl.fromLocalFile(path))
        self.player.play()
        return True

    def _media_status(self, status):
        if status == QMediaPlayer.MediaStatus.EndOfMedia and self.preview_ready:
            self.player.setPosition(0)
            self.player.play()

    def _media_error(self, error, text):
        if error == QMediaPlayer.Error.NoError:
            return
        self.preview_ready = False
        self.preview_stack.setCurrentWidget(self.preview_label)
        self.preview_label.setText(f'VIDEO PREVIEW ERROR\n{text}')
        self._update_start()

    # ---------- hold to start ----------
    def begin_hold(self):
        if not (self.selected and self.preview_ready and self.robot_ready):
            return
        self.hold_triggered = False
        self.hold_elapsed.start()
        self.hold_timer.start()
        self.node.log_event(f'hold_start:{self.selected}')
        self.update_hold()

    def update_hold(self):
        if not self.hold_elapsed.isValid():
            return
        remaining = HOLD_TO_START_MS - self.hold_elapsed.elapsed()
        if remaining > 0:
            self.start_button.setText(f'KEEP HOLDING\n{remaining / 1000:.1f} SEC')
            self.action_label.setText('Keep holding START. Releasing before 5 seconds cancels.')
            return
        self.hold_timer.stop()
        self.hold_triggered = True
        self.node.queue_action(ROUTINES[self.selected][1])
        self.start_button.setText('DANCE ACTIVE\nKEEP HOLDING')
        self.selection_label.setText(f'{ROUTINES[self.selected][0].replace(chr(10), " - ")} RUNNING')
        self.action_label.setText('Keep holding START. Release START to stop the routine.')

    def end_hold(self):
        was_running = self.hold_triggered
        self.hold_timer.stop()
        self.hold_elapsed.invalidate()
        self.hold_triggered = False
        if was_running:
            # Always send stop: the patched controller ignores B when idle, and checking
            # busy here would race a routine that has been sent but not started yet.
            self.node.queue_action('stop')
            self.node.log_event('stop:release')
            self.selection_label.setText('START RELEASED')
            self.action_label.setText('Hold START for 5 seconds to run a routine again.')
        elif self.selected:
            self.node.log_event('hold_cancel')
            self.action_label.setText('Start cancelled. Hold START continuously for 5 seconds.')
        self._update_start()

    # ---------- stop ----------
    def stop_pressed(self):
        self.hold_timer.stop()
        self.hold_elapsed.invalidate()
        self.hold_triggered = False
        self.node.queue_action('stop')
        self.node.log_event('stop:button')
        self.selection_label.setText('STOP MOTION REQUESTED')
        self.action_label.setText('Robot is returning to its rest pose.')
        self._update_start()

    # ---------- robot state ----------
    def refresh_robot(self):
        state, fresh = self.node.robot_state()
        if not self.node.require_state and not fresh:
            text, colour, ready = 'NO ROBOT STATE (ungated mode)', '#9e9e9e', True
        elif not fresh:
            text, colour, ready = 'NO ROBOT STATE - CHECK CONTROLLER', '#e53935', False
        elif not state.get('on') or state.get('fsm') != 801:
            text, colour, ready = 'ROBOT NOT ARMED (researcher: gestures ON)', '#fb8c00', False
        elif state.get('busy'):
            text, colour, ready = 'ROBOT MOVING', '#fdd835', False
        else:
            text, colour, ready = 'ROBOT READY', '#43a047', True
        self.robot_label.setText(text)
        self.robot_label.setStyleSheet(
            f'font-size: 15px; font-weight: 800; padding: 3px; color: {colour};')
        if ready != self.robot_ready:
            self.robot_ready = ready
            self._update_start()

    def _update_start(self):
        if self.hold_triggered or self.hold_timer.isActive():
            return
        ok = bool(self.selected and self.preview_ready and self.robot_ready)
        self.start_button.setEnabled(ok)
        if self.selected is None:
            self.start_button.setText('HOLD 5 SEC\nTO START')
        elif not self.robot_ready:
            self.start_button.setText('WAIT FOR\nROBOT READY')
        else:
            self.start_button.setText(
                f'HOLD 5 SEC\n{ROUTINES[self.selected][0].split(chr(10))[-1]}')


def _spin(node):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)


def main(args=None):
    rclpy.init(args=args)
    node = CheerJoyNode()
    app = QApplication(sys.argv)
    win = CheerWindow(node)
    win.showFullScreen() if node.fullscreen else win.show()
    threading.Thread(target=_spin, args=(node,), daemon=True).start()
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    code = app.exec()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
