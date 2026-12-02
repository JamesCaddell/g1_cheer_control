#!/usr/bin/env python3
"""Touchscreen cheer controller for the physical G1 (study build).

Publishes sensor_msgs/Joy to the G1 over DDS, exactly like the Xbox pad, so every study
condition goes through the same controllers:
  arms -> g1_gesture_control (JoyHandler)     legs -> g1_joy_loco
Robot state comes back on /gesture_state and /loco_state (JSON std_msgs/String). Every operator
action is published on /cheer_ui_event so the session bag records it.

Layout (1024x600 and up):
  left    4 routines: wings up, wave, point left, point right (tap to select)
  centre  preview + HOLD + STOP. Press HOLD: preview plays; keep holding hold_ms (3 s) and the
          routine starts; keep holding while it runs. Letting go sends stop (B).
  right   hold-to-walk pad: forward, back, turn left, turn right. Letting go stops.
Arms and legs are exclusive: walking holds LB, which blocks the gesture controller's presses.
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
from PyQt6.QtWidgets import (QApplication, QButtonGroup, QGridLayout, QHBoxLayout, QLabel,
                             QMainWindow, QPushButton, QSizePolicy, QStackedWidget,
                             QVBoxLayout, QWidget)

from g1_cheer_ui import joy_map

STATE_TIMEOUT_S = 1.0

# key -> (button label, joy action, preview file in media/). Previews are optional.
ROUTINES = {
    'wings': ('WINGS UP', 'wings', 'dance1_wings_up.mp4'),
    'wave': ('THE WAVE', 'wave', 'dance2_wave.mp4'),
    'point_left': ('POINT\nLEFT', 'point_left', 'point_left.mp4'),
    'point_right': ('POINT\nRIGHT', 'point_right', 'point_right.mp4'),
}

# key -> (label, grid row, grid col); (turn_right, forward) sent while held
WALK_BUTTONS = {
    'forward': ('▲\nFORWARD', 0, 1),
    'left': ('◀\nTURN L', 1, 0),
    'right': ('▶\nTURN R', 1, 2),
    'back': ('▼\nBACK', 2, 1),
}
WALK_STICK = {'forward': (0.0, 1.0), 'back': (0.0, -1.0), 'left': (-1.0, 0.0), 'right': (1.0, 0.0)}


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
        self.enable_walk = bool(self.declare_parameter('enable_walk', True).value)
        self.hold_ms = int(self.declare_parameter('hold_ms', 3000).value)
        self._stick_period = 1.0 / float(self.declare_parameter('stick_hz', 20.0).value)

        self.joy_pub = self.create_publisher(Joy, joy_topic, 10)
        self.event_pub = self.create_publisher(String, '/cheer_ui_event', 10)
        self.create_subscription(String, '/gesture_state', self._on_state, 10)
        self.create_subscription(String, '/loco_state', self._on_loco, 10)

        self._actions = queue.Queue()
        self._events = queue.Queue()
        self._release_at = None          # monotonic time to send neutral, while a press is held
        self._last_neutral = 0.0
        self._heartbeat_s = 1.0 / heartbeat_hz if heartbeat_hz > 0 else None

        self._lock = threading.Lock()
        self._state = {}
        self._state_time = 0.0
        self._loco = {}
        self._loco_time = 0.0
        self._stick = None               # (turn_right, forward) while a finger is on the pad
        self._stick_live = False         # last message sent was a walk message
        self._last_stick = 0.0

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

    def loco_state(self):
        with self._lock:
            fresh = (time.monotonic() - self._loco_time) < STATE_TIMEOUT_S
            return dict(self._loco), fresh

    def set_stick(self, turn_right: float, forward: float):
        with self._lock:
            self._stick = (turn_right, forward)

    def clear_stick(self):
        with self._lock:
            self._stick = None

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
            action = None
        if action is None:
            with self._lock:
                stick = self._stick
            if stick is not None:                        # walking: stream LB + sticks
                if now - self._last_stick >= self._stick_period:
                    self._publish(*joy_map.stick(*stick))
                    self._last_stick = now
                    self._stick_live = True
            elif self._stick_live:                       # finger lifted: release LB now
                self._publish(*joy_map.neutral())
                self._stick_live = False
            elif self._heartbeat_s and now - self._last_neutral >= self._heartbeat_s:
                self._publish(*joy_map.neutral())
            return

        self._stick_live = False                         # a button press drops LB too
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

    def _on_loco(self, msg: String):
        try:
            loco = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._loco = loco
            self._loco_time = time.monotonic()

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


ROUTINE_STYLE = (
    'QPushButton { font-size: 18px; font-weight: 750; padding: 4px;'
    ' border: 2px solid #9e9e9e; border-radius: 10px; background: #fafafa; }'
    'QPushButton:checked { background: #1565c0; color: white; border: 3px solid #0d47a1; }'
    'QPushButton:disabled { color: #9e9e9e; }')
HOLD_STYLE = (
    'QPushButton { font-size: 22px; font-weight: 900; background-color: #2e7d32;'
    ' color: white; border-radius: 12px; }'
    'QPushButton:pressed { background-color: #1b5e20; }'
    'QPushButton:disabled { background-color: #616161; color: #bdbdbd; }')
STOP_STYLE = (
    'QPushButton { font-size: 22px; font-weight: 900; background-color: #c62828; color: white;'
    ' border: 3px solid #8e0000; border-radius: 12px; }'
    'QPushButton:pressed { background-color: #8e0000; }')
WALK_STYLE = (
    'QPushButton { font-size: 15px; font-weight: 800; border: 2px solid #6a1b9a;'
    ' border-radius: 12px; background: #f3e5f5; color: #4a148c; }'
    'QPushButton:pressed { background: #6a1b9a; color: white; }'
    'QPushButton:disabled { background: #eeeeee; color: #9e9e9e; border-color: #bdbdbd; }')


class CheerWindow(QMainWindow):
    """Left: 4 routines. Centre: preview, HOLD, STOP. Right: hold-to-walk pad."""

    def __init__(self, node: CheerJoyNode):
        super().__init__()
        self.node = node
        self.selected = None             # key into ROUTINES
        self.robot_ready = False         # arms: gestures on, fsm 801, not busy
        self.walk_ready = False          # legs: g1_joy_loco alive and not blocked
        self.hold_active = False         # HOLD is pressed (countdown or running)
        self.hold_triggered = False      # routine command has been sent for this hold
        self.walking = None              # key of the held walk button
        self.hold_elapsed = QElapsedTimer()

        self.setWindowTitle('G1 Cheer Control')
        self.setMinimumSize(760, 440)
        self.resize(1024, 600)

        root = QWidget()
        main = QVBoxLayout(root)
        main.setContentsMargins(10, 6, 10, 8)
        main.setSpacing(4)
        main.addWidget(_label('G1 CHEER CONTROL', 22, 800))
        self.robot_label = _label('WAITING FOR ROBOT', 15)
        main.addWidget(self.robot_label)

        content = QHBoxLayout()
        content.setSpacing(10)

        # ---- left: four routines ----
        left = QVBoxLayout()
        left.setSpacing(8)
        left.addWidget(_label('ARM ROUTINES', 13))
        self.routine_group = QButtonGroup(self)
        self.routine_group.setExclusive(True)
        self.routine_buttons = {}
        for key, (text, _, _) in ROUTINES.items():
            btn = QPushButton(text)
            btn.setCheckable(True)
            btn.setMinimumSize(170, 60)
            btn.setStyleSheet(ROUTINE_STYLE)
            btn.clicked.connect(lambda _=False, k=key: self.select(k))
            self.routine_group.addButton(btn)
            self.routine_buttons[key] = btn
            left.addWidget(_grow(btn), 1)

        # ---- centre: preview, HOLD, STOP ----
        centre = QVBoxLayout()
        centre.setSpacing(6)
        self.selection_label = _label('SELECT A ROUTINE', 15)
        centre.addWidget(self.selection_label)
        self.preview_label = QLabel('Select a routine on the left.\n'
                                    'Press and hold HOLD to preview and run it.')
        self.preview_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview_label.setWordWrap(True)
        self.preview_label.setStyleSheet('font-size: 17px; background-color: #111; color: white;')
        self.video_widget = QVideoWidget()
        self.preview_stack = QStackedWidget()
        self.preview_stack.setMinimumSize(320, 200)
        self.preview_stack.setStyleSheet(
            'border: 2px solid #808080; border-radius: 10px; background-color: #111;')
        self.preview_stack.addWidget(self.preview_label)
        self.preview_stack.addWidget(self.video_widget)
        self.player = QMediaPlayer(self)
        self.player.setVideoOutput(self.video_widget)
        self.player.mediaStatusChanged.connect(self._media_status)
        self.player.errorOccurred.connect(self._media_error)
        centre.addWidget(self.preview_stack, 3)

        controls = QHBoxLayout()
        controls.setSpacing(10)
        self.hold_button = QPushButton('HOLD')
        self.hold_button.setMinimumSize(170, 90)
        self.hold_button.setStyleSheet(HOLD_STYLE)
        self.hold_button.setEnabled(False)
        self.hold_button.pressed.connect(self.begin_hold)
        self.hold_button.released.connect(self.end_hold)
        controls.addWidget(_grow(self.hold_button), 3)
        self.stop_button = QPushButton('STOP')
        self.stop_button.setMinimumSize(120, 90)
        self.stop_button.setStyleSheet(STOP_STYLE)
        self.stop_button.clicked.connect(self.stop_pressed)
        controls.addWidget(_grow(self.stop_button), 2)
        centre.addLayout(controls, 1)
        self.action_label = _label('', 13, 400)
        centre.addWidget(self.action_label)

        # ---- right: hold-to-walk pad ----
        right = QVBoxLayout()
        right.setSpacing(6)
        right.addWidget(_label('LOWER BODY (HOLD TO MOVE)', 13))
        pad = QGridLayout()
        pad.setSpacing(6)
        self.walk_buttons = {}
        for key, (text, row, col) in WALK_BUTTONS.items():
            btn = QPushButton(text)
            btn.setMinimumSize(70, 70)
            btn.setStyleSheet(WALK_STYLE)
            btn.pressed.connect(lambda k=key: self.begin_walk(k))
            btn.released.connect(lambda k=key: self.end_walk(k))
            pad.addWidget(_grow(btn), row, col)
            self.walk_buttons[key] = btn
        for i in range(3):
            pad.setRowStretch(i, 1)
            pad.setColumnStretch(i, 1)
        right.addLayout(pad, 1)
        self.walk_widgets = [btn for btn in self.walk_buttons.values()]

        content.addLayout(left, 2)
        content.addLayout(centre, 5)
        content.addLayout(right, 3)
        main.addLayout(content, 1)
        self.setCentralWidget(root)

        if not node.enable_walk:
            for btn in self.walk_widgets:
                btn.setVisible(False)
            right.itemAt(0).widget().setText('LOWER BODY\nDISABLED')

        self.hold_timer = QTimer(self)
        self.hold_timer.setInterval(50)
        self.hold_timer.timeout.connect(self.update_hold)

        self.state_timer = QTimer(self)
        self.state_timer.timeout.connect(self.refresh_robot)
        self.state_timer.start(100)
        self._update_controls()

    # ---------- routine selection ----------
    def select(self, key):
        if self.hold_active or self.walking:
            return
        self.selected = key
        self.routine_buttons[key].setChecked(True)
        self.node.log_event(f'select:{key}')
        self.selection_label.setText(f'{ROUTINES[key][0].replace(chr(10), " ")} SELECTED')
        self.stop_preview('Press and hold HOLD.\nThe preview plays, then the robot moves '
                          f'after {self.node.hold_ms / 1000:.0f} s.\nLet go at any time to stop.')
        self.action_label.setText('')
        self._update_controls()

    # ---------- preview ----------
    def start_preview(self, key):
        filename = ROUTINES[key][2]
        path = os.path.join(get_package_share_directory('g1_cheer_ui'), 'media', filename)
        if not os.path.isfile(path):
            self.stop_preview(f'{ROUTINES[key][0].replace(chr(10), " ")}\n(no preview video yet)')
            return
        self.preview_stack.setCurrentWidget(self.video_widget)
        self.player.setSource(QUrl.fromLocalFile(path))
        self.player.setPosition(0)
        self.player.play()

    def stop_preview(self, text=None):
        self.player.stop()
        self.preview_stack.setCurrentWidget(self.preview_label)
        if text is not None:
            self.preview_label.setText(text)

    def _media_status(self, status):
        if status == QMediaPlayer.MediaStatus.EndOfMedia and self.hold_active:
            self.player.setPosition(0)
            self.player.play()

    def _media_error(self, error, text):
        if error != QMediaPlayer.Error.NoError:
            self.stop_preview(f'PREVIEW ERROR\n{text}')

    # ---------- HOLD ----------
    def begin_hold(self):
        if not (self.selected and self.robot_ready) or self.walking:
            return
        self.hold_active = True
        self.hold_triggered = False
        self.hold_elapsed.start()
        self.hold_timer.start()
        self.node.log_event(f'hold_start:{self.selected}')
        self.start_preview(self.selected)
        self._update_controls()
        self.update_hold()

    def update_hold(self):
        if not self.hold_active or self.hold_triggered:
            return
        remaining = self.node.hold_ms - self.hold_elapsed.elapsed()
        if remaining > 0:
            self.hold_button.setText(f'KEEP HOLDING\n{remaining / 1000:.1f} s')
            self.action_label.setText('Watch the preview. Let go now to cancel.')
            return
        self.hold_timer.stop()
        self.hold_triggered = True
        self.node.queue_action(ROUTINES[self.selected][1])
        self.hold_button.setText('RUNNING\nLET GO TO STOP')
        self.selection_label.setText(f'{ROUTINES[self.selected][0].replace(chr(10), " ")} RUNNING')
        self.action_label.setText('Keep holding to continue. Let go to stop the robot.')

    def end_hold(self):
        if not self.hold_active:
            return
        was_running = self.hold_triggered
        self.hold_timer.stop()
        self.hold_elapsed.invalidate()
        self.hold_active = False
        self.hold_triggered = False
        self.stop_preview()
        if was_running:
            # B is the stop. The patched controller ignores it when idle, so it can never
            # restart a routine that already finished (re-sending the routine could).
            self.node.queue_action(self.selected)
            self.node.log_event('stop:release')
            self.selection_label.setText('STOPPED - HOLD RELEASED')
            self.action_label.setText('Robot is returning to rest.')
        else:
            self.node.log_event('hold_cancel')
            self.action_label.setText('Cancelled before the robot moved.')
        self.preview_label.setText('Press and hold HOLD to run it again.')
        self._update_controls()

    # ---------- STOP ----------
    def stop_pressed(self):
        self.node.clear_stick()
        self.walking = None
        if self.hold_active:
            self.hold_timer.stop()
            self.hold_elapsed.invalidate()
            self.hold_active = False
            self.hold_triggered = False
            self.stop_preview('Stopped.')
        self.node.queue_action('toggle')
        self.node.log_event('stop:button')
        self.selection_label.setText('STOP REQUESTED')
        self.action_label.setText('Robot is stopping.')
        self._update_controls()

    # ---------- walking ----------
    def begin_walk(self, key):
        if not (self.node.enable_walk and self.walk_ready) or self.hold_active or self.walking:
            return
        self.walking = key
        self.node.set_stick(*WALK_STICK[key])
        self.node.log_event(f'walk:{key}')
        self.selection_label.setText(f'WALKING: {key.upper()}')
        self.stop_preview(f'{WALK_BUTTONS[key][0]}\n\nWalking. Let go to stop.')
        self.action_label.setText('Let go to stop walking.')
        self._update_controls()

    def end_walk(self, key):
        if self.walking != key:
            return
        self.walking = None
        self.node.clear_stick()
        self.node.log_event('walk:stop')
        self.selection_label.setText('WALK STOPPED')
        self.stop_preview('Walk stopped.\nSelect a routine, or hold a direction to walk.')
        self.action_label.setText('')
        self._update_controls()

    # ---------- robot state ----------
    def refresh_robot(self):
        state, fresh = self.node.robot_state()
        loco, loco_fresh = self.node.loco_state()

        if not self.node.require_state and not fresh:
            arms, colour, ready = 'ARMS: ungated', '#9e9e9e', True
        elif not fresh:
            arms, colour, ready = 'ARMS: NO ROBOT STATE', '#e53935', False
        elif not state.get('on') or state.get('fsm') != 801:
            arms, colour, ready = 'ARMS: NOT ARMED (researcher: gestures ON)', '#fb8c00', False
        elif state.get('busy'):
            arms, colour, ready = 'ARMS: MOVING', '#f9a825', False
        else:
            arms, colour, ready = 'ARMS: READY', '#43a047', True

        if not self.node.enable_walk:
            legs, walk_ok = '', False
        elif not loco_fresh:
            legs, walk_ok = '  ·  LEGS: NO WALK CONTROLLER', False
        elif loco.get('moving'):
            legs, walk_ok = '  ·  LEGS: WALKING', True
        elif state.get('busy') or loco.get('blocked'):
            legs, walk_ok = '  ·  LEGS: WAIT FOR ROUTINE', False
        else:
            legs, walk_ok = '  ·  LEGS: READY', True

        self.robot_label.setText(arms + legs)
        self.robot_label.setStyleSheet(
            f'font-size: 15px; font-weight: 800; padding: 2px; color: {colour};')
        if ready != self.robot_ready or walk_ok != self.walk_ready:
            self.robot_ready, self.walk_ready = ready, walk_ok
            self._update_controls()

    def _update_controls(self):
        """Arms and legs are exclusive: walking holds LB, which blocks every gesture press."""
        busy_arms = self.hold_active
        busy_legs = self.walking is not None
        for btn in self.routine_buttons.values():
            btn.setEnabled(not busy_arms and not busy_legs)
        # never disable a button that is being held: Qt would drop its release event
        if not self.hold_active:
            self.hold_button.setEnabled(bool(self.selected and self.robot_ready and not busy_legs))
            if self.selected is None:
                self.hold_button.setText('HOLD\n(select a routine)')
            elif busy_legs:
                self.hold_button.setText('HOLD\n(walking)')
            elif not self.robot_ready:
                self.hold_button.setText('HOLD\n(wait for robot)')
            else:
                self.hold_button.setText(f'HOLD\n{ROUTINES[self.selected][0].replace(chr(10), " ")}')
        for key, btn in self.walk_buttons.items():
            if key != self.walking:
                btn.setEnabled(self.walk_ready and not busy_arms and not busy_legs)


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
    node.clear_stick()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
