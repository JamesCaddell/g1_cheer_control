# G1 Cheer Control — physical robot study build

This repo runs **only on the Raspberry Pi 5** (Ubuntu 24.04, ROS 2 Jazzy, CycloneDDS). It sends
`sensor_msgs/Joy` over DDS to the gesture controller in **UNCW-G1-Humanoid-Robot**, which runs
on the G1. The bag is recorded on the Pi, so every press, cue and robot-state message is stamped
with one clock (the Pi's receive time).

```
          Raspberry Pi 5 (this repo)                      G1 onboard PC (192.168.123.164)
 Touchscreen GUI ─┐                                       UNCW-G1-Humanoid-Robot
 Xbox (joy_node) ─┼──────── /joy ───── DDS ─────────────▶ g1_gesture_control ──/arm_sdk──▶ arms
 Cue console ─────┤   ◀──── /gesture_state ── DDS ───────
                  └─ ros2 bag record (/joy, /study/cue, /cheer_ui_event, /gesture_state, ...)
```

| Folder | What it is |
|---|---|
| `src/g1_cheer_ui` | Touchscreen GUI. Publishes `/joy` like the Xbox pad, plus `/cheer_ui_event` |
| `src/g1_study` | Session launch, researcher cue console, bag analysis |
| `controller_patch/` | Proposed change to `g1_gestures` in the UNCW repo (stop, wings, `/gesture_state`) |

**Same button map in every condition** (Xbox and touchscreen both go through `JoyHandler`):
Y = wave · X = wings · B = stop (no-op when idle) · A = continue · SELECT+START = gestures on/off.
X, B, A and `/gesture_state` need `controller_patch/` applied on the G1.

**Walking** (needs `g1_joy_loco` from `controller_patch/` running on the G1):
hold LB + left stick up/down = forward/back, right stick left/right = turn. Release LB or press B
to stop. Walking is blocked while a routine is running, and every velocity command expires after
0.5 s, so the robot stops by itself if the Pi or the cable drops.

## Touchscreen layout

```
┌──────────────┬──────────────────────────┬──────────────┐
│  WINGS UP    │                          │   FORWARD    │
│  THE WAVE    │      PREVIEW (video)     │ TURN L TURN R│
│  POINT LEFT  │                          │     BACK     │
│  POINT RIGHT ├──────────────┬───────────┤  (hold to    │
│              │     HOLD     │   STOP    │    move)     │
└──────────────┴──────────────┴───────────┴──────────────┘
```

1. Tap a routine (nothing moves).
2. Press and hold HOLD: the preview plays and a 3 s countdown runs (`hold_ms`).
   Letting go during the countdown cancels.
3. At 0 the routine starts. Keep holding while it runs. Letting go sends stop (B): the arms
   return to rest. B is ignored when the robot is idle, so letting go can never restart a
   routine that already finished.
4. Hold a direction on the right to walk; letting go stops.
5. Arms and legs are exclusive: while one is in use the other side is disabled. (Walking holds
   LB, and the gesture controller ignores presses until every button is released.)

Previews: `src/g1_cheer_ui/media/` — `dance1_wings_up.mp4`, `dance2_wave.mp4`, `point_left.mp4`,
`point_right.mp4`. Missing videos show "no preview video yet" and the routine still runs.

## 1. Pi setup (once)

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-joy \
  ros-jazzy-rosbag2-storage-mcap python3-colcon-common-extensions python3-yaml \
  python3-pyqt6 python3-pyqt6.qtmultimedia gstreamer1.0-plugins-good gstreamer1.0-libav \
  espeak-ng alsa-utils

sudo cp scripts/99-g1-robot-lan.yaml /etc/netplan/ && sudo chmod 600 /etc/netplan/99-g1-robot-lan.yaml
sudo netplan apply
mkdir -p ~/g1_cheer_ws/src && cd ~/g1_cheer_ws/src && git clone <this repo> HW_Cheer
echo 'source ~/g1_cheer_ws/src/HW_Cheer/scripts/pi_env.sh' >> ~/.bashrc
cd ~/g1_cheer_ws && colcon build --symlink-install && source install/setup.bash
```

Only standard message types cross the wire, so the Pi builds nothing from the UNCW or Unitree
repos.

## 2. Bring-up checks (arms clear, researcher holding the Unitree remote)

On the G1 (`ssh unitree@192.168.123.164`), with CycloneDDS and `ROS_DOMAIN_ID=0`:

```bash
ros2 run g1_gestures g1_gesture_control --ros-args \
  -p gesture_dir:=/home/unitree/UNCW-G1-Humanoid-Robot/gestures
ros2 run g1_gestures g1_joy_loco          # optional: walking (second terminal)
```

Test walking with the robot standing in locomotion mode, on a clear floor, researcher on the
Unitree remote. Start with lower limits: `--ros-args -p max_vx:=0.15 -p max_vyaw:=0.3`.

On the Pi:

```bash
ros2 topic echo /gesture_state      # arrives from the G1: {"on":false,"fsm":...}
ros2 topic info /joy -v             # g1_gesture_control listed as a subscriber
```

The G1 runs Ubuntu 20.04 (Foxy) and the Pi runs Jazzy. Mixing distros isn't officially
supported, but plain `Joy` and `String` over CycloneDDS normally work; these two checks are the
test. If `/gesture_state` never shows up, check both sides use `rmw_cyclonedds_cpp`, domain 0
and the robot-LAN interface.

Put the robot in the mode that reports fsm 801, then turn gestures on (Xbox SELECT+START, or
`o` in the cue console). `/gesture_state` should show `"on":true,"fsm":801`. Test with the Xbox
pad first, then the touchscreen.

## 3. Running a session

Terminal 1 (one launch per condition):

```bash
ros2 launch g1_study session.launch.py participant:=P07 condition:=C2 order:=BCA
#   C1 = Xbox (joy_node)   C2 = touchscreen   C3 = touchscreen + interruption
#   order letters: A = C1, B = C2, C = C3   phase:=practice|test (default test)
#   enable_walk:=false hides the walk pad
```

It refuses to start unless the participant ID looks like `P07` and the condition and order are
valid. The controller keeps running on the G1 between sessions. Ctrl-C ends the session and
closes the bag.

Terminal 2 (ssh into the Pi is fine):

```bash
ros2 run g1_study cue_console
#   1 wave   2 wings   3 switch->wave   4 switch->wings   5 point L   6 point R
#   w walk forward   s STOP REQUEST
#   e end trial   x void trial   m marker   o gestures ON/OFF   q quit
```

Each cue is spoken to the operator and timestamped in the bag. Use the same cues in every
condition. Put pre-recorded WAVs in `src/g1_study/prompts/` for consistent timing.

## 4. Analysis

```bash
ros2 run g1_study analyze ~/study_data
```

Writes `events.csv` + `trials.csv` per session and `all_trials.csv` for everything:

| Column | Meaning |
|---|---|
| `response_s` | cue → first press that could take effect (walk trials: cue → robot starts walking) |
| `started_s` / `completed_s` | cue → robot starts / returns to idle |
| `end_reason` | finished, stopped or not_started |
| `stop_press_s` | transition trials: cue → stop pressed |
| `stop_ack_s` / `robot_rest_s` | interruption: stop (press, or letting go while walking) → controller e-stop / robot at rest |
| `wrong_presses` | wrong routine pressed before the right one |
| `presses_while_busy` | gesture pressed while moving (controller turns it into an e-stop) |
| `hold_cancels` | touchscreen holds released before 5 s |
| `unintended_stops` | e-stops not caused by a stop press |

NASA-TLX, ASQ and PSSUQ are **not** in this pipeline. Give them on their own forms and score
each one separately; never combine them into one score.

## IRB data rules (confirm against the approved protocol)

- Participant numbers only. The name ↔ ID key never goes on the Pi or in git.
- `study_data/` is git-ignored. Copy sessions to UNCW-approved secure storage after each day.
- One folder per participant, so a withdrawal = delete `study_data/Pxx`.
- No camera, audio or screen recording. The cue console only plays prompts.
- Tag the commit before the first real session (`git tag study-v1`); `meta.yaml` records the
  commit and warns if the tree is dirty.

## Safety

- A researcher holds the Unitree remote (damping stop) for every trial. The GUI stop is
  software only. If the Pi crashes or the cable comes out, the controller on the G1 finishes the
  current gesture on its own, so the hardware stop is the real backstop.
- Gestures OFF is a hard exit in the controller. Only switch off with the arms at rest.
- Walking limits default to 0.3 m/s forward, 0.2 m/s back, 0.5 rad/s turn (`g1_joy_loco`
  parameters). Start lower for first tests.
- Only one Joy source at a time (Xbox **or** touchscreen). Two sources would fight over LB and
  make walking stutter.
