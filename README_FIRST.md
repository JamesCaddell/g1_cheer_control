# G1 Cheer Control — physical robot study build

Everything runs on one **Raspberry Pi 5** (Ubuntu 24.04, ROS 2 Jazzy, CycloneDDS) wired straight
to the G1. One machine = one clock for every press, cue and robot state in the study.

```
                          Raspberry Pi 5
 Touchscreen GUI ─┐
 Xbox (joy_node) ─┼─/joy─▶ gesture controller ──/arm_sdk──────────────▶ G1 (192.168.123.x)
 Cue console ─────┤            │   ◀──/lowstate, /api/sport/response───
                  │            └─/gesture_state (JSON String, 20 Hz)
                  └─/study/cue                    ros2 bag record (all of the above)
```

| Package | What it is |
|---|---|
| `src/g1_cheer_ui` | Touchscreen GUI. Publishes `/joy` like the Xbox pad, plus `/cheer_ui_event` |
| `controller_patch/` | Patched `g1_gesture_control.cpp` + diff. Goes into your `g1_gestures` package |
| `src/g1_study` | Session launch, researcher cue console, bag analysis |

**Same button map in every condition** (Xbox and touchscreen both go through `JoyHandler`):
Y = wave · X = wings · B = stop (no-op when idle) · A = continue · SELECT+START = gestures on/off.

## 1. Pi setup (once)

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-joy \
  ros-jazzy-rosbag2-storage-mcap python3-colcon-common-extensions python3-yaml \
  python3-pyqt6 python3-pyqt6.qtmultimedia gstreamer1.0-plugins-good gstreamer1.0-libav \
  espeak-ng alsa-utils

sudo cp scripts/99-g1-robot-lan.yaml /etc/netplan/ && sudo chmod 600 /etc/netplan/99-g1-robot-lan.yaml
sudo netplan apply
echo 'source ~/g1_cheer_ws/src/HW_Cheer/scripts/pi_env.sh' >> ~/.bashrc
```

Workspace layout:

```
~/g1_cheer_ws/src/
  HW_Cheer/          this repo
  unitree_ros2/      unitree_hg, unitree_go, unitree_api message packages (cyclonedds_ws/src)
  g1_msgs/           from UNCW-G1-Humanoid-Robot
  g1_gestures/       from UNCW-G1-Humanoid-Robot, with controller_patch/ applied
```

```bash
cd ~/g1_cheer_ws && colcon build --symlink-install && source install/setup.bash
```

## 2. Bring-up checks (arms clear, researcher holding the Unitree remote)

```bash
ros2 topic hz /lowstate                # ~500 Hz: Pi sees the robot
ros2 run g1_gestures g1_gesture_control --ros-args -p gesture_dir:=$G1_GESTURE_DIR
ros2 topic echo /gesture_state         # {"on":false,"fsm":...}
```

Put the robot in the mode that reports fsm 801, then turn gestures on (Xbox SELECT+START, or
`o` in the cue console). `/gesture_state` should show `"on":true,"fsm":801`. Test with the Xbox
pad first, then the touchscreen.

## 3. Running a session

Terminal 1 (one launch per condition):

```bash
ros2 launch g1_study session.launch.py participant:=P07 condition:=C2 order:=BCA
#   C1 = Xbox (joy_node)   C2 = touchscreen   C3 = touchscreen + interruption
#   order letters: A = C1, B = C2, C = C3   phase:=practice|test (default test)
```

It refuses to start unless the participant ID looks like `P07`, the condition and order are
valid, and `gesture_dir` exists. Ctrl-C ends the session and closes the bag.

Terminal 2 (ssh into the Pi is fine):

```bash
ros2 run g1_study cue_console
#   1 wave   2 wings   3 switch->wave   4 switch->wings   s STOP REQUEST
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
| `response_s` | cue → first press that could take effect |
| `started_s` / `completed_s` | cue → robot starts / returns to idle |
| `end_reason` | finished, stopped or not_started |
| `stop_press_s` | transition trials: cue → stop pressed |
| `stop_ack_s` / `robot_rest_s` | interruption: stop press → controller e-stop / arms at rest |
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
  software only; if the Pi crashes the arms stop receiving commands.
- Gestures OFF is a hard exit in the controller. Only switch off with the arms at rest.
- Walk mode and Dances 3/4 are removed from this build.
