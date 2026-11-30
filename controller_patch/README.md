# Gesture controller patch (for the UNCW-G1-Humanoid-Robot repo)

HW_Cheer does not build or run the controller. It sends `sensor_msgs/Joy` over DDS to
`g1_gesture_control`, which lives in **UNCW-G1-Humanoid-Robot** (`src/g1_gestures`) and runs on
the G1 (`unitree@192.168.123.164`, deployed with `g1_deploy.sh`).

This folder is the change to propose for that repo. Checked against
`UNCW-G1-Humanoid-Robot-main/src/g1_gestures/src/g1_gesture_control.cpp` (same file).

```bash
cd UNCW-G1-Humanoid-Robot/src/g1_gestures/src
patch < /path/to/HW_Cheer/controller_patch/g1_gesture_control.patch
```

No package.xml changes are needed: `std_msgs` and `unitree_api` are already dependencies.

**Walking node.** Copy `g1_joy_loco.cpp` into `src/g1_gestures/src/` and apply the CMake patch:

```bash
cp g1_joy_loco.cpp UNCW-G1-Humanoid-Robot/src/g1_gestures/src/
cd UNCW-G1-Humanoid-Robot && patch -p1 < /path/to/HW_Cheer/controller_patch/CMakeLists.patch
```

Run on the G1 with the gestures folder set explicitly:

```bash
ros2 run g1_gestures g1_gesture_control --ros-args \
  -p gesture_dir:=/home/unitree/UNCW-G1-Humanoid-Robot/gestures
```

Walking, in a second terminal on the G1 (robot standing in locomotion mode):

```bash
ros2 run g1_gestures g1_joy_loco --ros-args -p max_vx:=0.15 -p max_vyaw:=0.3   # first tests
```

| `g1_joy_loco` parameter | Default | Meaning |
|---|---|---|
| `max_vx` / `max_vx_back` | 0.3 / 0.2 m/s | forward / backward speed at full stick |
| `max_vyaw` | 0.5 rad/s | turn speed at full stick |
| `max_vy` | 0.0 | sidestep (off) |
| `cmd_duration` | 0.5 s | each command expires; robot stops if commands stop |
| `joy_timeout` | 0.3 s | no Joy for this long → stop |
| `deadman_button` / `stop_button` | 9 (LB) / 1 (B) | |
| `block_while_gesturing` | true | no walking while `/gesture_state` busy |

It publishes velocity requests (api_id 7105) straight to `/api/sport/request` without waiting
for a reply, like `g1_lower/src/loco_client_test.cpp`; `LocoClient::Call` blocks up to 5 s per
call. Stop is sent 3 times because requests aren't acknowledged.

## What changed

| Change | Why |
|---|---|
| `is_sim` removed, always `/arm_sdk` | Physical robot only; `/lowcmd` can never be published |
| Joy **B** = stop, no-op when idle | Real stop. Old "press another gesture" stop could *start* a gesture if the last one had finished |
| Joy **X** = wings, **A** = continue | Wings and the Wait-row cue were only on the Unitree remote |
| `/gesture_state` (JSON `std_msgs/String`, 20 Hz) | The Pi GUI's ready gating and the study timings |
| `gesture_dir` parameter (default `gestures`) | CSVs no longer depend on the folder you launch from |
| CSV checks (missing file, < 30 columns, non-numeric) | Used to fail silently or crash the node on `stoi` |
| Joy size guard | Short Joy messages used to read past the end of `buttons` |

Not changed: the wireless-remote bindings, point gestures and Ruckig limits. **Gestures OFF is
still a hard exit** (`ExitCustom(true)` publishes nothing), so switch gestures off only with the
arms at rest, between sessions.

## Without the patch

The Pi still works for Wave (Y) and the point gestures, but there is no wings or dedicated stop
on Joy and no `/gesture_state`. Launch the GUI with `require_state:=false`; START is then never
gated and the analysis can't measure start/finish/stop times.

Not compiled in this environment (no ROS / Unitree headers here); build it on the G1 first.
