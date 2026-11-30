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

No CMake / package.xml changes are needed: `std_msgs` is already a dependency of `g1_gestures`.

Run on the G1 with the gestures folder set explicitly:

```bash
ros2 run g1_gestures g1_gesture_control --ros-args \
  -p gesture_dir:=/home/unitree/UNCW-G1-Humanoid-Robot/gestures
```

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
