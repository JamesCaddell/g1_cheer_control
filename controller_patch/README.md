# Gesture controller patch (study build)

`g1_gesture_control.cpp` is the patched controller; `g1_gesture_control.patch` is the diff
against the original (`g1_gesture_control.orig.cpp`). Copy the patched file into your existing
`g1_gestures` package (the one with `g1/g1.hpp`, `g1/gestures.hpp`, ruckig and `g1_msgs`):

```bash
cp g1_gesture_control.cpp ~/g1_cheer_ws/src/g1_gestures/src/g1_gesture_control.cpp
# or: cd ~/g1_cheer_ws/src/g1_gestures/src && patch < .../g1_gesture_control.patch
```

Then add `std_msgs` to that package:

```cmake
# CMakeLists.txt
find_package(std_msgs REQUIRED)
ament_target_dependencies(<controller target> ... std_msgs)
```
```xml
<!-- package.xml -->
<depend>std_msgs</depend>
```

## What changed

| Change | Why |
|---|---|
| `is_sim` removed, always `/arm_sdk` | Physical robot only; `/lowcmd` can never be published |
| Joy **B** = stop, no-op when idle | Real stop. Old "press another gesture" stop could *start* a gesture if the last one had finished |
| Joy **X** = wings, **A** = continue | Wings and the Wait-row cue were only on the Unitree remote |
| `/gesture_state` (JSON String, 20 Hz) | GUI busy/ready gating and the study timings |
| `gesture_dir` parameter | CSVs no longer depend on the folder you launch from |
| CSV checks (missing file, < 30 columns, non-numeric) | Used to fail silently or crash the node on `stoi` |
| Joy size guard | Short Joy messages used to read past the end of `buttons` |

Not changed: the wireless-remote bindings, point gestures and Ruckig limits. **Gestures OFF is
still a hard exit** (`ExitCustom(true)` publishes nothing), so switch gestures off only with the
arms at rest, between sessions.

Not compiled in this environment (no ROS / Unitree headers here). First build on the Pi will
show any typo; the changes are small and listed in the .patch.
