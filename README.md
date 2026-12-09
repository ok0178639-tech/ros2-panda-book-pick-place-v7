# ROS 2 Panda Book Pick and Place — V7

Panda manipulation task using RGB perception, calibrated frame transforms,
MoveIt planning, Gazebo physics and ros2_control trajectory actions.
The task is to identify a book, pick it up, move it to its shelf slot,
release it, withdraw the gripper and independently verify the settled state.

## Contents

- `Input Materials/`: extracted, frozen public input archive, including the
  scene, camera calibration, RGB observation, ROS package and attachment code.
- `evaluator/`: independent evidence checker and fault-injection checks.
- `submission/`: exact V7 submission artifacts and their SHA-256 manifest.
  Field 6 is the MP4 recording; field 11 is the input ZIP; field 12 is the
  reference-output and evaluation-dependencies ZIP.
- `submission/Submission_Text_EN.txt`: questionnaire text as packaged.
- `DRIVE_LINKS.txt`: current field 13 links.

The reference ZIP contains both a fresh-build run and a fresh-scene replay,
raw state/contact records, action feedback, numeric entity identities,
attachment/release transitions, independent final Gazebo pose readbacks,
build logs and installed package revisions. Keep reference results separate
from the inputs given to a task-solving agent.

## Environment

Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, MoveIt 2.12.4,
gz_ros2_control 1.2.20, ros_gz 1.0.25 and Python 3.12.
The recorded environment uses WSL2 on Windows 11. No physical robot is required.
Refer to the input README and package launch/configuration files for setup.

## Inspect the reference evidence

From this repository root, extract the reference ZIP without overwriting
the public input directory:

```bash
python3 -m zipfile -e submission/data_upload_12_Reference_Output_and_Evaluation_Dependencies_V7.zip reproduced
source /opt/ros/jazzy/setup.bash
python3 evaluator/check_book_evidence.py "$PWD" "$PWD/reproduced/Reference Output and Evaluation Dependencies"
python3 evaluator/check_book_evidence.py "$PWD" "$PWD/reproduced/Reference Output and Evaluation Dependencies/fresh_build_run"
```

The checker recomputes acceptance from raw observations, including joint
attachment invariance, per-step contact coverage, persistent entity identity,
action results and final placement errors. A native physical fixed joint at
the measured grasp is an explicitly allowed simplification. Book teleportation,
replacement, gravity/collision disabling and independent book actuation are
not allowed.

## Recorded local results

Both packaged runs passed local independent evidence checks. The fresh-build
run audited 3,312 physics windows; the replay audited 5,474. Neither recorded
forbidden contacts. Final position errors were approximately 0.000242 m and
0.001879 m respectively, within the 0.02 m task tolerance, with post-release
settling observed for more than two simulation seconds.
These are local verification results; external review acceptance is not claimed.

Do not redistribute third-party dependencies under an assumed project license.
Install them through their official packages and retain their original licenses.
