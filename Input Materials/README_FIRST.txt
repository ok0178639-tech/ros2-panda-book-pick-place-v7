Full workspace setup and execution

Environment: Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic 8.15.0,
MoveIt 2.12.4, gz_ros2_control 1.2.20, and the official Panda description
and MoveIt configuration packages listed in the software requirements.
Python dependencies: PyYAML, Pillow, NumPy and SciPy.

From the extracted Input Materials directory:

source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_attachment_system robot_book_task --merge-install --symlink-install
source install/setup.bash

Run the complete reference workflow in a newly started isolated scene:

OUTPUT_DIR=/tmp/book_task_run ROBOT_BOOK_ROS_DOMAIN_ID=171 bash robot_book_task_ros2/tools/run_v4_reference_capture.sh

The workflow creates a new temporary build directory by default, builds both
packages, starts an isolated Gazebo transport partition and ROS domain, and
collects the ten core outputs plus required raw evidence. Use an empty output
directory for each independent run. Normal completion stops only its own
process groups. Do not run another ROS graph in the same ROS domain.

The native joint is created only after the approach action completes and
its actual numeric component is confirmed before transport. Release removes
the native joint, followed by an arm retreat and independent settled-state
readbacks. Planning, execution, attachment, collision and readback failures
return a nonzero exit status; a final model position alone is insufficient.

Validate an existing output directory with the recorded raw dependencies:

ros2 run robot_book_task validate_outputs --ros-args -p output_dir:=/tmp/book_task_run

The source hash manifest covers the frozen executable/configuration input
files used for the recorded reference runs. This document provides the full
workspace build commands. Ten core reports and the two raw JSONL dependencies
are required; additional logs and per-phase files are permitted.
