# robot_book_task ROS2 package

This package provides the executable perception, planning, attachment, and
runtime-verification components for the submitted robot book retrieval task.

The validator checks only public inputs. It must not require or load ground-truth
poses, reference trajectories, private evaluator files, official errors, or
official pass/fail values.

Build:
```bash
colcon build --packages-select robot_book_task
source install/setup.bash
```

Run input validation:
```bash
ros2 launch robot_book_task validate_inputs.launch.py input_dir:=/path/to/inputs
```

The submitted package includes:

- MoveIt 2 Panda planning and execution
- Camera image-frame normalization and target-book detection
- Gazebo launch/spawn configuration for the task scene
- Camera-to-base target-pose transformation
- Trajectory export with 0.01-second sampling and the public fifteen-column CSV contract, including positions and velocities
- Pick/place motion and gripper command sequence
- Runtime input/output validation

The public shelf layout defines row numbering from bottom to top and column
numbering from left to right. Slot poses are derived at runtime from that
layout and the task requirements. The execution path uses a Gazebo-native
runtime fixed joint between `panda::panda_link7` and `book_017::link`. At
attachment, the plugin creates that joint from the measured grasp pose; during
transport gravity and collision remain enabled and no target-pose stream,
external velocity, or set-pose operation drives the book. At release, only the
fixed joint is removed and the same Gazebo entity remains under gravity. The
verifier is read-only and checks independent Gazebo model state plus a two-
second post-release stability window; it never deletes or respawns the book.

The generated output contract has ten core files: `detection_result.json`,
`target_pose_world.json`, `planned_trajectory.csv`,
`planned_place_trajectory.csv`, `execution_report.json`,
`attachment_events.json`, `joint_state_motion_evidence.json`,
`collision_audit.json`, `physical_placement_verification.json`, and
`runtime_evidence.json`. The raw JSONL files specified in `inputs/README.md`
are required evidence dependencies. Per-phase action and joint-state files,
planning evidence and process logs are supplementary.
The final pose and runtime logs are generated outputs and are intentionally
excluded from the public input package.

Execution is required through the `FollowJointTrajectory` action specified in
`inputs/task_requirements.yaml`. A topic-only trajectory publication is not
accepted. Runtime evidence must include action result, timestamped joint-state
readback, attach/detach transitions, persistent entity identity, collision
audit, and post-release model-state readback.

For a clean Jazzy reference run, use
`tools/run_v4_reference_capture.sh`. It fails closed when MoveIt's
`/move_action` is unavailable and never creates a synthetic reference result.
