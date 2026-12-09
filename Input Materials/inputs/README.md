# Public Input Materials

Public inputs include the scene, camera data, camera intrinsics, camera-to-base transform, task requirements, target images, book identity metadata, and robot description.

Shelf slots are identified by row and column. Rows are numbered from bottom to top; columns are numbered from left to right. Slot centers must be computed from the public shelf geometry and the declared book-clearance rules. The public input package intentionally does not contain a final target pose.

The solver must identify book_017 from camera data and locate shelf_slot_02_04 from visible scene geometry and public slot naming. Public inputs must not contain reference book or slot poses. The solver must output measured poses only.

Units: metres for positions, radians for joint angles, quaternion order x,y,z,w.

The target-book input is a single RGB observation (`target_book_images/frame_0000.png`), not a time series. Redundant byte-identical frame copies are intentionally absent.

The observation was captured from the public `library_scene_jazzy.sdf` camera.
The camera pose, optical frame, image size, and intrinsics are recorded in
`camera_observation_manifest.yaml`; the same pose is also represented by
`camera_to_base.yaml` and the launch-time TF publisher. This manifest contains
no target book pose or shelf-slot answer. The image is used for identification
and image-space measurement; the solver must transform the measured pose using
the public calibration.

Ten required core output files (additional raw evidence and logs are required):

* `detection_result.json`
* `target_pose_world.json`
* `planned_trajectory.csv`
* `planned_place_trajectory.csv`
* `execution_report.json`
* `attachment_events.json`
* `joint_state_motion_evidence.json`
* `collision_audit.json`
* `physical_placement_verification.json`
* `runtime_evidence.json`

`planned_trajectory.csv` must be UTF-8 CSV with the columns
`time_sec,panda_joint1,panda_joint2,panda_joint3,panda_joint4,panda_joint5,panda_joint6,panda_joint7,panda_joint1_velocity_rad_s,panda_joint2_velocity_rad_s,panda_joint3_velocity_rad_s,panda_joint4_velocity_rad_s,panda_joint5_velocity_rad_s,panda_joint6_velocity_rad_s,panda_joint7_velocity_rad_s`.
Time is in seconds, joint positions are in radians, and samples are spaced by
0.01 seconds.

Both trajectory CSVs use this same fifteen-column contract. Velocity units are
radians per second. Preserve actual action feedback and per-phase joint-state
samples in the execution and joint-state JSON files. A post-release retreat
may have an additional trajectory and action phase. Preserve original Gazebo
pose messages in `raw/gazebo_model_pose_readbacks.jsonl` and numeric entity,
native-joint, contact-frame and actual TF samples in
`raw/runtime_state_samples.jsonl`. These raw files are required dependencies
for the ten core reports; success flags alone never establish a pass.

The final slot center is the shelf support top plus half the upright book
height. `release_clearance_m` is a planning approach offset only. The released
book must settle under gravity, without gripper contact, within the 0.02 m
position and 5 degree orientation tolerances for at least two simulation
seconds. Native fixed-joint attachment is an allowed grasp simplification;
kinematic book following, set-pose, gravity disabling and independent book
actuation are forbidden. Before lift, source-support contact is permitted.
Support contact after the book moves more than 0.003 m from its grasped source
position is forbidden. Missing physics-step contact components or windows
are incomplete evidence, including during a zero-contact interval.

The trajectory must be executed through the public
`control_msgs/action/FollowJointTrajectory` action named in
`task_requirements.yaml`; publishing a `JointTrajectory` topic is not an
acceptable substitute. The final report must include the action result,
timestamped joint-state readback, attach/detach events, persistent
`book_017` identity, an along-path collision audit, and post-release Gazebo
model-state readback. The initial Panda base must be collision-free with the
bookshelf, and book collision geometry must remain enabled except for the
explicit gripper-contact allowance during attachment.
