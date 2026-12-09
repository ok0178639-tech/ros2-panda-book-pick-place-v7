#!/usr/bin/env bash
set -eo pipefail

PACKAGE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INPUT_DIR="${PACKAGE_DIR}/../inputs"
OUTPUT_DIR="${OUTPUT_DIR:-${PACKAGE_DIR}/outputs/reference_v4}"
mkdir -p "${OUTPUT_DIR}"

source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID="${ROBOT_BOOK_ROS_DOMAIN_ID:-171}"
export ROBOT_BOOK_RUNTIME_DIR="$(mktemp -d /tmp/book_sim_runtime.XXXXXX)"
export GZ_PARTITION="$(basename "${ROBOT_BOOK_RUNTIME_DIR}")"
# WSL can retain Fast-DDS shared-memory port locks after a crashed Gazebo
# process.  UDP transport keeps the ROS graph deterministic across clean runs.
export RMW_FASTRTPS_USE_SHM=0
cd "${PACKAGE_DIR}"
RUN_BUILD_ROOT="${RUN_BUILD_ROOT:-$(mktemp -d /tmp/book_run_build.XXXXXX)}"
if [[ "${REUSE_VERIFIED_BUILD:-0}" != 1 ]]; then
  colcon --log-base "${RUN_BUILD_ROOT}/log" build --base-paths "${PACKAGE_DIR}" "${PACKAGE_DIR}/../robot_attachment_system" --build-base "${RUN_BUILD_ROOT}/build" --install-base "${RUN_BUILD_ROOT}/install" --merge-install --symlink-install
fi
set +u
source "${RUN_BUILD_ROOT}/install/setup.bash"
set -u
ros2 launch robot_book_task validate_inputs.launch.py input_dir:="${INPUT_DIR}"

cleanup() {
  local status=$?
  if [[ "${KEEP_SIM_ON_FAILURE:-0}" == 1 && "${status}" != 0 ]]; then
    {
      printf 'source %q\n' "${RUN_BUILD_ROOT}/install/setup.bash"
      printf 'export ROS_DOMAIN_ID=%q\n' "${ROS_DOMAIN_ID}"
      printf 'export GZ_PARTITION=%q\n' "${GZ_PARTITION}"
      printf 'export ROBOT_BOOK_RUNTIME_DIR=%q\n' "${ROBOT_BOOK_RUNTIME_DIR}"
      printf 'export OUTPUT_DIR=%q\n' "${OUTPUT_DIR}"
      printf 'export BOOK_RUN_PROCESS_GROUPS=%q\n' "${AUDIT_PID:-} ${PERCEPTION_PID:-} ${TRANSFORM_PID:-} ${SLOT_PID:-} ${MOVEIT_PID:-} ${SCENE_PID:-} ${GZ_PID:-}"
    } > "${OUTPUT_DIR}/runtime_context.env"
    echo 'Diagnostic simulation preserved; runtime_context.env records its isolated context.'
    return
  fi
  for pid in "${AUDIT_PID:-}" "${PERCEPTION_PID:-}" "${TRANSFORM_PID:-}" "${SLOT_PID:-}" "${MOVEIT_PID:-}" "${SCENE_PID:-}" "${GZ_PID:-}"; do
    [[ -z "${pid}" ]] || kill -- "-${pid}" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

setsid ros2 launch robot_book_task library_scene_jazzy.launch.py \
  scene:="${INPUT_DIR}/library_scene_jazzy.sdf" \
  robot_urdf:="${INPUT_DIR}/robot_description/panda_sim_jazzy.urdf" \
  robot_resource_path:="${INPUT_DIR}/robot_description" \
  ros_domain_id:="${ROS_DOMAIN_ID}" start_gazebo:=false \
  output_dir:="${OUTPUT_DIR}" &
SCENE_PID=$!
for _ in $(seq 1 30); do
  [[ -s "${ROBOT_BOOK_RUNTIME_DIR}/world.sdf" ]] && break
  sleep 1
done
[[ -s "${ROBOT_BOOK_RUNTIME_DIR}/world.sdf" ]] || { echo 'ERROR: Gazebo scene preparation failed.' >&2; exit 2; }
export GZ_SIM_RESOURCE_PATH="${INPUT_DIR}/robot_description"
GZ_VENDOR_LIBS=""
for vendor_lib in /opt/ros/jazzy/opt/*_vendor/lib; do
  GZ_VENDOR_LIBS="${GZ_VENDOR_LIBS}:${vendor_lib}"
done
export GZ_SIM_SYSTEM_PLUGIN_PATH="${RUN_BUILD_ROOT}/install/lib:/opt/ros/jazzy/opt/gz_sim_vendor/lib:/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins:/opt/ros/jazzy/lib"
export LD_LIBRARY_PATH="${GZ_VENDOR_LIBS}:/opt/ros/jazzy/lib:${RUN_BUILD_ROOT}/install/lib:${LD_LIBRARY_PATH:-}"
# Start the authoritative Gazebo/ros2_control system normally.  The generated
# SDF no longer includes the zero-initializing standalone joint controllers.
setsid /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz sim -s -r --headless-rendering "${ROBOT_BOOK_RUNTIME_DIR}/world.sdf" \
  >"${OUTPUT_DIR}/gazebo.log" 2>&1 &
GZ_PID=$!
sleep 35
kill -0 "${GZ_PID}" || { echo 'Gazebo exited during startup; see gazebo.log' >&2; exit 5; }
if [[ "${CAPTURE_OBSERVATION_ONLY:-0}" == 1 ]]; then
  python3 -m robot_book_task.capture_observation --ros-args -p output_dir:="${OUTPUT_DIR}"
  exit 0
fi
# Activate the physical controllers before perception and planning.
for _ in $(seq 1 3); do
  if ros2 run controller_manager spawner panda_arm_controller \
    --controller-manager /controller_manager --controller-manager-timeout 120 \
    --service-call-timeout 120 --switch-timeout 120; then
    break
  fi
  sleep 5
done
for _ in $(seq 1 3); do
  if ros2 run controller_manager spawner joint_state_broadcaster \
    --controller-manager /controller_manager --controller-manager-timeout 120 \
    --service-call-timeout 120 --switch-timeout 120; then
    break
  fi
  sleep 5
done
setsid ros2 launch robot_book_task move_group_only_jazzy.launch.py >"${OUTPUT_DIR}/move_group.log" 2>&1 &
MOVEIT_PID=$!
moveit_ready=0
for _ in $(seq 1 90); do
  if timeout 8 ros2 action list 2>/dev/null | grep '/move_action' >/dev/null; then
    moveit_ready=1
    break
  fi
  sleep 2
done

setsid ros2 launch robot_book_task perception.launch.py \
  image_path:="${INPUT_DIR}/target_book_images/frame_0000.png" \
  intrinsics_file:="${INPUT_DIR}/camera_intrinsics.yaml" \
  calibration_file:="${INPUT_DIR}/camera_to_base.yaml" \
  output_dir:="${OUTPUT_DIR}" &
PERCEPTION_PID=$!
setsid ros2 run robot_book_task transform_target_pose --ros-args \
  -p calibration_file:="${INPUT_DIR}/camera_to_base.yaml" \
  -p output_dir:="${OUTPUT_DIR}" &
TRANSFORM_PID=$!
setsid ros2 run robot_book_task resolve_slot_pose --ros-args \
  -p requirements_file:="${INPUT_DIR}/task_requirements.yaml" \
  -p slot_layout_file:="${INPUT_DIR}/slot_layout.yaml" \
  -p output_dir:="${OUTPUT_DIR}" &
SLOT_PID=$!
sleep 3
if [[ "${moveit_ready}" != 1 ]] && ! timeout 8 ros2 action list 2>/dev/null | grep '/move_action' >/dev/null; then
  echo 'ERROR: MoveIt /move_action is unavailable; no reference result will be fabricated.' >&2
  exit 2
fi
for _ in $(seq 1 30); do
  [[ -s "${OUTPUT_DIR}/target_pose_world.json" ]] && break
  sleep 2
done
if [[ ! -s "${OUTPUT_DIR}/target_pose_world.json" ]]; then
  echo 'ERROR: perception/transform did not produce target_pose_world.json.' >&2
  exit 3
fi
plan_ok=0
for _ in $(seq 1 5); do
  if ros2 run robot_book_task plan_panda_trajectory --ros-args \
    -p output_dir:="${OUTPUT_DIR}" \
    -p target_pose_file:="${OUTPUT_DIR}/target_pose_world.json"; then
    plan_ok=1
    break
  fi
  sleep 8
done
[[ "${plan_ok}" == 1 ]] || { echo 'ERROR: pickup planning did not complete.' >&2; exit 3; }
controller_ready=0
for _ in $(seq 1 60); do
  if timeout 8 ros2 control list_controllers -c /controller_manager 2>/dev/null | grep 'panda_arm_controller' | grep 'active' >/dev/null; then
    controller_ready=1
    break
  fi
  sleep 2
done
[[ "${controller_ready}" == 1 ]] || { echo 'ERROR: panda_arm_controller did not become active.' >&2; exit 4; }
sleep 3
ros2 run robot_book_task execute_gz_trajectory --ros-args \
  -p trajectory_file:="${OUTPUT_DIR}/planned_trajectory.csv" \
  -p output_dir:="${OUTPUT_DIR}"
sleep 2
ros2 topic pub --once /panda/gripper/attach std_msgs/msg/Empty "{}"
attachment_confirmed=0
for _ in $(seq 1 15); do
  if grep -q '"event": "attach"' "${OUTPUT_DIR}/attachment_events.json" 2>/dev/null; then
    attachment_confirmed=1
    break
  fi
  sleep 1
done
[[ "${attachment_confirmed}" == 1 ]] || { echo 'Native attachment not confirmed; transport stopped.' >&2; exit 7; }
place_ok=0
for _ in $(seq 1 3); do
  if ros2 run robot_book_task plan_place_trajectory --ros-args \
    -p slot_pose_file:="${OUTPUT_DIR}/slot_pose_world.json" \
    -p start_trajectory_file:="${OUTPUT_DIR}/planned_trajectory.csv" \
    -p output_dir:="${OUTPUT_DIR}"; then
    place_ok=1
    break
  fi
done
[[ "${place_ok}" == 1 ]] || { echo 'No validated transport plan; execution stopped.' >&2; exit 6; }
ros2 run robot_book_task execute_gz_trajectory --ros-args \
  -p trajectory_file:="${OUTPUT_DIR}/planned_place_trajectory.csv" \
  -p output_dir:="${OUTPUT_DIR}"
sleep 3
ros2 topic pub --once /panda/gripper/detach std_msgs/msg/Empty "{}"
sleep 2
ros2 run robot_book_task plan_place_trajectory --ros-args \
  -p retreat:=true -p output_dir:="${OUTPUT_DIR}"
ros2 run robot_book_task execute_gz_trajectory --ros-args \
  -p trajectory_file:="${OUTPUT_DIR}/planned_retreat_trajectory.csv" \
  -p output_dir:="${OUTPUT_DIR}"
sleep 5
ros2 run robot_book_task verify_physical_placement --ros-args \
  -p requirements_file:="${INPUT_DIR}/task_requirements.yaml" \
  -p slot_layout_file:="${INPUT_DIR}/slot_layout.yaml" \
  -p scene_file:="${INPUT_DIR}/library_scene_jazzy.sdf" \
  -p output_dir:="${OUTPUT_DIR}"
echo 'Complete detection, pickup, native attachment, transport, release, and independent verification succeeded.'
echo "Output directory: ${OUTPUT_DIR}"
