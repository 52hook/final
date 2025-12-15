#!/usr/bin/env bash
set -euo pipefail

########################
# 你只需要改这里
########################
PCD_PATH="/home/nvidia/maps/mid360_lab/map.pcd"

INIT_X=1.6
INIT_Y=1.0
INIT_Z=0.0
INIT_YAW=-1.59
INIT_PITCH=0.0
INIT_ROLL=0.0

USE_RVIZ=1
RVIZ_FIXED_FRAME="map"
LIVE_CLOUD_TOPIC="/livox/lidar"
MAP_CLOUD_TOPIC="/localizer/map_cloud"

# 如果你想强制指定某个RViz配置文件，填绝对路径；留空则自动查找
RVIZ_CONFIG_OVERRIDE=""

# 是否启用 EKF
USE_EKF=1
EKF_FREQ=100.0

# 工作空间路径
WS_LIVOX="$HOME/ws_livox"
WS_FASTLIO="$HOME/ws_fastlio2"
WS_MKMINI="$HOME/mkmini_ws"

########################
# 日志
########################
LOG_ROOT="$HOME/mid360_run_logs"
TS="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="${LOG_ROOT}/${TS}"
mkdir -p "$LOG_DIR"
ln -sfn "$LOG_DIR" "${LOG_ROOT}/latest"

source_env() {
cat <<EOF
source /opt/ros/humble/setup.bash
[ -f "${WS_LIVOX}/install/setup.bash" ] && source "${WS_LIVOX}/install/setup.bash"
[ -f "${WS_FASTLIO}/install/setup.bash" ] && source "${WS_FASTLIO}/install/setup.bash"
[ -f "${WS_MKMINI}/install/setup.bash" ] && source "${WS_MKMINI}/install/setup.bash"
EOF
}

run_bg () {
  local name="$1"; shift
  local cmd="$*"
  echo "[RUN] $name: $cmd"
  bash -lc "$(source_env); stdbuf -oL -eL ${cmd}" >"${LOG_DIR}/${name}.log" 2>&1 &
  echo $! > "${LOG_DIR}/${name}.pid"
}

wait_service () {
  local srv="$1"
  local timeout="${2:-25}"
  echo "[WAIT] service: $srv ..."
  local t0; t0=$(date +%s)
  while true; do
    if bash -lc "$(source_env); ros2 service list" | grep -q "$srv"; then
      echo "[OK] service ready: $srv"
      return 0
    fi
    if [ $(( $(date +%s) - t0 )) -ge "$timeout" ]; then
      echo "[WARN] timeout waiting: $srv"
      return 1
    fi
    sleep 0.5
  done
}

cleanup () {
  echo "[STOP] killing all processes..."
  for f in "${LOG_DIR}"/*.pid; do
    [ -e "$f" ] || continue
    pid="$(cat "$f" || true)"
    kill "$pid" 2>/dev/null || true
  done
  sleep 1
  for f in "${LOG_DIR}"/*.pid; do
    [ -e "$f" ] || continue
    pid="$(cat "$f" || true)"
    kill -9 "$pid" 2>/dev/null || true
  done
  echo "[STOP] done."
}
trap cleanup INT TERM

find_rviz_cfg () {
  # 1) 用户强制指定
  if [ -n "${RVIZ_CONFIG_OVERRIDE}" ] && [ -f "${RVIZ_CONFIG_OVERRIDE}" ]; then
    echo "${RVIZ_CONFIG_OVERRIDE}"
    return 0
  fi

  # 2) 常见安装位置优先
  local cand
  for cand in \
    "${WS_MKMINI}/install/localizer/share/localizer/rviz/localizer.rviz" \
    "${WS_MKMINI}/install/yhs_chassis_description/share/yhs_chassis_description/rviz/localizer.rviz" \
    "${WS_MKMINI}/install/yhs_chassis_description/share/yhs_chassis_description/rviz/rviz.rviz" \
    "${WS_MKMINI}/install/localizer/share/localizer/rviz/rviz.rviz"
  do
    if [ -f "$cand" ]; then
      echo "$cand"
      return 0
    fi
  done

  # 3) 再用 find 兜底（限制深度，避免太慢）
  local found
  found="$(find "${WS_MKMINI}" -maxdepth 6 -type f \( -name "localizer.rviz" -o -name "rviz.rviz" \) 2>/dev/null | head -n 1 || true)"
  if [ -n "$found" ] && [ -f "$found" ]; then
    echo "$found"
    return 0
  fi

  return 1
}

echo "===================================="
echo "OneKey Bringup (方案A-硬编码静态桥):"
echo "  Livox + localizer + chassis + URDF + static TF(body->base_link)"
echo "  + tf_to_pose + imu_cov_fix + pose_to_posecov(你已改) + EKF + body_fused TF"
echo "Logs: ${LOG_DIR} (symlink: ${LOG_ROOT}/latest)"
echo "===================================="

# 0) CAN
if ! sudo -n true 2>/dev/null; then
  echo "[WARN] sudo免密不可用：如CAN没起来，请手动执行一次："
  echo "  sudo ip link set can0 down"
  echo "  sudo ip link set can0 type can bitrate 500000"
  echo "  sudo ip link set can0 up"
else
  sudo ip link set can0 down 2>/dev/null || true
  sudo ip link set can0 type can bitrate 500000 2>/dev/null || true
  sudo ip link set can0 up 2>/dev/null || true
fi

# 1) 底盘驱动（/chassis_info_fb /odom）
run_bg "01_can_control" "ros2 launch yhs_can_control yhs_can_control.launch.py"

# 2) URDF（robot_state_publisher）
run_bg "02_urdf" "ros2 launch yhs_chassis_description MK-mini.launch.py use_rviz:=False"

# 3) Livox MID360
run_bg "03_livox" "ros2 launch livox_ros_driver2 msg_MID360_launch.py"

# 4) localizer
run_bg "04_localizer" "ros2 launch localizer localizer_launch.py"

# 5) relocalize + check
wait_service "/localizer/relocalize" 30 || true
bash -lc "$(source_env); ros2 service call /localizer/relocalize interface/srv/Relocalize \
\"{pcd_path: '${PCD_PATH}', x: ${INIT_X}, y: ${INIT_Y}, z: ${INIT_Z}, yaw: ${INIT_YAW}, pitch: ${INIT_PITCH}, roll: ${INIT_ROLL}}\" " \
> "${LOG_DIR}/05_relocalize.log" 2>&1 || true
echo "[OK] relocalize called"

wait_service "/localizer/relocalize_check" 30 || true
bash -lc "$(source_env); ros2 service call /localizer/relocalize_check interface/srv/IsValid \"{code: 0}\" " \
> "${LOG_DIR}/06_relocalize_check.log" 2>&1 || true
echo "[OK] relocalize_check called"

# 6) 持续 enable（保持接管）
run_bg "07_io_enable" "ros2 topic pub -r 10 /io_cmd yhs_can_interfaces/msg/IoCmd \"{io_cmd_enable: true}\""

# 7) ★硬编码发布 body->base_link 静态桥（固定值）
run_bg "08_static_body_to_base" \
"ros2 run tf2_ros static_transform_publisher \
 -0.636811 -0.004732 -0.532454 \
 -0.000320 -0.006276 0.000181 0.999980 \
 body base_link"

# 8) TF -> PoseStamped（/vehicle_pose）
run_bg "09_tf_to_pose" "python3 ${WS_MKMINI}/scripts/tf_to_pose.py"

# 9) IMU cov（/livox/imu -> /imu/data）
run_bg "10_imu_cov_fix" "python3 ${WS_MKMINI}/scripts/imu_cov_fix.py --ros-args \
  -p in_topic:=/livox/imu -p out_topic:=/imu/data"

# 10) ICP pose cov（/vehicle_pose -> /vehicle_pose_cov，按你脚本内部参数）
run_bg "11_pose_to_posecov" "python3 ${WS_MKMINI}/scripts/pose_to_posecov.py"

# 11) EKF + 输出
if [ "$USE_EKF" = "1" ]; then
  if ! bash -lc "$(source_env); ros2 pkg executables robot_localization 2>/dev/null | grep -q ekf_node"; then
    echo "[WARN] robot_localization 未安装，跳过EKF："
    echo "  sudo apt update && sudo apt install -y ros-humble-robot-localization"
  else
    EKF_YAML="${LOG_DIR}/ekf.yaml"
    cat >"$EKF_YAML" <<EOF
ekf_filter_node:
  ros__parameters:
    frequency: ${EKF_FREQ}
    sensor_timeout: 0.2
    two_d_mode: true
    publish_tf: false

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: map

    odom0: /odom
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, true,
                   false, false, false]
    odom0_queue_size: 10

    imu0: /imu/data
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,
                  false, false, false]
    imu0_queue_size: 50
    imu0_remove_gravitational_acceleration: true

    pose0: /vehicle_pose_cov
    pose0_config: [true,  true,  false,
                   false, false, true,
                   false, false, false,
                   false, false, false,
                   false, false, false]
    pose0_queue_size: 10
EOF

    run_bg "12_ekf" "ros2 run robot_localization ekf_node --ros-args --params-file ${EKF_YAML}"

    run_bg "13_filtered_odom_to_pose" "python3 ${WS_MKMINI}/scripts/filtered_odom_to_pose.py --ros-args \
      -p in_topic:=/odometry/filtered -p out_topic:=/vehicle_pose_fused"

    run_bg "14_odom_to_tf" "python3 ${WS_MKMINI}/scripts/odom_to_tf.py --ros-args \
      -p in_topic:=/odometry/filtered -p parent_frame:=map -p child_frame:=body_fused -p use_now_stamp:=True"
  fi
fi

# 12) RViz（不再生成 onekey_view.rviz；直接加载你已有的 rviz 配置）
if [ "$USE_RVIZ" = "1" ] && command -v rviz2 >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
  if RVIZ_CFG_FOUND="$(find_rviz_cfg)"; then
    echo "[RVIZ] using existing config: ${RVIZ_CFG_FOUND}"
    run_bg "15_rviz" "rviz2 -d ${RVIZ_CFG_FOUND}"
  else
    echo "[RVIZ] no config found, start empty rviz2 (you can load config manually)"
    run_bg "15_rviz" "rviz2"
  fi
else
  echo "[INFO] RViz not started (USE_RVIZ=${USE_RVIZ}, DISPLAY=${DISPLAY:-none})"
fi

echo "===================================="
echo "[OK] Started. Logs: ${LOG_DIR}"
echo "关键自检（新终端执行）："
echo "  ros2 run tf2_ros tf2_echo body base_link"
echo "  ros2 topic hz /odometry/filtered"
echo "  ros2 run tf2_ros tf2_echo map body_fused"
echo "===================================="

while true; do sleep 1; done

