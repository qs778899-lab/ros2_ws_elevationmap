#!/usr/bin/env bash
set -euo pipefail

# End-to-end real-chain check for MID360 -> elevation_mapping_cupy.
# Outputs:
#   - rosbag2:   /home/unitree/ros2_ws/artifacts/real_chain_<ts>/
#   - logs:      /home/unitree/ros2_ws/artifacts/logs_<ts>/
#   - optional:  /home/unitree/ros2_ws/artifacts/real_chain_<ts>.mp4

WS="/home/unitree/ros2_ws"
ART_DIR="${WS}/artifacts"
TS="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="${ART_DIR}/logs_${TS}"
BAG_DIR="${ART_DIR}/real_chain_${TS}"
VIDEO_FILE="${ART_DIR}/real_chain_${TS}.mp4"
RECORD_SECONDS="${RECORD_SECONDS:-5}"
MAP_VIDEO_SCALE="${MAP_VIDEO_SCALE:-4}"
PC_VIDEO_SIZE="${PC_VIDEO_SIZE:-960}"
MAP_VIDEO_Z_MIN="${MAP_VIDEO_Z_MIN:--0.4}"
MAP_VIDEO_Z_MAX="${MAP_VIDEO_Z_MAX:-0.8}"

mkdir -p "${ART_DIR}" "${LOG_DIR}"

set +u
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
set -u

LIVOX_CFG="${WS}/src/livox_ros_driver2/config/MID360_config.json"
if [[ ! -f "${LIVOX_CFG}" ]]; then
  echo "[ERR] Missing Livox config: ${LIVOX_CFG}"
  exit 1
fi

if [[ ! -f "${WS}/src/elevation_mapping_cupy/elevation_mapping_cupy/config/setups/menzi/base_livox_mid360.yaml" ]]; then
  echo "[ERR] Missing mapping config base_livox_mid360.yaml"
  exit 1
fi

declare -a PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do
    kill "${p}" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT

echo "[1/7] Launch livox_ros_driver2_node as PointCloud2 (xfer_format=0)..."
ros2 run livox_ros_driver2 livox_ros_driver2_node \
  --ros-args \
  -p xfer_format:=0 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p publish_freq:=10.0 \
  -p output_data_type:=0 \
  -p frame_id:=livox_frame \
  -p user_config_path:="${LIVOX_CFG}" \
  > "${LOG_DIR}/livox.log" 2>&1 &
PIDS+=("$!")
sleep 2

echo "[2/7] Wait for /livox/lidar topic..."
ok=0
for _ in $(seq 1 20); do
  if ros2 topic list | grep -qx '/livox/lidar'; then
    ok=1
    break
  fi
  sleep 1
done
if [[ "${ok}" -ne 1 ]]; then
  echo "[ERR] /livox/lidar not found. Check ${LOG_DIR}/livox.log"
  exit 2
fi

tp="$(ros2 topic type /livox/lidar || true)"
echo "      /livox/lidar type: ${tp}"
if [[ "${tp}" != "sensor_msgs/msg/PointCloud2" ]]; then
  echo "[ERR] /livox/lidar type is not sensor_msgs/msg/PointCloud2."
  echo "      Mapping requires PointCloud2. Check Livox xfer_format."
  exit 3
fi

echo "[3/7] Launch elevation_mapping_cupy with livox config..."
CORE_CFG="${WS}/install/elevation_mapping_cupy/share/elevation_mapping_cupy/config/core/core_param.yaml"
ROBOT_CFG="${WS}/src/elevation_mapping_cupy/elevation_mapping_cupy/config/setups/menzi/base_livox_mid360.yaml"
if [[ ! -f "${CORE_CFG}" ]]; then
  echo "[ERR] Missing core cfg: ${CORE_CFG}"
  exit 4
fi
if [[ ! -f "${ROBOT_CFG}" ]]; then
  echo "[ERR] Missing robot cfg: ${ROBOT_CFG}"
  exit 4
fi

ros2 run elevation_mapping_cupy elevation_mapping_node.py \
  --ros-args \
  --params-file "${CORE_CFG}" \
  --params-file "${ROBOT_CFG}" \
  > "${LOG_DIR}/elevation_mapping.log" 2>&1 &
PIDS+=("$!")
sleep 4

echo "[4/7] Wait for elevation map output topic..."
map_topic=""
ok=0
for _ in $(seq 1 20); do
  map_topic="$(ros2 topic list | awk '/\/elevation_mapping(_node)?\/elevation_map_raw$/ {print $1; exit}')"
  if [[ -n "${map_topic}" ]]; then
    ok=1
    break
  fi
  sleep 1
done
if [[ "${ok}" -ne 1 ]]; then
  echo "[ERR] elevation_map_raw topic not found. Check ${LOG_DIR}/elevation_mapping.log"
  exit 4
fi
echo "      map topic: ${map_topic}"

echo "[5/7] Sample rate (8s)..."
timeout 8 ros2 topic hz /livox/lidar | tee "${LOG_DIR}/hz_livox.txt" || true
timeout 8 ros2 topic hz "${map_topic}" | tee "${LOG_DIR}/hz_map.txt" || true

echo "[6/7] Confirm one map message..."
if ! timeout 10 ros2 topic echo "${map_topic}" --once > "${LOG_DIR}/map_once.txt" 2>&1; then
  echo "[ERR] Failed to receive one ${map_topic} message in time."
  echo "      This run is not considered a valid real elevation-mapping chain."
  exit 6
fi

echo "[7/8] Record small rosbag (${RECORD_SECONDS}s): ${BAG_DIR}"
ros2 bag record \
  -o "${BAG_DIR}" \
  /livox/lidar \
  "${map_topic}" \
  > "${LOG_DIR}/rosbag_record.log" 2>&1 &
BAG_PID=$!
for s in $(seq 1 "${RECORD_SECONDS}"); do
  echo "      recording... ${s}/${RECORD_SECONDS}s"
  sleep 1
done

# Graceful stop so metadata.yaml is written.
kill -INT "${BAG_PID}" >/dev/null 2>&1 || true
set +e
wait "${BAG_PID}"
bag_rc=$?
set -e

if [[ "${bag_rc}" -ne 0 && "${bag_rc}" -ne 130 ]]; then
  echo "[ERR] ros2 bag record exited with code ${bag_rc}"
  echo "      See ${LOG_DIR}/rosbag_record.log"
  exit 7
fi

if [[ ! -f "${BAG_DIR}/metadata.yaml" ]]; then
  echo "[ERR] Bag metadata missing: ${BAG_DIR}/metadata.yaml"
  echo "      Bag was not finalized correctly."
  echo "      See ${LOG_DIR}/rosbag_record.log"
  exit 7
fi

echo "      Bag finalized."
ros2 bag info "${BAG_DIR}" | sed -n '1,40p' | tee "${LOG_DIR}/bag_info.txt" || true

echo "[8/8] Export pure elevation-map video from bag..."
PURE_VIDEO_FILE="${ART_DIR}/real_chain_${TS}_elevation.mp4"
PC_VIDEO_FILE="${ART_DIR}/real_chain_${TS}_pointcloud.mp4"
if command -v python3 >/dev/null 2>&1; then
  if python3 "${WS}/export_elevation_map_video.py" \
    --bag "${BAG_DIR}" \
    --topic "${map_topic}" \
    --layer elevation \
    --out "${PURE_VIDEO_FILE}" \
    --scale "${MAP_VIDEO_SCALE}" \
    --z-min "${MAP_VIDEO_Z_MIN}" \
    --z-max "${MAP_VIDEO_Z_MAX}" \
    > "${LOG_DIR}/pure_video_export.log" 2>&1; then
    echo "      pure map video saved: ${PURE_VIDEO_FILE}"
  else
    echo "      pure map video export failed. See ${LOG_DIR}/pure_video_export.log"
  fi

  if python3 "${WS}/export_pointcloud_video.py" \
    --bag "${BAG_DIR}" \
    --topic /livox/lidar \
    --out "${PC_VIDEO_FILE}" \
    --width "${PC_VIDEO_SIZE}" \
    --height "${PC_VIDEO_SIZE}" \
    > "${LOG_DIR}/pointcloud_video_export.log" 2>&1; then
    echo "      input pointcloud video saved: ${PC_VIDEO_FILE}"
  else
    echo "      input pointcloud video export failed. See ${LOG_DIR}/pointcloud_video_export.log"
  fi
else
  echo "      Skip pure map video: python3 not found."
fi

echo "[9/9] Optional bag->mp4 conversion (RViz view)..."
if command -v ffmpeg >/dev/null 2>&1 && command -v rviz2 >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  # Stop online publishers before replay-based capture to avoid mixed streams.
  cleanup
  PIDS=()

  RVIZ_CFG_SRC="${WS}/src/livox_ros_driver2/config/display_point_cloud_ROS2.rviz"
  RVIZ_ARGS=()
  if [[ -f "${RVIZ_CFG_SRC}" ]]; then
    RVIZ_ARGS=(--display-config "${RVIZ_CFG_SRC}")
  fi

  rviz2 "${RVIZ_ARGS[@]}" > "${LOG_DIR}/rviz.log" 2>&1 &
  RVIZ_PID=$!
  ros2 bag play "${BAG_DIR}" > "${LOG_DIR}/bag_play.log" 2>&1 &
  PLAY_PID=$!
  sleep 1

  CAP_SEC=$((RECORD_SECONDS + 3))
  ffmpeg -y -video_size 1024x768 -framerate 10 -f x11grab -i "${DISPLAY}" \
    -t "${CAP_SEC}" -vcodec libx264 -preset veryfast -crf 32 "${VIDEO_FILE}" \
    > "${LOG_DIR}/ffmpeg.log" 2>&1 || true
  kill "${PLAY_PID}" >/dev/null 2>&1 || true
  kill "${RVIZ_PID}" >/dev/null 2>&1 || true
  if [[ -f "${VIDEO_FILE}" ]]; then
    echo "      mp4 saved: ${VIDEO_FILE}"
  else
    echo "      mp4 skipped/failed. See ${LOG_DIR}/ffmpeg.log"
  fi
elif command -v ffmpeg >/dev/null 2>&1 && command -v rviz2 >/dev/null 2>&1 && command -v xvfb-run >/dev/null 2>&1; then
  echo "      DISPLAY not found, using offscreen Xvfb capture..."
  cleanup
  PIDS=()

  RVIZ_CFG_SRC="${WS}/src/livox_ros_driver2/config/display_point_cloud_ROS2.rviz"
  RVIZ_CFG_ARG=""
  if [[ -f "${RVIZ_CFG_SRC}" ]]; then
    RVIZ_CFG_ARG="--display-config ${RVIZ_CFG_SRC}"
  fi

  CAP_SEC=$((RECORD_SECONDS + 3))
  OFF_SCRIPT="${LOG_DIR}/offscreen_capture.sh"
  cat > "${OFF_SCRIPT}" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
BAG_DIR="$1"
VIDEO_FILE="$2"
LOG_DIR="$3"
CAP_SEC="$4"
RVIZ_CFG_ARG="$5"

rviz2 ${RVIZ_CFG_ARG} > "${LOG_DIR}/rviz.log" 2>&1 &
RVIZ_PID=$!
ros2 bag play "${BAG_DIR}" > "${LOG_DIR}/bag_play.log" 2>&1 &
PLAY_PID=$!
sleep 1
ffmpeg -y -video_size 1024x768 -framerate 10 -f x11grab -i "${DISPLAY}" \
  -t "${CAP_SEC}" -vcodec libx264 -preset veryfast -crf 32 "${VIDEO_FILE}" \
  > "${LOG_DIR}/ffmpeg.log" 2>&1 || true
kill "${PLAY_PID}" >/dev/null 2>&1 || true
kill "${RVIZ_PID}" >/dev/null 2>&1 || true
EOF
  chmod +x "${OFF_SCRIPT}"
  xvfb-run -s "-screen 0 1024x768x24" \
    "${OFF_SCRIPT}" "${BAG_DIR}" "${VIDEO_FILE}" "${LOG_DIR}" "${CAP_SEC}" "${RVIZ_CFG_ARG}" || true
  if [[ -f "${VIDEO_FILE}" ]]; then
    echo "      mp4 saved (offscreen): ${VIDEO_FILE}"
  else
    echo "      mp4 offscreen capture failed. See ${LOG_DIR}/ffmpeg.log"
  fi
else
  echo "      Skip mp4: ffmpeg/rviz2 or display backend not ready."
  echo "      To enable offscreen export: sudo apt install -y xvfb"
fi

echo
echo "Done."
echo "Logs:   ${LOG_DIR}"
echo "Bag:    ${BAG_DIR}"
echo "Pure:   ${PURE_VIDEO_FILE}"
echo "Cloud:  ${PC_VIDEO_FILE}"
echo "Check:  ros2 bag info ${BAG_DIR}"
