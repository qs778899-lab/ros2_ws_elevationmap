#!/usr/bin/env bash
set -euo pipefail

set +u
source /opt/ros/humble/setup.bash
source /home/unitree/ros2_ws/install/setup.bash
set -u

echo "[1] ROS_DISTRO=${ROS_DISTRO:-unset}"

echo "[2] Current PointCloud2 topics:"
pc_topics=$(ros2 topic list -t | awk '/sensor_msgs\/msg\/PointCloud2/ {print $1}')
if [[ -z "${pc_topics}" ]]; then
  echo "  (none)"
  echo "No PointCloud2 publisher is running. Start your LiDAR/Depth driver first."
  exit 2
fi
echo "${pc_topics}" | sed 's/^/  - /'

# prefer existing menzi default if present; otherwise use first pointcloud topic
if echo "${pc_topics}" | grep -qx '/ouster_points_self_filtered'; then
  chosen='/ouster_points_self_filtered'
else
  chosen=$(echo "${pc_topics}" | head -n1)
fi

echo "[3] Chosen topic: ${chosen}"

TMP_CFG=/tmp/elev_runtime_topic.yaml
cat > "${TMP_CFG}" <<EOF
/elevation_mapping_node:
  ros__parameters:
    subscribers:
      front_cam:
        topic_name: '${chosen}'
        data_type: pointcloud
EOF

PKG_PREFIX=$(ros2 pkg prefix elevation_mapping_cupy)
CORE_CFG="${PKG_PREFIX}/share/elevation_mapping_cupy/config/core/core_param.yaml"
MENZI_CFG="${PKG_PREFIX}/share/elevation_mapping_cupy/config/setups/menzi/base.yaml"

echo "[4] Launching elevation mapping with runtime topic override..."
ros2 run elevation_mapping_cupy elevation_mapping_node.py \
  --ros-args \
  --params-file "${CORE_CFG}" \
  --params-file "${MENZI_CFG}" \
  --params-file "${TMP_CFG}" \
  > /tmp/elev_chain_launch.log 2>&1 &
LPID=$!
sleep 4

# verify output topic exists and has data frequency
echo "[5] Output topic existence:"
ros2 topic list | rg '/elevation_mapping_node/elevation_map_(raw|filter)' || true

echo "[6] Output frequency sample (8s):"
timeout 8 ros2 topic hz /elevation_mapping_node/elevation_map_raw || true

echo "[7] One message sample:"
timeout 10 ros2 topic echo /elevation_mapping_node/elevation_map_raw --once | sed -n '1,40p' || true

kill ${LPID} || true
sleep 1

echo "[8] done. launch log: /tmp/elev_chain_launch.log"
