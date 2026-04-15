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
