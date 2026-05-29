#!/usr/bin/env bash
set -eo pipefail

workspace="${FASTLIO_WS:-/home/banana/fastlio_ws}"
duration="${2:-5}"

source /opt/ros/humble/setup.bash
source "${workspace}/install/setup.bash"

set -u

usage() {
  cat <<'EOF'
用法:
  monitor_mid360_fastlio.sh status
  monitor_mid360_fastlio.sh rates [秒数]
  monitor_mid360_fastlio.sh sample
  monitor_mid360_fastlio.sh all [秒数]

status: 查看节点、话题类型以及关键话题的发布/订阅关系
rates : 测量雷达输入与 FAST-LIO 输出频率
sample: 读取少量关键字段，避免直接打印整帧点云
all   : 顺序执行 status、rates、sample
EOF
}

topic_exists() {
  ros2 topic type "$1" >/dev/null 2>&1
}

show_info() {
  local topic="$1"
  if topic_exists "${topic}"; then
    printf '\n[%s] type: ' "${topic}"
    ros2 topic type "${topic}"
    ros2 topic info "${topic}"
  else
    printf '\n[%s] unavailable\n' "${topic}"
  fi
}

measure_topic() {
  local topic="$1"
  if topic_exists "${topic}"; then
    printf '\n[%s] frequency (%ss)\n' "${topic}" "${duration}"
    timeout --signal=INT "${duration}s" ros2 topic hz "${topic}" || true
  else
    printf '\n[%s] unavailable, skip rate measurement\n' "${topic}"
  fi
}

sample_field() {
  local topic="$1"
  local field="$2"
  if topic_exists "${topic}"; then
    printf '\n[%s] field: %s\n' "${topic}" "${field}"
    timeout --signal=INT 5s ros2 topic echo "${topic}" --once --field "${field}" || true
  else
    printf '\n[%s] unavailable, skip sample\n' "${topic}"
  fi
}

status() {
  printf '[nodes]\n'
  ros2 node list
  printf '\n[topics]\n'
  ros2 topic list -t
  show_info /livox/lidar
  show_info /livox/imu
  show_info /Odometry
  show_info /cloud_registered
}

rates() {
  measure_topic /livox/lidar
  measure_topic /livox/imu
  measure_topic /Odometry
  measure_topic /cloud_registered
}

sample() {
  sample_field /livox/lidar point_num
  sample_field /livox/imu angular_velocity
  sample_field /Odometry pose.pose.position
  sample_field /cloud_registered width
}

case "${1:-status}" in
  status)
    status
    ;;
  rates)
    rates
    ;;
  sample)
    sample
    ;;
  all)
    status
    rates
    sample
    ;;
  -h|--help|help)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
