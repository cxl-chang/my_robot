#!/usr/bin/env bash
# 回放录制的 rosbag（“灌注”），用于改完代码后离线复现同一次抓取。
#
# 用法:
#   tools/bag_play.sh <bag>                  # 回放全部话题（带 --clock）
#   tools/bag_play.sh <bag> --wrist          # 只放腕相机+位姿（离线验证检测/位姿改动）
#   tools/bag_play.sh <bag> --start 12.5     # 从第 12.5 秒开始（直接跳到抓取段）
#   tools/bag_play.sh <bag> --loop           # 循环播放
#   tools/bag_play.sh <bag> --rate 0.5       # 半速
#   tools/bag_play.sh <bag> --topics /tf /clock      # 自定义话题（--topics 之后全部透传）
#
# 前置条件（很重要）:
#   1) **先停掉 Gazebo / demo**：仿真和 bag 各有一个 /clock，同时开会打架。
#      脚本会检测并拒绝执行，确实要强来用 FORCE=1。
#   2) 消费节点必须 use_sim_time:=true（本仓库 launch 默认已是）。
#   3) 回放时**不要再起 bridge 和 robot_state_publisher**：bag 里已经录了
#      /tf /tf_static /joint_states，重复发布会让同一 child 帧有两个父。
#
# 典型用法（改完 aruco_detector 后验证腕相机位姿）:
#   终端1: tools/bag_play.sh bags/pick_xxx --wrist
#   终端2: ros2 run my_robot_perception aruco_detector --ros-args \
#            -p image_topic:=/wrist_camera/image_raw \
#            -p caminfo_topic:=/wrist_camera/camera_info \
#            -p det_topic:=/object_detection_wrist_new \
#            -p enable_topic:=/wrist_detection_enable \
#            -p use_sim_time:=true
#   终端3: ros2 bag record -o bags/new_det /object_detection_wrist_new
#   然后拿两份 ObjectDetection 逐帧比对（bag 里还有 /gz_pose_info 可当真值）。
set -u

SELF="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 1

usage() {
  # 打印文件头部的注释块（第 2 行起连续的 # 行）
  awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "$SELF"
  exit "${1:-1}"
}

BAG="${1:-}"
[ -z "$BAG" ] && usage 1
[ "$BAG" = "-h" ] || [ "$BAG" = "--help" ] && usage 0
shift

# 允许 tools/bag_play.sh bags/xxx 这种相对工作区根的写法
[ -f "$BAG/metadata.yaml" ] || [ -f "$ROOT/$BAG/metadata.yaml" ] && \
  [ -f "$ROOT/$BAG/metadata.yaml" ] && BAG="$ROOT/$BAG"

if [ ! -f "$BAG/metadata.yaml" ]; then
  echo "!! 找不到 $BAG/metadata.yaml（路径不对，或录制没正常收尾）" >&2
  exit 2
fi

# --- 安全检查：Gazebo 是否还在跑（会带来第二个 /clock）---
if [ "${FORCE:-0}" != "1" ] && \
   pgrep -f 'ign gazebo|gz sim|ignition-gazebo|ruby.*gazebo' >/dev/null 2>&1; then
  echo "!! 检测到 Gazebo 还在运行。" >&2
  echo "   仿真和 bag 各有一个 /clock，同时开会打架（时间轴错乱、TF 跳变）。" >&2
  echo "   请先停掉 demo；确实要同时跑请加 FORCE=1。" >&2
  exit 3
fi

MODE=all
START=""
LOOP=0
RATE=""
PASSTHROUGH=()

while [ $# -gt 0 ]; do
  case "$1" in
    --wrist)  MODE=wrist ;;
    --start)  START="${2:-}"; shift ;;
    --loop)   LOOP=1 ;;
    --rate)   RATE="${2:-}"; shift ;;
    --topics) MODE=custom; PASSTHROUGH+=("$@"); set -- ; break ;;
    -h|--help) usage 0 ;;
    *) PASSTHROUGH+=("$1") ;;
  esac
  shift
done

ARGS=(--clock)
[ -n "$START" ] && ARGS+=(--start-offset "$START")
[ "$LOOP" = "1" ] && ARGS+=(--loop)
[ -n "$RATE" ] && ARGS+=(--rate "$RATE")

QOS="$(dirname "$0")/bag_qos_override.yaml"
[ -f "$QOS" ] && ARGS+=(--qos-profile-overrides-path "$QOS")

case "$MODE" in
  wrist)
    ARGS+=(--topics /clock /tf /tf_static /joint_states
                  /wrist_camera/image_raw /wrist_camera/camera_info
                  /wrist_detection_enable
                  /object_detection_wrist /gz_pose_info)
    echo "=== 只回放腕相机+位姿（用于离线验证检测节点；记得消费节点加 use_sim_time:=true）"
    ;;
  custom)
    echo "=== 自定义话题（--topics 之后原样透传）"
    ;;
  *)
    echo "=== 回放全部话题"
    ;;
esac

echo "=== bag : $BAG"
echo "=== 参数: ${ARGS[*]} ${PASSTHROUGH[*]:-}"
echo "=== 提示: 回放期间不要再起 Gazebo/bridge/robot_state_publisher；Ctrl-C 结束"
echo

if [ ${#PASSTHROUGH[@]} -gt 0 ]; then
  exec ros2 bag play "$BAG" "${ARGS[@]}" "${PASSTHROUGH[@]}"
else
  exec ros2 bag play "$BAG" "${ARGS[@]}"
fi
