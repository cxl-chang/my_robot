#!/usr/bin/env bash
# 录制一次 demo 的 rosbag（用于事后“灌注”复现/离线验证）。
#
# 用法:
#   tools/bag_record.sh                     # 全程裸数据（不含图像，约 1~2 MB/s）
#   tools/bag_record.sh fail_creep          # 加后缀便于命名（bags/pick_<时间>_fail_creep）
#   WITH_WRIST=1 tools/bag_record.sh        # 连腕相机图像一起录（只录抓取那几秒！）
#   WITH_CAM=1   tools/bag_record.sh        # 连底盘相机图像一起录（很大，谨慎）
#   COMPRESS=1   tools/bag_record.sh        # zstd 压缩（省 5~10 倍空间，稍吃 CPU）
#   BAG_DIR=/data/bags tools/bag_record.sh  # 换输出目录（默认 <工作区>/bags/）
#
# 结束请用 Ctrl-C（rosbag 需要正常收尾写元数据；不要 kill -9）。
#
# 说明：
#   * action（/arm_task）**录不进 bag**，回放不出机械臂运动；
#   * 必须录 /clock /tf /tf_static，否则回放缺时间轴与位姿链；
#   * /gz_pose_info 是方块真值，事后算误差全靠它。
set -u

SELF="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 1

case "${1:-}" in
  -h|--help)
    awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "$SELF"
    exit 0 ;;
esac

# 默认放工作区根目录下的 bags/（不要放进 src/，那会把大文件塞进 git 仓库）
BAG_DIR="${BAG_DIR:-$ROOT/bags}"
mkdir -p "$BAG_DIR"

SUFFIX="${1:-}"
NAME="$BAG_DIR/pick_$(date +%m%d_%H%M%S)${SUFFIX:+_$SUFFIX}"

TOPICS=(
  /clock /tf /tf_static /joint_states /odom /scan /amcl_pose
  /gz_pose_info
  /object_detection /object_detection_wrist
  /detection_enable /wrist_detection_enable
  /cmd_vel /cmd_vel_nav /nav_cmd /nav_status /task_cmd /task_status
  /red_cube/attach /red_cube/detach
)

WARN=0
if [ "${WITH_CAM:-0}" = "1" ]; then
  TOPICS+=(/camera/image_raw /camera/camera_info)
  WARN=1
fi
if [ "${WITH_WRIST:-0}" = "1" ]; then
  TOPICS+=(/wrist_camera/image_raw /wrist_camera/camera_info)
  WARN=1
fi

EXTRA=()
if [ "${COMPRESS:-0}" = "1" ]; then
  EXTRA+=(--compression-mode file --compression-format zstd)
fi

echo "=== 输出: $NAME"
echo "=== 话题（${#TOPICS[@]} 个）:"
printf '    %s\n' "${TOPICS[@]}"
if [ "$WARN" = "1" ]; then
  echo
  echo "!!! 含图像：640x480x3 每帧约 0.9 MB，15 Hz 约 13 MB/s（≈800 MB/分钟）"
  echo "!!! 建议只录抓取那几秒，或用 COMPRESS=1"
fi
echo
echo "=== Ctrl-C 结束录制 ==="

ros2 bag record -o "$NAME" "${EXTRA[@]}" "${TOPICS[@]}"
rc=$?

echo
if [ -f "$NAME/metadata.yaml" ]; then
  echo "=== 录制结束（rosbag 返回码 $rc），概况："
  ros2 bag info "$NAME" | sed -n '1,20p'
  echo
  echo "回放:  tools/bag_play.sh $NAME"
  echo "只看腕相机: tools/bag_play.sh $NAME --wrist"
else
  echo "=== 没找到 $NAME/metadata.yaml —— 录制可能异常中断（别看返回码 $rc）"
fi
exit 0
