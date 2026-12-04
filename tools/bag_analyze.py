#!/usr/bin/env python3
"""离线分析一个 rosbag：把"真值 / 定位 / 视觉 / 目标"四路数据对齐打印。

回答的典型问题：
  * 一次抓取失败，是"导航没到位"、还是"视觉把方块测偏了"、还是"定位飘了"？
  * 车停下时，方块在 base_link 系到底偏了多少？蠕动有没有改变什么？
  * 底盘相机给的点与真值差多少？（这条最能区分"车停错"与"目标从一开始就算错"）

全部数据来自 bag：
  /gz_pose_info        真值（机器人 my_robot、方块 red_cube 的世界位姿）
  /tf_static           静态链（base_footlink→base_link→camera_link→…_optical）
  /amcl_pose           定位结果
  /object_detection    底盘相机视觉结果（相机光学系）
  /nav_cmd             导航目标
  /task_status         任务状态时间线
  /odom                里程计

用法:
  tools/bag_analyze.py bags/pick_xxx
  tools/bag_analyze.py bags/pick_xxx --window 0.42 0.45 0.25 --max-rows 40
"""
import argparse
import math
import sys
from types import SimpleNamespace

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def quat_yaw(q):
    """只取绕 z 的转角（本项目相关位姿都是绕 z 的，够用）。"""
    return 2.0 * math.atan2(q.z, q.w)


def as_tf(tr, parent):
    t = tr.transform.translation
    q = tr.transform.rotation
    return SimpleNamespace(x=t.x, y=t.y, z=t.z,
                           qx=q.x, qy=q.y, qz=q.z, qw=q.w,
                           yaw=quat_yaw(q), parent=parent)


def _rot(q, px, py, pz):
    """用四元数旋转一个点（与编排器 _transform_point 同一套展开）。"""
    x, y, z, w = q
    rx = (1 - 2 * (y * y + z * z)) * px + 2 * (x * y - z * w) * py \
        + 2 * (x * z + y * w) * pz
    ry = 2 * (x * y + z * w) * px + (1 - 2 * (x * x + z * z)) * py \
        + 2 * (y * z - x * w) * pz
    rz = 2 * (x * z - y * w) * px + 2 * (y * z + x * w) * py \
        + (1 - 2 * (x * x + y * y)) * pz
    return rx, ry, rz


def apply(tf, px, py, pz):
    """child 系点 → 父系（完整旋转，不只 yaw）。"""
    rx, ry, rz = _rot((tf.qx, tf.qy, tf.qz, tf.qw), px, py, pz)
    return tf.x + rx, tf.y + ry, tf.z + rz


def apply_inv(tf, px, py, pz):
    """父系点 → child 系（四元数取共轭）。"""
    rx, ry, rz = _rot((-tf.qx, -tf.qy, -tf.qz, tf.qw),
                      px - tf.x, py - tf.y, pz - tf.z)
    return rx, ry, rz


def chain_to(statics, frame, root):
    """把 frame 沿静态链累加到 root；返回 tf 列表（frame→…→root 的各级）。"""
    out, cur = [], frame
    for _ in range(30):
        if cur == root:
            return out
        if cur not in statics:
            return None
        out.append(statics[cur])
        cur = statics[cur].parent
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--window', nargs=3, type=float, default=[0.42, 0.45, 0.25],
                    metavar=('XMIN', 'XMAX', 'YMAX'), help='抓取安全窗口')
    ap.add_argument('--truth-robot', default='my_robot')
    ap.add_argument('--truth-cube', default='red_cube')
    ap.add_argument('--sample-hz', type=float, default=2.0)
    ap.add_argument('--max-rows', type=int, default=30)
    args = ap.parse_args()
    xmin, xmax, ymax = args.window

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    statics = {}
    truth, amcl, dets, nav, status, odom = [], [], [], [], [], []
    t_first = t_last = None
    step = 1.0 / max(0.1, args.sample_hz)
    last_truth = last_odom = -1e18

    while reader.has_next():
        topic, data, t = reader.read_next()
        t_first = t if t_first is None else t_first
        t_last = t
        name = types.get(topic)
        if name is None:
            continue
        try:
            msg = deserialize_message(data, get_message(name))
        except Exception:
            continue

        if topic == '/tf_static':
            for tr in msg.transforms:
                child = tr.child_frame_id.strip('/').split('::')[-1]
                parent = tr.header.frame_id.strip('/').split('::')[-1]
                statics[child] = as_tf(tr, parent)
        elif topic == '/gz_pose_info':
            if t - last_truth < step * 1e9:
                continue
            last_truth = t
            robot = cube = None
            for tr in msg.transforms:
                nm = tr.child_frame_id.strip('/').split('::')[-1]
                if nm == args.truth_robot:
                    robot = as_tf(tr, 'world')
                elif nm == args.truth_cube:
                    c = tr.transform.translation
                    cube = (c.x, c.y, c.z)
            if robot and cube:
                truth.append((t, robot, cube))
        elif topic == '/amcl_pose':
            p = msg.pose.pose
            amcl.append((t, p.position.x, p.position.y, quat_yaw(p.orientation)))
        elif topic == '/object_detection':
            p = msg.pose.pose.position
            dets.append((t, msg.class_id, (p.x, p.y, p.z), tuple(msg.bbox)))
        elif topic == '/nav_cmd':
            nav.append((t, msg.frame_id, msg.x, msg.y, msg.yaw))
        elif topic == '/task_status':
            status.append((t, getattr(msg, 'phase', '')))
        elif topic == '/odom':
            if t - last_odom < step * 1e9:
                continue
            last_odom = t
            p = msg.pose.pose
            odom.append((t, p.position.x, p.position.y))

    t0 = t_first or 0

    def rel(t):
        return (t - t0) / 1e9

    print(f'== 包：{args.bag}')
    print(f'   时长 {(t_last - t0) / 1e9:.1f}s｜真值 {len(truth)}｜AMCL {len(amcl)}｜'
          f'视觉 {len(dets)}｜导航目标 {len(nav)}｜状态 {len(status)}')

    if 'base_link' not in statics:
        print('!! /tf_static 里没有 base_footlink→base_link，无法换算，退出')
        return 2
    b2 = statics['base_link']
    print(f'   base_link 相对模型原点：({b2.x:+.3f},{b2.y:+.3f},{b2.z:+.3f}) m'
          f'（来自 /tf_static）')

    def cube_in_base(foot, cube):
        return apply_inv(b2, *apply_inv(foot, *cube))

    print('\n== 1. 任务时间线（/task_status）')
    for t, ph in status:
        if ph:
            print(f'   +{rel(t):6.1f}s  {ph}')

    print('\n== 2. 导航目标（/nav_cmd）')
    for t, fr, x, y, yaw in nav:
        print(f'   +{rel(t):6.1f}s  {fr} ({x:+.3f},{y:+.3f}) yaw={math.degrees(yaw):+.1f}°')

    print('\n== 3. 底盘相机视觉 vs 真值（视觉点换到 base_link 系）')
    ch = chain_to(statics, 'camera_link_optical', 'base_link')
    if ch is None:
        print('   !! 静态链不完整，只打印相机系原始值')
    for t, cls, cam, bbox in dets:
        px, py, pz = cam
        if ch:
            for tf in ch:
                px, py, pz = apply(tf, px, py, pz)
        near = min(truth, key=lambda s: abs(s[0] - t)) if truth else None
        print(f'   +{rel(t):6.1f}s  {cls} bbox={bbox}')
        if near is None:
            print(f'        视觉 base ({px:+.3f},{py:+.3f},{pz:+.3f})')
            continue
        _, foot, cube = near
        tx, ty, tz = cube_in_base(foot, cube)
        print(f'        视觉 base ({px:+.3f},{py:+.3f},{pz:+.3f})｜'
              f'真值 base ({tx:+.3f},{ty:+.3f},{tz:+.3f})｜'
              f'误差 ({(px - tx) * 1000:+.0f},{(py - ty) * 1000:+.0f},'
              f'{(pz - tz) * 1000:+.0f}) mm')

    print(f'\n== 4. 真值视角：车停住时方块在 base_link 系（窗口 '
          f'x∈[{xmin},{xmax}] |y|≤{ymax}；可夹持要求 |y|≲0.035）')
    rows, best, prev = [], None, None
    for t, foot, cube in truth:
        tx, ty, _tz = cube_in_base(foot, cube)
        if prev is None:
            moved, turned = 0.0, 0.0
        else:
            moved = math.hypot(foot.x - prev[0], foot.y - prev[1])
            turned = abs(math.degrees(foot.yaw - prev[2]))
        prev = (foot.x, foot.y, foot.yaw)
        if best is None or abs(ty) < abs(best[1]):
            best = (tx, ty, rel(t))
        if moved <= 0.02 and turned <= 2.0:      # 车既没平移也没在转
            rows.append((rel(t), foot, tx, ty))
    shown, last = 0, None
    for rt, foot, tx, ty in rows:
        if last and abs(tx - last[0]) < 0.01 and abs(ty - last[1]) < 0.01:
            continue
        last = (tx, ty)
        if shown >= args.max_rows:
            print(f'   …（省略剩余 {len(rows) - shown} 行）')
            break
        inx, iny = xmin <= tx <= xmax, abs(ty) <= ymax
        tag = '窗口内' if (inx and iny) else ('x 越界' if not inx else 'y 越界')
        if inx and abs(ty) <= 0.035:
            tag += '（可夹持）'
        print(f'   +{rt:6.1f}s  机器人({foot.x:+.3f},{foot.y:+.3f},'
              f'{math.degrees(foot.yaw):+6.1f}°)  方块base({tx:+.3f},{ty:+.3f})  {tag}')
        shown += 1
    if best:
        print(f'   → 全包 |y| 最小：x={best[0]:+.3f} y={best[1]:+.3f}（+{best[2]:.1f}s）')

    print('\n== 5. 定位（AMCL）vs 真值')
    if amcl and truth:
        errs = []
        for t, x, y, yaw in amcl:
            _, foot, _c = min(truth, key=lambda s: abs(s[0] - t))
            errs.append((math.hypot(x - foot.x, y - foot.y),
                         math.degrees(yaw - foot.yaw)))
        mx = max(errs, key=lambda e: e[0])
        print(f'   样本 {len(errs)}｜平均 '
              f'{sum(e[0] for e in errs) / len(errs) * 1000:.0f}mm'
              f'｜最大 {mx[0] * 1000:.0f}mm / {mx[1]:+.1f}°')

    if len(odom) > 1:
        d = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(odom, odom[1:]))
        print(f'\n== 6. 里程计累计 {d:.3f} m（{len(odom)} 采样）')

    print('\n== 判读')
    print('   * 第 3 节误差≈0 ⇒ 视觉/停车都没问题，去查机械臂与腕相机；')
    print('   * 第 3 节误差很大 ⇒ 视觉把方块测偏，抓取点与导航目标一开始就错；')
    print('   * 第 4 节 |y| 一直 >0.035 ⇒ 横向偏太多，机器人不能横移，蠕动无用；')
    print('   * 第 5 节定位误差小 ⇒ 不是定位问题。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
