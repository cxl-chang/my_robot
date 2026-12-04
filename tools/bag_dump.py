#!/usr/bin/env python3
"""把 bag 里的话题内容直接打印出来（不用回放 + echo）。

用法:
  tools/bag_dump.py bags/after_fix                     # 全部话题，每种最多 20 条
  tools/bag_dump.py bags/after_fix --topics /nav_cmd /task_status
  tools/bag_dump.py bags/after_fix --limit 0           # 不限制条数
  tools/bag_dump.py bags/xxx --topic /object_detection --yaml   # 打印完整字段

对项目自有消息（TaskStatus / NavGoal / NavStatus / ObjectDetection）打摘要，
其它类型回落到 YAML（字段太多时用 --yaml 摘录前若干条看结构）。
"""
import argparse
import sys

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

SUPPORTED = {'my_robot_interfaces/msg/TaskStatus',
             'my_robot_interfaces/msg/NavGoal',
             'my_robot_interfaces/msg/NavStatus',
             'my_robot_interfaces/msg/TaskCommand',
             'my_robot_interfaces/msg/ObjectDetection'}


def _plain(obj):
    """OrderedDict/list → 纯 dict/list，yaml 才能序列化。"""
    if isinstance(obj, dict):
        return {k: _plain(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_plain(v) for v in obj]
    if hasattr(obj, 'tolist'):          # numpy 数组
        return obj.tolist()
    return obj


def summary(mtype, msg):
    t = mtype.rsplit('/', 1)[-1]
    if t == 'TaskStatus':
        return f'status={msg.status}  {msg.phase}'
    if t == 'NavGoal':
        return (f'frame={msg.frame_id} ({msg.x:+.3f},{msg.y:+.3f}) '
                f'yaw={msg.yaw:+.3f}')
    if t == 'NavStatus':
        return f'status={msg.status}  {getattr(msg, "message", "")}'.rstrip()
    if t == 'TaskCommand':
        return (f'{msg.command} target={msg.target_class} '
                f'place=({msg.place_x:+.2f},{msg.place_y:+.2f})')
    if t == 'ObjectDetection':
        p = msg.pose.pose.position
        return (f'{msg.class_id} pose=({p.x:+.3f},{p.y:+.3f},{p.z:+.3f}) '
                f'bbox={list(msg.bbox)} conf={msg.confidence:.2f}')
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--topics', nargs='*', default=None,
                    help='只打印这些话题（默认全部）')
    ap.add_argument('--limit', type=int, default=20,
                    help='每个话题最多打印多少条（0=不限）')
    ap.add_argument('--yaml', action='store_true',
                    help='一律打印完整字段（YAML）')
    args = ap.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    want = set(args.topics) if args.topics else None
    counts, shown = {}, {}
    order, lines = [], {}
    t0 = None
    while reader.has_next():
        topic, data, t = reader.read_next()
        if want is not None and topic not in want:
            continue
        t0 = t if t0 is None else t0
        counts[topic] = counts.get(topic, 0) + 1
        n = shown.get(topic, 0)
        if args.limit and n >= args.limit:
            continue
        shown[topic] = n + 1
        try:
            msg = deserialize_message(data, get_message(types[topic]))
        except Exception as exc:                       # noqa: BLE001
            print(f'+{(t - t0) / 1e9:7.2f}s {topic}: 反序列化失败（{exc}）')
            continue
        rel = (t - t0) / 1e9
        if topic not in lines:
            order.append(topic)
            lines[topic] = []
        text = None if args.yaml else summary(types[topic], msg)
        if text is None:
            body = yaml.safe_dump(_plain(message_to_ordereddict(msg)),
                                  allow_unicode=True, sort_keys=False,
                                  default_flow_style=False)
            body = '\n'.join('      ' + ln for ln in body.rstrip().splitlines())
            lines[topic].append(f'+{rel:7.2f}s\n{body}')
        else:
            lines[topic].append(f'+{rel:7.2f}s  {text}')

    for topic in order:
        print(f'\n--- {topic}（{types[topic]}）---')
        for ln in lines[topic]:
            print(ln)

    print('\n--- 各话题总条数 ---')
    for topic in sorted(counts):
        print(f'   {topic}: {counts[topic]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
