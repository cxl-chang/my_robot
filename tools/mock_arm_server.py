#!/usr/bin/env python3
"""动作桩：回放 rosbag 时冒充机械臂/夹爪的 /arm_task 服务器。

为什么需要它：bag 里没有 action 交互（goal 请求是 service，录不进去），
回放时编排器会把目标发出去然后一直等结果 —— 流程卡死。这个桩收到目标就
立刻 succeeded，于是编排器的**决策逻辑**能完整跑完，我们能看/录它每一步
发出的工具目标、残留、是否 clamp、是否蠕动。

它**不参与任何运动**，只是把"要机械臂做的动作"打印并转发成普通话题
`/arm_task_mirror`（String+JSON）——那个话题可以录，改代码前后各录一份
就能机械地 diff "同一个输入下决策有没有变"。

用法:
  # 最常用：回放 + 桩（回放里所有节点都要 use_sim_time:=true）
  tools/mock_arm_server.py                                    # 立刻成功
  tools/mock_arm_server.py --ros-args -p use_sim_time:=true
  tools/mock_arm_server.py --delay 2.0 --mirror /arm_task_mirror

  # 测试失败重试（M15）：让第 3 个目标失败
  tools/mock_arm_server.py --abort 3          # 接受但执行失败（走「重试」分支）
  tools/mock_arm_server.py --reject 2         # 直接拒绝（走「忙时重发」分支）

  # 接线示例
  终端1: tools/bag_play.sh bags/pick_xxx
  终端2: tools/mock_arm_server.py
  终端3: ros2 bag record -o bags/new_decision /arm_task_mirror /task_status

注意:
  * 桩只回答 /arm_task；夹爪开合也走这个接口（task_type=named），所以一并应答；
  * 回放时不要同时起真正的 my_robot_commander，两者会抢同一个 action 名；
  * 桩不检查可达性/碰撞，它只是"打印机"。
"""
import argparse
import json
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from my_robot_interfaces.action import ArmTask
from std_msgs.msg import String


def _parse_list(text):
    """'2,3' → {2, 3}（1 起算的序号）"""
    out = set()
    for part in (text or '').split(','):
        part = part.strip()
        if part:
            out.add(int(part))
    return out


class MockArmServer(Node):
    def __init__(self):
        super().__init__('mock_arm_server')
        self.declare_parameter('action_name', '/arm_task')
        self.declare_parameter('mirror_topic', '/arm_task_mirror')

        self.action_name = self.get_parameter('action_name').value
        self.mirror_topic = self.get_parameter('mirror_topic').value

        self.mirror_pub = self.create_publisher(String, self.mirror_topic, 10)
        self.seq = 0
        self.ok_count = 0
        self.abort_left = set(args.abort)
        self.reject_left = set(args.reject)

        self.server = ActionServer(
            self, ArmTask, self.action_name,
            execute_callback=self.execute_cb,
            goal_callback=self.goal_cb,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

        self.get_logger().info(
            f'动作桩就绪：{self.action_name}（每个目标 {args.delay:.1f}s 后成功）'
            f'｜镜像话题 {self.mirror_topic}'
            + (f'｜abort {sorted(args.abort)}' if args.abort else '')
            + (f'｜reject {sorted(args.reject)}' if args.reject else '')
            + '｜use_sim_time=%s' % self.get_parameter('use_sim_time').value)

    # ---------- 目标描述 ----------
    def _describe(self, goal, seq):
        g = goal
        pose = g.target_pose
        kind = g.task_type
        if kind == ArmTask.Goal.NAMED:
            what = f'{g.group_name} -> {g.named_target}'
        elif kind == ArmTask.Goal.POSE:
            what = (f'pose ({pose.position.x:.3f},{pose.position.y:.3f},'
                    f'{pose.position.z:.3f})'
                    + (' [笛卡尔]' if g.use_cartesian else ' [规划]'))
        elif kind == ArmTask.Goal.JOINT:
            what = 'joints [' + ','.join(f'{v:.3f}' for v in g.joint_values) + ']'
        else:
            what = f'未知 task_type={kind!r}'
        return what

    def _mirror(self, seq, goal, what, action, note=''):
        msg = String()
        msg.data = json.dumps({
            'seq': seq,
            'stamp': time.time(),
            'task_type': goal.task_type,
            'group_name': goal.group_name,
            'named_target': goal.named_target,
            'pose': {'x': goal.target_pose.position.x,
                     'y': goal.target_pose.position.y,
                     'z': goal.target_pose.position.z,
                     'qx': goal.target_pose.orientation.x,
                     'qy': goal.target_pose.orientation.y,
                     'qz': goal.target_pose.orientation.z,
                     'qw': goal.target_pose.orientation.w},
            'use_cartesian': bool(goal.use_cartesian),
            'timeout': float(goal.timeout),
            'summary': what,
            'action': action,          # succeed / abort / reject
            'note': note,
        }, ensure_ascii=False)
        self.mirror_pub.publish(msg)

    # ---------- action 回调 ----------
    def goal_cb(self, goal_request):
        self.seq += 1
        what = self._describe(goal_request, self.seq)
        if self.reject_left:
            note = f'第 {self.seq} 个目标按 --reject 拒绝'
            self.get_logger().warn(f'#{self.seq} 拒绝：{what}（{note}）')
            self._mirror(self.seq, goal_request, what, 'reject', note)
            self.reject_left.discard(self.seq)
            return GoalResponse.REJECT
        self.get_logger().info(f'#{self.seq} 接受：{what}')
        self._mirror(self.seq, goal_request, what, 'accept')
        return GoalResponse.ACCEPT

    def execute_cb(self, goal_handle):
        goal = goal_handle.request
        what = self._describe(goal, self.seq)

        # 模拟一点执行耗时（让编排器的超时/重发逻辑也有机会被触发）
        if args.delay > 0:
            deadline = time.time() + args.delay
            while time.time() < deadline:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.get_logger().warn(f'#{self.seq} 被取消：{what}')
                    self._mirror(self.seq, goal, what, 'canceled')
                    return ArmTask.Result(success=False, message='canceled')
                fb = ArmTask.Feedback()
                fb.phase = 'executing'
                fb.progress = 0.5
                goal_handle.publish_feedback(fb)
                time.sleep(min(0.1, args.delay))

        if self.abort_left and self.seq in self.abort_left:
            note = f'第 {self.seq} 个目标按 --abort 失败'
            self.get_logger().warn(f'#{self.seq} 失败：{what}（{note}）')
            self._mirror(self.seq, goal, what, 'abort', note)
            self.abort_left.discard(self.seq)
            goal_handle.abort()
            return ArmTask.Result(success=False, message=note)

        self.ok_count += 1
        self.get_logger().info(f'#{self.seq} 成功：{what}')
        self._mirror(self.seq, goal, what, 'succeed')
        goal_handle.succeed()
        return ArmTask.Result(success=True, message='mock ok')


def main():
    global args
    ap = argparse.ArgumentParser(
        description='回放 rosbag 时冒充 /arm_task 的动作桩（不改现有代码）',
        epilog='额外参数请用 --ros-args（例如 -p use_sim_time:=true）')
    ap.add_argument('--delay', type=float, default=0.3,
                    help='每个目标"执行"多少秒后返回成功（默认 0.3）')
    ap.add_argument('--abort', default='',
                    help='让第 N 个目标（1 起算，逗号分隔）返回失败，测重试')
    ap.add_argument('--reject', default='',
                    help='让第 N 个目标被直接拒绝，测忙时重发')
    args, _ros_args = ap.parse_known_args()
    args.abort = _parse_list(args.abort)
    args.reject = _parse_list(args.reject)

    rclpy.init(args=None)
    node = MockArmServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f'收尾：共接受 {node.seq} 个目标，成功 {node.ok_count} 个')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
