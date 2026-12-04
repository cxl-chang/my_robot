# my_robot 一键 Demo 使用说明（M10）

把原来手敲 6 条命令的流程压缩成 1 条。

> 抓取/放置相关内容（夹爪修复、机械臂可达性数据、`/arm_task` action）
> 见 [`PICK_PLACE.md`](PICK_PLACE.md)。

## 一条命令跑完整流程

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch my_robot_bringup demo_all.launch.py \
  obs_x:=2.2 obs_y:=3.0 obs_yaw:=-0.13 \
  task_object_id:=red_cube place_x:=0.36 place_y:=4.5 place_yaw:=0.0
```

这一条命令等价于原来的：

| 原步骤 | 现在由谁负责 |
|---|---|
| 1. `my_robot_gazebo.launch.xml` | `t=0` 直接 include |
| 2. `amcl_bringup.launch.py` | `t=nav_delay`（默认 10s）include |
| 3. `nav_commander` | `t=nav_delay` 起节点 |
| 4. `aruco_detector` | `t=nav_delay` 起节点 |
| 5. `orchestrator.launch.py` | `t=task_delay`（默认 18s）起节点 |
| 6. `ros2 topic pub /task_cmd` | `t=send_delay`（默认 20s）由 `task_sender` 自动发 |
| **（原来漏了）** `my_robot_commander` | `t=arm_delay`（默认 10s）include `commander.launch.py` |

> 默认会打开 DetachableJoint 吸附（`use_detachable`+`attach_enabled`，
> 仿真抓取可靠性用）。若只想验证纯物理抓取或吸附插件出问题，把这两个参数
> 一起设成 `false`。

> 取件台台面 **0.40 m**；放置台台面 **0.49 m**（比取件台高，是为了让机械臂底板
> 顶面 0.42 m 能从台面下通过、车能贴到停车点 —— 见 `PICK_PLACE.md` 第六节），这是被机械臂
> "可规划工作空间下限"倒逼出来的（自由规划最低约 z=0.45）。原因与实测数据见
> [`PICK_PLACE.md`](PICK_PLACE.md) 第六节 —— 改场景时不要随意调低台面。

> 第 7 项是原来流程里缺失的一环：`my_robot_commander` 是 `/pose_cmd`、
> `/joint_cmd`、`/gripper_cmd` 以及 `/arm_task`(action) 的唯一服务端，
> 也是后续抓取放置的执行入口。不起它，机械臂和夹爪指令没有任何节点响应。
>
> 注意它**必须用 launch 启动**（`my_robot_commander_cpp/launch/commander.launch.py`），
> 因为 `MoveGroupInterface` 需要 `robot_description` 等一整套 MoveIt 参数；
> 裸 `ros2 run my_robot_commander_cpp my_robot_commander` 会
> `Unable to construct robot model` 然后 abort。原因见
> [`PICK_PLACE.md`](PICK_PLACE.md)。

## 启动时序

```
t=0                    Gazebo + robot_state_publisher + ros_gz_bridge
                       + 3 个 controller spawner + move_group
t=nav_delay    (10s)   AMCL(map_server+amcl) + Nav2 8 节点 + RViz
                       + nav_commander + aruco_detector
t=arm_delay    (10s)   my_robot_commander
t=task_delay   (18s)   task_orchestrator
t=send_delay   (20s)   task_sender 自动下发 /task_cmd
```

延时的取值理由：Gazebo 起来后要等 `/clock`、控制器 spawner、`move_group`
就绪（约 8~10s）；AMCL 的 `set_initial_pose` 自身还有 `initial_delay`（默认 5s），
所以 orchestrator 放到 18s 才起，留给 AMCL 粒子收敛的余量。

**所有延时都是参数，不许改代码**：

```bash
ros2 launch my_robot_bringup demo_all.launch.py \
  nav_delay:=15.0 task_delay:=25.0 send_delay:=27.0
```

## 常用变体

```bash
# A. 只起底盘 + 导航 + 感知，任务自己反复手发（调目标点时最常用）
ros2 launch my_robot_bringup demo_all.launch.py auto_task:=false
ros2 topic pub --once /task_cmd my_robot_interfaces/msg/TaskCommand \
  "{object_id: 'red_cube', place_frame_id: 'map', place_x: 0.36, place_y: 4.5, place_yaw: 0.0}"
ros2 topic echo /task_status

# B. 复用已经在跑的 Gazebo，只重启上层（省去每次重开仿真）
ros2 launch my_robot_bringup demo_all.launch.py use_gazebo:=false nav_delay:=1.0 \
  task_delay:=10.0 send_delay:=12.0

# C. 不要 RViz（省显存 / 服务器上跑）
ros2 launch my_robot_bringup demo_all.launch.py use_rviz:=false

# D. 回到 SLAM 在线建图模式（不加载固定地图）
ros2 launch my_robot_bringup demo_all.launch.py localization_mode:=slam

# E. 本次不涉及机械臂
ros2 launch my_robot_bringup demo_all.launch.py use_arm:=false

# F. 单独只发一次任务（不起其它任何东西）
ros2 run my_robot_task_orchestrator task_sender --ros-args \
  -p object_id:=red_cube -p place_x:=0.36 -p place_y:=4.5 -p delay:=0.0
```

## 全部启动参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_gazebo` | `true` | 是否启动 Gazebo（false 则复用已运行的仿真） |
| `use_rviz` | `true` | 是否启动 RViz |
| `use_arm` | `true` | 是否启动 `my_robot_commander` |
| `auto_task` | `true` | 启动后是否自动下发一次 `/task_cmd` |
| `localization_mode` | `amcl` | `amcl`（固定地图）或 `slam`（在线建图） |
| `nav_delay` | `10.0` | 定位+Nav2 启动延时（s） |
| `arm_delay` | `10.0` | `my_robot_commander` 启动延时（s） |
| `task_delay` | `18.0` | `task_orchestrator` 启动延时（s） |
| `send_delay` | `20.0` | 自动下发任务的延时（s） |
| `use_sim_time` | `true` | 仿真时钟，Gazebo 模式必须 true |
| `map` | `my_robot_nav2/config/my_world.yaml` | 固定地图（仅 amcl 模式） |
| `use_initial_pose` | `true` | amcl 模式自动发 `/initialpose` |
| `initial_x/y/yaw` | `0.0/0.0/0.0` | 初始位姿（map 系） |
| `initial_delay` | `5.0` | amcl 启动后多久发初始位姿（s） |
| `obs_x` / `obs_y` | `1.84` / `2.82` | 物体观测点（map 系，指 **base_link** 要停的位置） |
| `obs_yaw` | `-0.13` | 观测点朝向（rad） |
| `obs_frame` | `map` | 观测点坐标系 |
| `base_axle_offset` | `0.15` | 导航坐标系(base_footlink=差速转心)与 base_link 的 x 差；见下方"坐标系约定" |
| `enable_pick` | `true` | 是否执行真实抓取（false = 退回旧占位行为，只导航） |
| `grasp_forward` | `0.175` | 观测点→抓取点前进距离（m）。**`grasp_auto=true` 时不用它**：抓取点由方块 map 位置反解 |
| `grasp_auto` | `true` | 抓取点 = 方块位置 − R(obs_yaw)·(tool_x,tool_y)，与到位时车头朝向无关（否则 ±11° 朝向误差会让方块在 base 系 y 上飘 0.28 m） |
| `grasp_auto_max_fwd` | `1.2` | 反解出的抓取点离观测点超过它就认为 `object_x/object_y` 不对，退回固定前进 |
| `grasp_x_min` | `0.42` | 竖直下抓安全窗口**下界**（再近手臂折叠撞肩，实测 bx=0.384 穿透 28.9mm）|
| `grasp_x_mid` | `0.435` | 微调瞄准的窗口中间值 |
| `creep_vel` / `creep_settle` | `0.08` / `0.8` | 抓取点微调**直接发 `/cmd_vel` 蠕动**（不走导航），死区 `creep_deadband=5mm` |
| `grasp_reach_x_max` | `0.45` | 固定点竖直下抓的 x 上限（**不是 0.50**：z=0.50 时 joint3 限位把半径卡在 ~0.45，超了直降只算到 75%） |
| `grasp_correct_min` | `0.12` | 补进的最小步长。小于 Nav2 的 `xy_goal_tolerance`(0.05) 时导航会判"已到位"一步不走；导航还总在目标前 ~0.05m 就停，所以取 0.12 使实际约走 0.07 |
| `tool_x` / `tool_y` | `0.42` / `0.078` | 抓取时物体在 base_link 系的位置（机械臂那一侧） |
| `pregrasp_z` | `0.60` | 预抓取工具高度（必须 ≥ 0.45，见 `PICK_PLACE.md`） |
| `grasp_z` | `0.50` | 抓取工具高度（由指爪长度定；指爪底端 = grasp_z − 0.10） |
| `lift_z` | `0.70` | 抬起工具高度 |
| `place_standoff` | `0.42` | 机器人在放置点前方多远停车 |
| `place_approach_z` | `0.65` | 预放置工具高度 |
| `place_down_z` | `0.595` | 下放工具高度（放置台面顶 0.49；方块底面 = place_down_z−0.10 = 0.495，离台面 5mm，避免松爪后自由落体弹跳）|
| `attach_enabled` | `true` | 是否用 DetachableJoint 吸附 |
| `use_detachable` | `true` | 是否给夹爪挂 DetachableJoint 插件（需与 `attach_enabled` 一致） |
| `task_object_id` | `red_cube` | 要抓的物体类别 |
| `place_frame_id` | `map` | 放置点坐标系 |
| `place_x` / `place_y` | `0.36` / `4.5` | 放置点坐标。比台心(0.5)西 0.14m：车停在 x=−0.06，机械臂底板前伸到 0.193m，仍在台面西沿(0.20)之外；落点距西沿 13.5cm（方块近面余量 13cm）/ y 余量 0.30m。0.367 是底板不钻台面下的极限 |
| `place_yaw` | `0.0` | 放置点朝向（rad） |

`task_sender` 自身的参数（`repeat`、`period`、`wait_for_subscriber`、
`wait_timeout`、`delay`）见 `my_robot_task_orchestrator/my_robot_task_orchestrator/task_sender.py`
的模块 docstring。

### 坐标系约定（别再踩这个坑）

驱动轮在 `base_link` 的 `x = -base_length/4 = -0.15`，**差速原地转的转心是轮轴中点**。
URDF 把根坐标系 `base_footlink`（= Nav2 的 `robot_base_frame`）就放在轮轴中点上，
于是它比 `base_link` 靠后 0.15 m：

| 坐标系 | 谁在用 | 含义 |
| --- | --- | --- |
| `base_footlink` | Nav2 / AMCL / odom / `/amcl_pose` | 差速转心（轮轴中点）——原地转时它不动 |
| `base_link` | 机械臂、相机、`tool_x/tool_y` 等标定值 | 机械臂基准 |

若把 `base_footlink` 放回 `base_link` 正下方（老写法 `base_joint origin x=0`），
一次"原地转"就会把 Nav2 的控制点沿半径 0.15 m 的圆推着走：到点对齐永远差 15 cm，
控制器会在目标点反复"转↔平移"（实测放置接近点空转 78 s、转了 11 圈），
抓取目标也系统性偏 15 cm，而且 odom（差速插件按"绕 base 帧积分"）与真实运动不符。

编排器负责两个方向的换算（`base_axle_offset`，默认 0.15）：

* 发导航目标前：`导航目标 = base_link目标 − 0.15·(cos yaw, sin yaw)`（`_to_nav_frame`）
* 读 `/amcl_pose` 后：`base_link位姿 = 导航位姿 + 0.15·(cos yaw, sin yaw)`（`_to_base_link`）

所以**所有已标定的观测点/放置点/工具位数值都不用改**。若哪天把 URDF 的 `base_joint`
改回 `x=0`，记得把 `base_axle_offset` 设成 `0.0`。

## 启动自检清单

一条命令起来后，按顺序确认（`ROS_LOG_DIR` 若不可写会影响 launch，见下方"已知问题"）：

```bash
# 1. 时钟与仿真
ros2 topic echo /clock --once
ros2 topic hz /scan
# 2. 定位就绪（amcl 模式）
ros2 lifecycle get /amcl                 # 期望 active
ros2 run tf2_ros tf2_echo map odom       # 期望有持续输出
# 3. Nav2 就绪
ros2 lifecycle get /bt_navigator         # 期望 active
ros2 lifecycle get /controller_server    # 期望 active
# 4. 各命令/编排节点在线
ros2 node list | grep -E "nav_commander|aruco_detector|my_robot_commander|task_orchestrator"
# 5. 任务状态
ros2 topic echo /task_status
```

## 分步调试入口（仍然保留）

一键启动只是组合器，定位问题时照样可以拆开：

```bash
ros2 launch my_robot_bringup my_robot_gazebo.launch.xml      # 只有仿真
ros2 launch my_robot_nav2 amcl_bringup.launch.py             # 只有定位+Nav2
ros2 launch my_robot_nav2 navigation.launch.py               # 只有 Nav2 核心
ros2 launch my_robot_nav2 slam.launch.py                     # 只有 SLAM
ros2 launch my_robot_task_orchestrator orchestrator.launch.py obs_x:=2.2 obs_y:=3.0
ros2 run my_robot_nav_commander nav_commander
ros2 run my_robot_perception aruco_detector
ros2 launch my_robot_commander_cpp commander.launch.py       # 手臂/夹爪（必须用 launch）
```

## 怎么看调试日志（屏幕会被刷掉）

ROS 2 的日志分三处，**位置和命名都反直觉**，先记住这张表：

| 内容 | 位置 | 备注 |
|---|---|---|
| **编排器日志**（所有关键决策） | `~/.ros/log/`**`python3_<pid>_<时间戳>.log`** | Python 节点以**解释器**命名，不叫 `task_orchestrator_*.log` |
| 其它节点日志 | `~/.ros/log/<节点名>_<pid>_<时间戳>.log` | `my_robot_commander_*`、`nav_commander_*`、nav2 各节点 |
| launch 级信息 | `~/.ros/log/<时间戳>-<主机>-<pid>/launch.log` | **只有**进程启停/参数报错，**不含节点输出** |

但按节点切分丢掉了跨节点时序，而调试最需要“MoveIt 报碰撞那一刻编排器在干什么”，
所以推荐**把控制台灌到文件**：

```bash
tools/run_demo.sh                              # 跑 demo + 存档 + 收尾自动汇总
tools/run_demo.sh localization_mode:=slam      # 需要加参数就照常传
```

- 全量日志：`~/demo_logs/run_<时间戳>.log`（真实交织顺序）
- 结束时自动打印关键里程碑（视觉中值/抓取校验/蠕动/下压/吸附/放置/任务失败/路径碰撞…）最后 60 条
- 也可以手工：`ros2 launch ... 2>&1 | tee ~/demo_run.log`

事后速查：

```bash
tools/demo_logs.sh where                     # 最近一次 run 的目录、编排器日志、最近改动过的节点日志
tools/demo_logs.sh tail 60                   # 编排器日志末 60 行
tools/demo_logs.sh grep "抓取校验|视觉位姿" 30   # 最近 30 分钟内所有节点日志里搜
tools/demo_logs.sh run 21-17-39              # 按时间戳片段定位某次 run
```

其它：`export ROS_LOG_DIR=/tmp/roslog` 可改存储位置；`--log-level debug` 加详细度
（只加某节点：`--ros-args --log-level my_robot_commander:=debug`）。

## 已知问题

- **`ROS_LOG_DIR` 不可写会导致 launch 直接报错**：`launch` 会往 `~/.ros/log`
  写日志，在只读 home 或受限沙箱里会抛
  `OSError: [Errno 30] Read-only file system: '/home/<user>/.ros/log/...'`。
  规避：
  ```bash
  export ROS_LOG_DIR=/tmp/roslog && mkdir -p "$ROS_LOG_DIR"
  ```
- **固定延时不等于就绪**：`TimerAction` 只是"等够时间"，不检查 Nav2 lifecycle
  是否 active。如果机器慢、Gazebo 首次加载卡顿，可能 18s 时 Nav2 还没起来，
  表现为 orchestrator 发了 `/nav_cmd` 但没反应。先把 `task_delay`、`send_delay`
  调大；若反复出现，再上就绪门方案（等 `map→odom` 可用后再拉起 orchestrator）。
- **不要同时起 amcl 和 slam**：两者都发布 `map→odom`，会互相打架。
  `demo_all.launch.py` 用 `localization_mode` 保证只起一个。
