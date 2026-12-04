# rosbag 录制 / 回放 / 动作桩 / 离线分析 使用说明

用于**把一次仿真的抓取过程录下来，改完代码后离屏重放同一段数据**，
不用反复重跑 Gazebo 去等一个偶发问题。

> 看日志的神器是 `tools/demo_logs.sh`；这套工具解决的是另一件事：
> **同一次输入，改代码前后会得出什么不同结论。**

## 一、能复现什么、不能复现什么

| 层 | 内容 | 能否用 bag 复现 |
|---|---|---|
| ① 感知 | 腕相机/底盘相机图像、相机内参、`/tf`、`/joint_states`、真值 `/gz_pose_info` | ✅ 能。回答"那一次为什么测偏 43 mm" |
| ② 决策 | 编排器用测量值算工具目标、clamp、蠕动、是否吸附 | ✅ 能，但要配合**动作桩**（见第四节） |
| ③ 物理 | 指尖压到方块顶边、方块/车体被顶偏 | ❌ 不能（bag 里没有刚体动力学） |

实践中失败的根因基本都在 ① 和 ②，③ 只是错误目标的后果。
③ 不需要仿真也能判：把"工具目标 + 方块真值"代入指爪包围盒算重叠即可
（指内壁 ±0.06、y±0.03、z 0.02~0.10；方块半个 0.025）。

## 二、六件工具

| 文件 | 作用 |
|---|---|
| `tools/bag_record.sh` | 录制（默认 20 个话题，不含图像） |
| `tools/bag_play.sh` | 回放：自动 `--clock`、给 `/tf_static` 套 transient_local、检测 Gazebo 冲突 |
| `tools/bag_qos_override.yaml` | 上面用到的 QoS 覆盖文件 |
| `tools/mock_arm_server.py` | 动作桩：冒充 `/arm_task`，让编排器决策能跑完 |
| `tools/bag_analyze.py` | **离线分析**：把真值/定位/视觉/目标四路数据对齐打印（第六节） |
| `tools/bag_dump.py` | 通用查看器：直接打印 bag 里任意话题的内容（不用回放 + echo） |

录制产物默认放在**工作区根** `~/ros2_ws/bags/`（不放 `src/`，避免大文件进 git）。

## 三、录制

```bash
tools/bag_record.sh                     # bags/pick_<月日_时分秒>
tools/bag_record.sh fail_creep          # 带后缀，按场景命名
WITH_WRIST=1 tools/bag_record.sh        # 连腕相机图像（只录抓取那几秒！）
WITH_CAM=1   tools/bag_record.sh        # 连底盘相机图像（很大）
COMPRESS=1   tools/bag_record.sh        # zstd 压缩，省 5~10 倍空间
BAG_DIR=/data/bags tools/bag_record.sh  # 换输出目录
```

默认话题（20 个）：

```
/clock /tf /tf_static /joint_states /odom /scan /amcl_pose
/gz_pose_info
/object_detection /object_detection_wrist
/detection_enable /wrist_detection_enable
/cmd_vel /cmd_vel_nav /nav_cmd /nav_status /task_cmd /task_status
/red_cube/attach /red_cube/detach
```

注意事项：

- **结束用 `Ctrl-C`**（rosbag 要正常收尾写 `metadata.yaml`），别 `kill -9`；
- 图像档体积：640×480×3 B × 15 Hz ≈ 13 MB/s（≈800 MB/分钟），只录抓取那几秒；
- **action（`/arm_task`）录不进 bag**：goal 请求走 service，rosbag 只能录话题；
- `/gz_pose_info` 是方块真值，事后算误差全靠它，别省。
- 录完 `ros2 bag info bags/pick_xxx` 确认话题齐了。

## 四、回放（"灌注"）

```bash
tools/bag_play.sh bags/pick_xxx                # 全部话题
tools/bag_play.sh bags/pick_xxx --wrist        # 只放腕相机+位姿（离线验证检测器）
tools/bag_play.sh bags/pick_xxx --start 12.5   # 直接跳到抓取段
tools/bag_play.sh bags/pick_xxx --loop --rate 0.5
tools/bag_play.sh bags/pick_xxx --topics /tf /clock   # --topics 之后原样透传
```

**前置条件（三条都很要紧）**：

1. **先停掉 demo / Gazebo**：仿真和 bag 各有一个 `/clock`，同时开会把时间轴搞乱
   （脚本会检测并拒绝执行，确实要同跑用 `FORCE=1`）；
2. 消费节点必须 `use_sim_time:=true`（本仓库 launch 默认已是）；
3. **回放时不要再起 bridge 和 `robot_state_publisher`**：bag 里已有
   `/tf`、`/tf_static`、`/joint_states`，重复发布会给同一个 child 帧造出两个父。

### 用法 A：验证"测出来是多少"（最常用）

```bash
# 终端1
tools/bag_play.sh bags/pick_wrist --wrist

# 终端2：跑你改过的检测节点，输出改名，别覆盖原数据
ros2 run my_robot_perception aruco_detector --ros-args \
  -p image_topic:=/wrist_camera/image_raw \
  -p caminfo_topic:=/wrist_camera/camera_info \
  -p det_topic:=/object_detection_wrist_new \
  -p enable_topic:=/wrist_detection_enable \
  -p start_enabled:=true -p use_sim_time:=true

# 终端3：把新结果录下来，和 bag 里旧的 /object_detection_wrist 逐帧比
ros2 bag record -o bags/new_det /object_detection_wrist_new
```

比对时坐标都是"相机光学系 → base 系"的点，可用 bag 里的
`/gz_pose_info`（真值）+ `/tf` 换算成误差。

### 用法 B：验证"决策对不对"（配合动作桩）

```bash
# 终端1
tools/bag_play.sh bags/pick_xxx

# 终端2：冒充机械臂，让编排器把整条流程跑完
tools/mock_arm_server.py --ros-args -p use_sim_time:=true

# 终端3：录下它的决策，方便改代码前后 diff
ros2 bag record -o bags/decision_old /arm_task_mirror /task_status
```

（不想回放、只想直接找原因？跳到**第六节**，一条命令读 bag 出结论。）

## 五、动作桩 `mock_arm_server.py`

回放时没人应答 `/arm_task`，编排器会一直等结果 ⇒ 流程卡死。桩收到目标就
立刻成功，于是决策链能完整跑完。

```bash
tools/mock_arm_server.py                          # 每个目标 0.3s 后成功
tools/mock_arm_server.py --delay 2.0              # 模拟慢动作
tools/mock_arm_server.py --abort 3                # 第 3 个目标执行失败（测重试）
tools/mock_arm_server.py --reject 2               # 第 2 个目标被拒绝（测忙时重发）
```

- 每个目标都会打印：`task_type / group_name / named_target / pose / use_cartesian`
  （例：`#1 接受：pose (0.420,0.078,0.680) [笛卡尔]`）；
- 同时把目标镜像到普通话题 **`/arm_task_mirror`**（`std_msgs/String`，
  JSON 含 seq/pose/action），**这个可以录进 bag** ⇒ 新旧代码各录一份即可机械 diff；
- 桩只回答接口、不做运动、不查碰撞与可达性；它只是"打印机"。

## 六、离线分析 `bag_analyze.py`（最省事的"找原因"）

不用连 ROS、不用回放，直接读 bag，把**四路数据按时间对齐**打出来：

```bash
python3 tools/bag_analyze.py bags/pick_xxx
python3 tools/bag_analyze.py bags/pick_xxx --window 0.42 0.45 0.25 --max-rows 40
python3 tools/bag_analyze.py bags/pick_xxx --truth-cube red_cube --sample-hz 2
```

输出六节，各自回答一个问题：

| 节 | 内容 | 回答什么 |
|---|---|---|
| 1 | `/task_status` 时间线 | 流程走到哪一步、失败在哪个阶段 |
| 2 | `/nav_cmd` 导航目标 | 车被命令去哪里 |
| 3 | **底盘视觉 vs 真值** | 视觉给的方块位置准不准（这条最关键） |
| 4 | **车停住时方块在 base_link 系** | 车离方块多远、蠕动有没有改变什么 |
| 5 | 定位 AMCL vs 真值 | 是不是 AMCL 飘了 |
| 6 | `/odom` 累计里程 | 车到底走没走 |

判读规则：

| 第 3 节视觉误差 | 第 5 节定位误差 | 结论 |
|---|---|---|
| ≈0 | 小 | 视觉/停车都正常 ⇒ 去查机械臂与腕相机 |
| **很大** | 小 | **目标从一开始就算错**（抓取点/导航目标跟着错），先修视觉 |
| 小 | 大 | 定位飘了 ⇒ 先修 AMCL |
| ≈0 | 小，但第 4 节 \|y\| 仍 >0.035 | 观测点/停车策略问题（机器人不能横移，>\|0.035\| 就夹不到） |

真实例子（`bags/pick_1203_232002`）：

```
第 5 节 定位        ：平均 21mm、最大 69mm        ⇒ 不是定位问题
第 3 节 视觉 vs 真值：视觉 base(1.031,−0.115) vs 真值(0.981,+0.111)
                     误差 (+50,−226,−85) mm       ⇒ 视觉把方块测偏 22.6cm，y 还反了号
第 4 节 停车后真值  ：(0.565,+0.300) → 蠕动后 (0.343,+0.300)
                     y 恒为 +0.300（理想 0.078） ⇒ 蠕动只改 x，y 永远修不回来
```

结论：不是"导航没到位"，而是**导航忠实地去了一个由错误视觉算出来的点**。
注意当时贴片只有 34×32 px 且 3 帧完全相同 —— 属于**系统性错误**，
多帧取中值救不了，需要在观测点做合理性检查。

## 七、验收：单点注入坏数据（验证"视觉不可信会被拦"）

用来验证编排器的**视觉可信度校验**：故意喂一个偏得很远的检测结果，确认它
**不会**拿这个值去算抓取点（实测事故：偏 213 mm 被采纳，整车开到了错位置）。

### 前置

正常起 demo，等它走到**观测点、进入识别窗口**（日志出现 `已稳定，开始识别`）。

### 注入命令

`ObjectDetection.pose` 是**相机光学系**坐标（不是 base/map 系），填个偏
0.2~0.3 m 的假值即可：

```bash
# 持续注入（Ctrl-C 结束）
ros2 topic pub -r 10 /object_detection my_robot_interfaces/msg/ObjectDetection \
"{class_id: red_cube, confidence: 0.9, bbox: [744,525,34,32],
  pose: {header: {frame_id: camera_link_optical},
         pose: {position: {x: 0.365, y: 0.300, z: 0.757}, orientation: {w: 1.0}}}}"

# 短促注入（2 秒后自动停）——验证"能不能自愈"
ros2 topic pub -r 10 /object_detection my_robot_interfaces/msg/ObjectDetection \
"{...同上...}" & sleep 2; kill %1
```

为什么要 10 Hz：编排器每轮识别**攒 3 帧或等 0.6 s**（`det_collect_n=3`、
`det_collect_time=0.6`）后取中值，速率太低压不住中值。

### 判据

日志（`tools/demo_logs.sh grep 疑似测歪`）：

```
视觉位置 (2.973,2.555) 与参数先验 (2.800,3.000) 差 478mm > 150mm ⇒ 疑似测歪，本轮视觉不采信
[重试] detect 失败：… 重新观测 → 1.0s 后重试（第 1/1 次）
重新进入识别窗口
```

| 注入方式 | 期望行为 |
|---|---|
| **短促注入**（1~2 s） | 先拦截 → 重试窗口采集到真检测 → 继续抓取（自愈） |
| **持续注入** | 先拦截 → 重试 → 仍被污染 → `detect 已重试 1/1 次仍失败，任务终止`，状态 `FAILED`，车停在观测点（**不乱跑、不去抓**） |
| 正常值（偏差 <150 mm） | **不触发**拦截，正常往下走（不能误拒） |

反面判据（出现即说明没生效）：`识别中 → 导航到抓取点` 直接往下走，且导航
目标明显偏离观测点目标 `(1.69,2.82)`。

### 相关参数

| 参数 | 默认 | 作用 |
|---|---|---|
| `vision_max_dev` | 0.15 | 视觉位置与先验 `object_x/object_y` 的允许偏差（m） |
| `det_collect_n` / `det_collect_time` | 3 / 0.6 s | 每轮识别攒几帧、最多等多久 |
| `detect_retries` | 1 | 识别被拒后重新观测几次 |
| `retry_settle` | 1.0 s | 重试前等待（机械臂/底盘停稳） |
| `detect_timeout` | 5.0 s | 识别窗口总超时 |

## 八、常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `Failed to create database directory` | 输出目录不可写，换 `BAG_DIR=` |
| 回放后没有 TF / 节点收不到静态链 | `/tf_static` 需要 transient_local，`bag_play.sh` 已自动带覆盖文件 |
| 回放时车不动、蠕动逻辑不收敛 | 正常：没有 Gazebo，`/odom` 不会更新。决策链能跑到"发出蠕动指令"为止 |
| 时间跳变、节点行为诡异 | 多半是仿真和 bag 同时在发 `/clock`，见第四节第 1 条 |
| 想复现"顶到方块" | 用第一节 ③ 的几何判定，或重跑仿真；bag 里没有物理 |

## 九、典型排查流程

1. 复现失败时立刻 `WITH_WRIST=1 tools/bag_record.sh fail_<场景>`；
2. **先跑 `tools/bag_analyze.py`**（第六节）：一眼看出是定位、视觉、还是停车的问题；
3. 要查"测出来是多少"→ 用法 A；要查"决策对不对"→ 用法 B；
4. 拿决策日志里的工具目标 + 真值算几何，判断指尖会不会碰到方块；
5. 需要时再重跑仿真验证物理结果。
