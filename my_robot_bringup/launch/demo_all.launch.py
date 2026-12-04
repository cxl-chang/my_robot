# my_robot_bringup/launch/demo_all.launch.py
# 一键启动完整流程：Gazebo → 定位+Nav2 → 导航命令节点 → ArUco 检测
#                    → 机械臂命令节点 → 任务编排 →（可选）自动下发任务
#
# 原来需要手敲 6 条命令，现在 1 条：
#   ros2 launch my_robot_bringup demo_all.launch.py \
#     obs_x:=2.2 obs_y:=3.0 obs_yaw:=-0.13 \
#     task_object_id:=red_cube place_x:=0.36 place_y:=4.5 place_yaw:=0.0
#
# 只起底盘+导航，任务手发（反复调试不同目标点时）：
#   ros2 launch my_robot_bringup demo_all.launch.py auto_task:=false
#   ros2 topic pub --once /task_cmd my_robot_interfaces/msg/TaskCommand \
#     "{object_id: 'red_cube', place_frame_id: 'map', place_x: 0.36, place_y: 4.5, place_yaw: 0.0}"
#
# 复用已在运行的 Gazebo（只重启上层，省去每次重开仿真）：
#   ros2 launch my_robot_bringup demo_all.launch.py use_gazebo:=false nav_delay:=1.0
#
# 时序（相对 t=0，全部可用参数覆盖，不用改代码）：
#   t=0                    Gazebo + robot_state_publisher + bridge + 控制器 + move_group
#   t=gazebo_delay  (8s)   my_robot_commander（MoveIt 手臂/夹爪唯一执行入口）
#   t=nav_delay     (10s)  AMCL/SLAM + Nav2 + RViz + nav_commander + aruco_detector
#   t=arm_delay     (14s)  my_robot_commander（与 arm 相关，默认与 nav 同批）
#   t=task_delay    (18s)  task_orchestrator
#   t=send_delay    (20s)  task_sender（仅 auto_task:=true）
#
# 注意：amcl 模式的 set_initial_pose 自身还有 initial_delay(默认 5s)，
#       所以 18s 才起 orchestrator 是留了余量的。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource, PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('my_robot_bringup')
    nav2_dir = get_package_share_directory('my_robot_nav2')

    # ---------------- 开关 ----------------
    use_gazebo = LaunchConfiguration('use_gazebo')
    use_rviz = LaunchConfiguration('use_rviz')
    use_arm = LaunchConfiguration('use_arm')
    auto_task = LaunchConfiguration('auto_task')
    localization_mode = LaunchConfiguration('localization_mode')

    # ---------------- 时序 ----------------
    nav_delay = LaunchConfiguration('nav_delay')
    arm_delay = LaunchConfiguration('arm_delay')
    task_delay = LaunchConfiguration('task_delay')
    send_delay = LaunchConfiguration('send_delay')

    # ---------------- 定位 / 地图 ----------------
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    use_initial_pose = LaunchConfiguration('use_initial_pose')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')
    initial_delay = LaunchConfiguration('initial_delay')

    # ---------------- 编排 / 任务 ----------------
    obs_x = LaunchConfiguration('obs_x')
    obs_y = LaunchConfiguration('obs_y')
    obs_yaw = LaunchConfiguration('obs_yaw')
    obs_frame = LaunchConfiguration('obs_frame')
    enable_pick = LaunchConfiguration('enable_pick')
    grasp_forward = LaunchConfiguration('grasp_forward')
    tool_x = LaunchConfiguration('tool_x')
    tool_y = LaunchConfiguration('tool_y')
    object_x = LaunchConfiguration('object_x')
    object_y = LaunchConfiguration('object_y')
    vision_max_dev = LaunchConfiguration('vision_max_dev')
    grasp_tol = LaunchConfiguration('grasp_tol')
    grasp_compensate_xy = LaunchConfiguration('grasp_compensate_xy')
    grasp_auto = LaunchConfiguration('grasp_auto')
    pregrasp_z = LaunchConfiguration('pregrasp_z')
    grasp_z = LaunchConfiguration('grasp_z')
    lift_z = LaunchConfiguration('lift_z')
    place_standoff = LaunchConfiguration('place_standoff')
    place_approach_z = LaunchConfiguration('place_approach_z')
    place_down_z = LaunchConfiguration('place_down_z')
    attach_enabled = LaunchConfiguration('attach_enabled')
    wrist_enable = LaunchConfiguration('wrist_enable')
    attach_gate = LaunchConfiguration('attach_gate')
    fail_inject = LaunchConfiguration('fail_inject')
    fail_inject_always = LaunchConfiguration('fail_inject_always')
    wrist_detector = LaunchConfiguration('wrist_detector')
    retry_enable = LaunchConfiguration('retry_enable')
    pick_retries = LaunchConfiguration('pick_retries')
    place_retries = LaunchConfiguration('place_retries')
    grasp_park_margin = LaunchConfiguration('grasp_park_margin')
    scene_tables = LaunchConfiguration('scene_tables')
    scene_cube = LaunchConfiguration('scene_cube')
    scene_attach = LaunchConfiguration('scene_attach')
    scene_place_table = LaunchConfiguration('scene_place_table')
    scene_cube_source = LaunchConfiguration('scene_cube_source')
    use_detachable = LaunchConfiguration('use_detachable')
    gz_args = LaunchConfiguration('gz_args')
    arm_timeout = LaunchConfiguration('arm_timeout')
    detect_rate = LaunchConfiguration('detect_rate')
    task_object_id = LaunchConfiguration('task_object_id')
    place_frame_id = LaunchConfiguration('place_frame_id')
    place_x = LaunchConfiguration('place_x')
    place_y = LaunchConfiguration('place_y')
    place_yaw = LaunchConfiguration('place_yaw')
    place_via = LaunchConfiguration('place_via')
    place_via_dist = LaunchConfiguration('place_via_dist')

    declared_args = [
        # --- 开关 ---
        DeclareLaunchArgument(
            'use_gazebo', default_value='true',
            description='是否启动 Gazebo 仿真（false 则复用已在运行的仿真）'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动 RViz'),
        DeclareLaunchArgument(
            'use_arm', default_value='true',
            description='是否启动 my_robot_commander（MoveIt 手臂/夹爪执行入口）'),
        DeclareLaunchArgument(
            'auto_task', default_value='true',
            description='启动后自动下发一次 /task_cmd'),
        DeclareLaunchArgument(
            'localization_mode', default_value='amcl',
            description="定位方式：'amcl'（固定地图）或 'slam'（在线建图）"),

        # --- 时序（秒）---
        DeclareLaunchArgument(
            'nav_delay', default_value='10.0',
            description='定位+Nav2 的启动延时（等 Gazebo/时钟/控制器就绪）'),
        DeclareLaunchArgument(
            'arm_delay', default_value='10.0',
            description='my_robot_commander 的启动延时'),
        DeclareLaunchArgument(
            'task_delay', default_value='18.0',
            description='task_orchestrator 的启动延时（等 Nav2 active + AMCL 初值）'),
        DeclareLaunchArgument(
            'send_delay', default_value='20.0',
            description='自动下发任务的延时'),

        # --- 定位 / 地图 ---
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用仿真时钟（Gazebo 模式必须 true）'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(
                nav2_dir, 'config', 'my_world.yaml'),
            description='固定地图 yaml 路径（仅 amcl 模式使用）'),
        DeclareLaunchArgument(
            'use_initial_pose', default_value='true',
            description='amcl 模式自动发布初始位姿（省去 RViz 手动 2D Pose Estimate）'),
        DeclareLaunchArgument(
            'initial_x', default_value='0.0', description='初始位姿 x (map 系)'),
        DeclareLaunchArgument(
            'initial_y', default_value='0.0', description='初始位姿 y (map 系)'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='0.0', description='初始朝向 yaw (rad)'),
        DeclareLaunchArgument(
            'initial_delay', default_value='5.0',
            description='amcl 启动后多少秒发布初始位姿'),

        # --- 编排参数 ---
        DeclareLaunchArgument(
            'obs_x', default_value='1.84',
            description='物体观测点 map x（人工确认能识别的位置）'),
        DeclareLaunchArgument(
            'obs_y', default_value='2.82', description='物体观测点 map y'),
        DeclareLaunchArgument(
            'obs_yaw', default_value='0.0',
            description='观测点朝向 rad（面朝 +X 约为 0）'),
        DeclareLaunchArgument(
            'obs_frame', default_value='map', description='观测点坐标系'),

        # --- M12/M13 抓取与放置 ---
        DeclareLaunchArgument(
            'enable_pick', default_value='true',
            description='是否执行真实抓取（false = 退回 M9 占位行为，只导航）'),
        DeclareLaunchArgument(
            'grasp_forward', default_value='0.175',
            description='观测点→抓取点沿朝向前进的距离 m（竖直下抓的可达范围限制）'),
        DeclareLaunchArgument(
            'tool_x', default_value='0.42',
            description='抓取时物体在 base_link 系的 x'),
        DeclareLaunchArgument(
            'tool_y', default_value='0.078',
            description='抓取时物体在 base_link 系的 y'),
        DeclareLaunchArgument(
            'object_x', default_value='2.8',
            description='方块世界 x（map 系）：抓取前用它校验机械臂够不够得到'),
        DeclareLaunchArgument(
            'object_y', default_value='3.0',
            description='方块世界 y（map 系）：抓取前用它校验机械臂够不够得到'),
        DeclareLaunchArgument(
            'vision_max_dev', default_value='0.15',
            description='视觉位置与 object_x/object_y 先验允许的偏差(m)。超过就判'
                        '视觉测歪、重新观测（实测事故：偏 213mm 被采纳后车被带到'
                        '错位置）。方块位置会变时按需放宽'),
        DeclareLaunchArgument(
            'grasp_tol', default_value='0.03',
            description='抓取点允许偏差 m，超过则判失败（防空抓+假吸附）'),
        DeclareLaunchArgument(
            'grasp_compensate_xy', default_value='0.30',
            description='偏差在此范围内则直接改用实测方块位置当 IK 目标 m'),
        DeclareLaunchArgument(
            'grasp_auto', default_value='true',
            description='按观测点实际距离自动标定前进距离（换观测点后不必手标 '
                        'grasp_forward/tool_y；关掉则用固定值）'),
        DeclareLaunchArgument(
            'pregrasp_z', default_value='0.68',
            description='预抓取工具高度（自由规划用，要高于可规划下限 ~0.45）'),
        DeclareLaunchArgument(
            'grasp_z', default_value='0.58',
            description='抓取工具高度（笛卡尔下压终点）。这个值由指爪长度决定：'
                        '指爪底端 = grasp_z-0.10 = 0.48 = 取件台面（台面 0.48/方块中心 0.505）。'
                        '⚠ 不能低于 0.55：工具 z<0.52 时手腕要擦过肩部、全部 IK 解自碰'
                        '且完整包住方块。改指关节 origin 的 z 必须同步改这里'),
        DeclareLaunchArgument(
            'lift_z', default_value='0.70', description='抬起工具高度'),
        DeclareLaunchArgument(
            'place_standoff', default_value='0.42',
            description='机器人在放置点前方多远停车'),
        DeclareLaunchArgument(
            'place_approach_z', default_value='0.72', description='预放置工具高度'),
        DeclareLaunchArgument(
            'place_down_z', default_value='0.595',
            description='下放工具高度（= 放置台面 0.40 + 0.095）。'
                        '注意：机械臂"可规划"的最低工具高度约 0.45，'
                        '比它的 IK 可达范围更严，别往低调'),
        DeclareLaunchArgument(
            'arm_timeout', default_value='60.0',
            description='单个手臂动作的规划+执行超时（秒）。'
                        '与 Gazebo/Nav2/识别同机运行时 CPU 紧张、规划变慢，'
                        '实测 25s 会不够'),
        DeclareLaunchArgument(
            'detect_rate', default_value='5.0',
            description='ArUco 检测限频（Hz），0=不限频。'
                        '不限频时它每帧最多跑 12 遍 detectMarkers（放大到 2 倍'
                        '即 2560x1920），在看不到标签的空转期会把 CPU 打满，'
                        '拖慢 Nav2 与 MoveIt'),
        DeclareLaunchArgument(
            'attach_enabled', default_value='true',
            description='是否用 DetachableJoint 吸附（仿真抓取可靠性）'),
        # --- 腕相机相对对齐（解决"夹爪顶在方块上/夹偏"）---
        DeclareLaunchArgument(
            'wrist_enable', default_value='true',
            description='抓取前用腕相机做相对对齐、抓取高度做复核'),
        DeclareLaunchArgument(
            'attach_gate', default_value='true',
            description='腕相机复核超差就不吸附（拦截"顶上去也算抓到"的假抓取）'),
        # --- MoveIt 碰撞世界（把方块/台子放进 planning scene）---
        # 逐级验证用：\n        #   ① 先只开 scene_tables，RViz 里应看到取件台；
        #   ② 再开 scene_cube，识别后应看到方块（日志打印真值/参数偏差）；
        #   ③ 抓一次，若会撞方块，下压应变成"路径碰撞"失败；
        #   ④ scene_attach 负责抓起后挂到夹爪；
        #   ⑤ 最后再开 scene_place_table。
        DeclareLaunchArgument(
            'fail_inject', default_value='',
            description='【测试钩子】人为注入失败验证重试：nav/detect/pick/place，'
                        '逗号分隔可多个；默认空=关闭'),
        DeclareLaunchArgument(
            'fail_inject_always', default_value='false',
            description='注入失败时每次都触发（重试也失败，用来验证次数耗尽）'),
        DeclareLaunchArgument(
            'wrist_detector', default_value='true',
            description='是否再起一个检测节点订阅腕部相机（/wrist_camera/*），'
                        '结果发到 /object_detection_wrist'),
        DeclareLaunchArgument(
            'retry_enable', default_value='true',
            description='失败自动重试（M15）：按阶段分类，各自次数独立'),
        DeclareLaunchArgument(
            'pick_retries', default_value='1',
            description='抓取失败重试次数（收臂+复检+重抓；已吸附会先脱开）'),
        DeclareLaunchArgument(
            'place_retries', default_value='1',
            description='放置失败重试次数（重跑放置序列）'),
        DeclareLaunchArgument(
            'grasp_park_margin', default_value='0.20',
            description='抓取点提前这么多米停车：Nav2 只做粗到位，最后一段用 /cmd_vel 蠕动闭环'),
        DeclareLaunchArgument(
            'scene_tables', default_value='true',
            description='把取件台加进 MoveIt 碰撞世界（第①步）'),
        DeclareLaunchArgument(
            'scene_cube', default_value='true',
            description='把方块加进 MoveIt 碰撞世界（第②步）'),
        DeclareLaunchArgument(
            'scene_attach', default_value='true',
            description='抓起后把方块从世界摘掉、挂到夹爪（第④步）'),
        DeclareLaunchArgument(
            'scene_place_table', default_value='true',
            description='把放置台也加进碰撞世界（第⑤步）'),
        DeclareLaunchArgument(
            'scene_cube_source', default_value='truth',
            description='方块位姿来源：truth=Gazebo 真值 /gz_pose_info，'
                        'param=object_x/object_y 参数'),
        DeclareLaunchArgument(
            'gz_args',
            default_value=os.path.join(
                bringup_dir, 'worlds', 'test_world.sdf') + ' -r',
            description='Gazebo 启动参数。默认就是带 GUI 加载 test_world.sdf，'
                        '与 my_robot_gazebo.launch.xml 保持一致。'
                        '无 GUI 跑法：gz_args:="-s -r <world.sdf 绝对路径>"'
                        '（注意：这里必须给非空默认值 —— 空串会覆盖掉 '
                        'my_robot_gazebo.launch.xml 里的默认 world，'
                        '导致 gz sim 起一个空世界、场景里没有台子和方块）'),
        DeclareLaunchArgument(
            'use_detachable', default_value='true',
            description='是否给夹爪挂 DetachableJoint 插件（需与 attach_enabled 一致）'),

        # --- 任务参数 ---
        DeclareLaunchArgument(
            'task_object_id', default_value='red_cube',
            description='要抓取的物体类别'),
        DeclareLaunchArgument(
            'place_frame_id', default_value='map', description='放置点坐标系'),
        DeclareLaunchArgument(
            'place_x', default_value='0.36',
            description='放置点 x。比台心(0.5)西 0.14m：车停 x=-0.06，落点距台面'
                        '西沿 13.5cm（原 0.3 时只有 10cm，方块近面余量 7.5cm，'
                        '实测出现过边缘掉落）'),
        DeclareLaunchArgument(
            'place_y', default_value='4.5', description='放置点 y'),
        DeclareLaunchArgument(
            'place_yaw', default_value='0.0', description='放置点朝向 rad'),
        DeclareLaunchArgument(
            'place_via', default_value='true',
            description='放置前先退到停车点后方转好朝向（避免贴台子原地旋转）'),
        DeclareLaunchArgument(
            'place_via_dist', default_value='0.5',
            description='"先退后进"的后退距离 m'),
    ]

    # ================= 1) Gazebo（t=0） =================
    # 注意：gz_args 在这里必须给一个非空默认值。IncludeLaunchDescription 传空串
    # 会覆盖掉 my_robot_gazebo.launch.xml 自己的默认 world，gz sim 就会起空世界
    # （没有台子、没有方块）。所以这里的默认值复制了那边的默认世界路径。
    gazebo_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'my_robot_gazebo.launch.xml')),
        launch_arguments={
            'use_detachable': use_detachable,
            'gz_args': gz_args,
        }.items(),
        condition=IfCondition(use_gazebo))

    # ================= 2) 定位 + Nav2（t=nav_delay） =================
    # AMCL 固定地图模式
    amcl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'amcl_bringup.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': use_rviz,
            'map': map_yaml,
            'use_initial_pose': use_initial_pose,
            'initial_x': initial_x,
            'initial_y': initial_y,
            'initial_yaw': initial_yaw,
            'initial_delay': initial_delay,
        }.items(),
        condition=LaunchConfigurationEquals('localization_mode', 'amcl'))

    # SLAM 在线建图模式
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'nav_bringup.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': use_rviz,
        }.items(),
        condition=LaunchConfigurationEquals('localization_mode', 'slam'))

    # 导航命令节点：/nav_cmd → Nav2 navigate_to_pose，回 /nav_status
    nav_commander_node = Node(
        package='my_robot_nav_commander',
        executable='nav_commander',
        name='nav_commander',
        output='screen')

    # ArUco 物体检测：/camera/image_raw → /object_detection
    aruco_node = Node(
        package='my_robot_perception',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[{'max_rate_hz': detect_rate}])

    # 腕部相机检测器：同一份节点代码，只换话题（image_topic/caminfo_topic/det_topic）
    # 识别开关用独立话题 /wrist_detection_enable —— 它只在"抓取前相对对齐"那一刻需要开，
    # 平时关掉省 CPU。start_enabled=true 便于手动验证（先用 RViz + 话题确认能看到方块）。
    wrist_aruco_node = Node(
        package='my_robot_perception',
        executable='aruco_detector',
        name='wrist_aruco_detector',
        output='screen',
        parameters=[{
            'max_rate_hz': 10.0,
            'image_topic': '/wrist_camera/image_raw',
            'caminfo_topic': '/wrist_camera/camera_info',
            'det_topic': '/object_detection_wrist',
            'enable_topic': '/wrist_detection_enable',
            'start_enabled': True,
        }],
        condition=IfCondition(wrist_detector))

    nav_group = TimerAction(
        period=nav_delay,
        actions=[amcl_launch, slam_launch, nav_commander_node,
                 aruco_node, wrist_aruco_node])

    # ================= 3) 机械臂执行入口（t=arm_delay） =================
    # 订阅 /pose_cmd、/joint_cmd、/gripper_cmd（话题）与 /arm_task（action），
    # 驱动 MoveIt 的 arm / gripper 组。这是抓取放置的唯一执行入口。
    #
    # 必须走它自己的 launch 而不是裸 Node：MoveGroupInterface 需要
    # robot_description 等一整组 MoveIt 参数，launch 里用 MoveItConfigsBuilder
    # 注入；直接 ros2 run 会 "Unable to construct robot model" 然后 abort。
    arm_commander_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('my_robot_commander_cpp'),
                'launch', 'commander.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_arm))

    arm_group = TimerAction(period=arm_delay, actions=[arm_commander_launch])

    # ================= 4) 任务编排（t=task_delay） =================
    orchestrator_node = Node(
        package='my_robot_task_orchestrator',
        executable='task_orchestrator',
        name='task_orchestrator',
        output='screen',
        parameters=[{
            'obs_x': obs_x,
            'obs_y': obs_y,
            'obs_yaw': obs_yaw,
            'obs_frame': obs_frame,
            'enable_pick': enable_pick,
            'grasp_forward': grasp_forward,
            'tool_x': tool_x,
            'tool_y': tool_y,
            'object_x': object_x,
            'object_y': object_y,
            'vision_max_dev': vision_max_dev,
            'grasp_tol': grasp_tol,
            'grasp_compensate_xy': grasp_compensate_xy,
            'grasp_auto': grasp_auto,
            'pregrasp_z': pregrasp_z,
            'grasp_z': grasp_z,
            'lift_z': lift_z,
            'place_standoff': place_standoff,
            'place_approach_z': place_approach_z,
            'place_down_z': place_down_z,
            'place_via': place_via,
            'place_via_dist': place_via_dist,
            'attach_enabled': attach_enabled,
            'wrist_enable': wrist_enable,
            'attach_gate': attach_gate,
            'fail_inject': fail_inject,
            'fail_inject_always': fail_inject_always,
            'retry_enable': retry_enable,
            'pick_retries': pick_retries,
            'place_retries': place_retries,
            'grasp_park_margin': grasp_park_margin,
            'scene_tables': scene_tables,
            'scene_cube': scene_cube,
            'scene_attach': scene_attach,
            'scene_place_table': scene_place_table,
            'scene_cube_source': scene_cube_source,
            'arm_timeout': arm_timeout,
        }])

    task_group = TimerAction(period=task_delay, actions=[orchestrator_node])

    # ================= 5) 自动下发任务（t=send_delay） =================
    task_sender_node = Node(
        package='my_robot_task_orchestrator',
        executable='task_sender',
        name='task_sender',
        output='screen',
        condition=IfCondition(auto_task),
        parameters=[{
            'object_id': task_object_id,
            'place_frame_id': place_frame_id,
            'place_x': place_x,
            'place_y': place_y,
            'place_yaw': place_yaw,
            # 自身再等 2s，并等 /task_cmd 真的有订阅者（orchestrator 起来）再发
            'delay': 2.0,
            'wait_for_subscriber': True,
            'wait_timeout': 60.0,
        }])

    send_group = TimerAction(period=send_delay, actions=[task_sender_node])

    return LaunchDescription(
        declared_args +
        [gazebo_launch, nav_group, arm_group, task_group, send_group])
