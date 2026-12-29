"""感知链路一键启动 v2（bringup v2）——前后雷达各一路，一条命令拉齐含「预处理 + 高程障碍物检测」的新链路

与 perception_bringup.launch.py（旧链路）的区别：新增 pointcloud_preprocess 点云预处理与
elevation_obstacle_detection 局部高程差障碍物检测（不再启动 ground_segmentation 与 cluster）；
warning_fusion 的障碍物来源已切到 elevation_obstacle_detection。

环节（对应 README 的启动步骤）：
  0) 数据源（二选一）
       use_bag:=true   回放 rosbag：rosbag2_stone_front / rosbag2_stone_rear
       use_bag:=false  启动真实雷达驱动：默认镭神 lslidar_driver（前后双雷达），
                      lidar_driver:=rslidar 可切速腾 rslidar_sdk
       （两个 bag 里的话题名已是 /front/rslidar_points、/rear/rslidar_points，无需 remap）
  0.5) 雷达数据流监测：前后雷达各一个 lidar_status_monitor 节点，
       订阅 /<side>/lidar_heartbeat -> 发布 /sensing/lidar/<side>/stream_alive（std_msgs/Bool）
  0.75) 点云调平（可选，由 start_leveling 控制，默认 false）：
       - start_leveling:=false（默认）：依赖雷达驱动内置的安装角补偿（lslidar 配置中的
         is_pretreatment + pitch/roll/yaw），驱动直接发布调平后的 /<side>/rslidar_points；
       - start_leveling:=true：额外启动 lidar_leveling 节点
         (/<side>/rslidar_points -> /<side>/rslidar_points_leveled)，
         此时驱动侧不要再做旋转补偿，且 pointcloud_preprocess 的 input_topic 需为
         /<side>/rslidar_points_leveled。
  1) pointcloud_preprocess 点云预处理(扬尘过滤+降采样+高度平滑) -> /<side>/leveled_filtered_smoothed
  2) range_image_segmentation 边坡/沟壑检测 -> /<side>/ditch_cloud、/<side>/ditch_line
  3) elevation_obstacle_detection 局部高程差障碍物检测 -> /<side>/elevation_obstacle/...（warning_fusion 障碍物来源）
  4) warning_fusion       检测信息发布（消抖后的
                          /perception/object_recognition/detection/{front,rear}/objects、
                          /perception/cliff_edge/{front,rear}/points）
  5) rviz2 ×2             可视化        front.rviz / rear.rviz

用法：
  cd <workspace>
  source /opt/ros/galactic/setup.bash && source install/setup.bash

  # 默认：回放 bag（前/后各一个，--loop）+ 全链路 + 两个 rviz
  ros2 launch perception_common perception_bringup_v2.launch.py

  # 真实雷达驱动（不下发 bag）：默认镭神 lslidar_driver
  ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false

  # 切速腾 rslidar_sdk
  ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false lidar_driver:=rslidar

  # 额外启动 lidar_leveling 调平节点（驱动未做安装角补偿时用）
  ros2 launch perception_common perception_bringup_v2.launch.py use_bag:=false start_leveling:=true

  # 换 bag / 不循环 / 调延迟
  ros2 launch perception_common perception_bringup_v2.launch.py \\
      front_bag:=rosbag2_obstacle_front rear_bag:=rosbag2_obstacle_rear \\
      bag_loop:=false bag_delay_s:=5.0

  # 只跑链路不看图（例如已有独立 rviz / 无显示环境）
  ros2 launch perception_common perception_bringup_v2.launch.py start_rviz:=false

  # 工作目录不在 <workspace> 根时，显式指定（bag 与 .rviz 都按它解析）
  ros2 launch perception_common perception_bringup_v2.launch.py \\
      workspace_dir:=/home/promote/wfx/work/lin_gong/perception

注意：
  * bag 与 rviz 配置默认按「运行 ros2 launch 时的当前目录」解析；本文件默认取 cwd，
    所以请在工作区根目录执行（或用 workspace_dir:= 覆盖）。
  * 延迟 bag 播放（bag_delay_s，默认 3s）是为了让下游节点先就位；bag 播放是循环的，
    即使丢开头几帧也不影响后续观察。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _share(pkg, *parts):
    """参数包 share 目录下的路径。"""
    return os.path.join(get_package_share_directory(pkg), *parts)


def _include(pkg, launch_file, launch_arguments=None):
    """包含子包的 launch 文件。"""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share(pkg, 'launch', launch_file)),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _warn(msg):
    """Galactic 的 launch 没有 LogWarn，用 LogInfo + 前缀代替。"""
    return LogInfo(msg=f'[bringup][警告] {msg}')


def _launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def is_true(name):
        return value(name).strip().lower() in ('1', 'true', 'yes', 'on')

    def abs_path(path):
        return path if os.path.isabs(path) else os.path.join(workspace, path)

    workspace = value('workspace_dir') or os.getcwd()

    actions = [
        LogInfo(msg=f'[bringup] 工作目录: {workspace}'),
    ]

    # ---------- 0) 数据源：rosbag 回放 or 雷达驱动（二选一） ----------
    if is_true('use_bag'):
        # 不自动播放 bag，由用户手动 ros2 bag play
        actions.append(
            LogInfo(msg='[bringup] 数据源: 手动回放 rosbag（本 launch 不播放，请自行 ros2 bag play ...）')
        )
    else:
        lidar_driver = value('lidar_driver').strip().lower()
        if lidar_driver == 'rslidar':
            actions.append(LogInfo(msg='[bringup] 数据源: rslidar_sdk 雷达驱动（速腾）'))
            actions.append(
                Node(
                    package='rslidar_sdk',
                    executable='rslidar_sdk_node',
                    name='rslidar_sdk_node',
                    output='screen',
                    # 留空 = 用包内 config/config.yaml（与 `ros2 launch rslidar_sdk start.py` 一致）
                    parameters=[{'config_path': value('rslidar_config_path')}],
                )
            )
        else:
            # 默认镭神：前后各一个驱动节点；监测节点由下面 0.5) 统一启动
            # （传入 start_status_monitor:=false 避免与驱动 launch 内的监测节点重复）
            # 话题 /front/rslidar_points、/rear/rslidar_points（与 bag 及下游链路一致）
            actions.append(LogInfo(msg='[bringup] 数据源: lslidar_driver 雷达驱动（镭神，前后双雷达）'))
            actions.append(_include('lslidar_driver', 'lslidar_ls_double_launch.py',
                                    {'start_status_monitor': 'false'}))

    # ---------- 0.5) 雷达数据流监测：前后各一个节点 ----------
    # 订阅驱动心跳 /<side>/lidar_heartbeat，周期发布数据流是否存活
    # （std_msgs/Bool：true=正常，false=断流/尚未收到数据）到 /sensing/lidar/<side>/stream_alive
    actions.append(LogInfo(msg='[bringup] 雷达数据流监测: lidar_status_monitor front + rear'))
    for side in ('front', 'rear'):
        actions.append(
            Node(
                package='lidar_status_monitor',
                executable='lidar_status_monitor_node',
                name='lidar_status_monitor_node',
                namespace=side,
                parameters=[{
                    'lidar_name': side,
                    'input_topic': 'lidar_heartbeat',
                    'status_topic': f'/sensing/lidar/{side}/stream_alive',
                    'timeout_s': 1.0,
                    'publish_hz': 10.0,
                }],
                output='screen',
            )
        )

    # ---------- 0.75) 点云调平（可选，start_leveling 控制） ----------
    # 默认 false：调平已在驱动内完成（lslidar is_pretreatment + pitch/roll/yaw），
    # 驱动直接发布 /<side>/rslidar_points。
    # true：启动 lidar_leveling，/<side>/rslidar_points -> /<side>/rslidar_points_leveled，
    # 此时预处理节点的 input_topic 需指向 _leveled 话题，且驱动侧不要再做旋转补偿。
    if is_true('start_leveling'):
        actions.append(LogInfo(
            msg='[bringup] 0.75 点云调平: lidar_leveling front + rear '
                '(/<side>/rslidar_points -> /<side>/rslidar_points_leveled)'))
        actions.append(_include('lidar_leveling', 'lidar_leveling.launch.py'))
    else:
        actions.append(LogInfo(
            msg='[bringup] 0.75 点云调平: 已关闭 (start_leveling:=false)，'
                '点云取雷达驱动输出 /<side>/rslidar_points'))

    # ---------- 1~4) 感知链路 ----------

    # 点云预处理（扬尘过滤+降采样+高度平滑）→ /<side>/leveled_filtered_smoothed，
    # 是 elevation_obstacle_detection 与 range_image_segmentation 的输入。
    actions.append(LogInfo(msg='[bringup] 1/4 点云预处理: pointcloud_preprocess'))
    actions.append(_include('pointcloud_preprocess', 'pointcloud_preprocess.launch.py'))

    actions.append(LogInfo(msg='[bringup] 2/4 边坡/沟壑检测: range_image_segmentation'))
    actions.append(_include('range_image_segmentation', 'range_image_segmentation.launch.py'))

    # 局部栅格高程差障碍物检测（warning_fusion 的障碍物来源）
    actions.append(LogInfo(msg='[bringup] 3/4 障碍物检测: elevation_obstacle_detection'))
    actions.append(_include('elevation_obstacle_detection', 'elevation_obstacle_detection.launch.py'))

    actions.append(LogInfo(msg='[bringup] 4/4 报警融合: warning_fusion'))
    actions.append(_include('perception_common', 'warning_fusion.launch.py'))

    # ---------- 5) 可视化 ----------
    if is_true('start_rviz'):
        rviz_nodes = []
        for side, arg_name in (('front', 'front_rviz_config'), ('rear', 'rear_rviz_config')):
            rviz_path = abs_path(value(arg_name))
            if not os.path.isfile(rviz_path):
                actions.append(_warn(f'rviz 配置不存在，已跳过 {side}: {rviz_path}'))
                continue
            rviz_nodes.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name=f'rviz2_{side}',
                    output='log',
                    arguments=['-d', rviz_path],
                )
            )
        if rviz_nodes:
            actions.append(LogInfo(msg='[bringup] 可视化: rviz2 front + rear'))
            actions.append(TimerAction(period=float(value('rviz_delay_s')), actions=rviz_nodes))
    else:
        actions.append(LogInfo(msg='[bringup] 可视化: 已关闭 (start_rviz:=false)'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        # ---- 数据源 ----
        DeclareLaunchArgument(
            'use_bag', default_value='true',
            description='true=回放 rosbag（离线）；false=启动真实雷达驱动（见 lidar_driver）',
        ),
        DeclareLaunchArgument(
            'lidar_driver', default_value='lslidar',
            description='use_bag:=false 时的雷达驱动：lslidar=镭神 lslidar_driver（默认）；'
                        'rslidar=速腾 rslidar_sdk',
        ),
        DeclareLaunchArgument(
            'front_bag', default_value='rosbag2_stone_front',
            description='前雷达 rosbag 目录（相对路径按 workspace_dir 解析）',
        ),
        DeclareLaunchArgument(
            'rear_bag', default_value='rosbag2_stone_rear',
            description='后雷达 rosbag 目录（相对路径按 workspace_dir 解析）',
        ),
        DeclareLaunchArgument(
            'bag_loop', default_value='true',
            description='rosbag 是否 --loop 循环播放',
        ),
        DeclareLaunchArgument(
            'bag_delay_s', default_value='3.0',
            description='延迟多少秒后开始回放 bag（等下游节点就位）',
        ),
        DeclareLaunchArgument(
            'rslidar_config_path', default_value='',
            description='rslidar_sdk 配置文件路径；留空 = 包内 config/config.yaml',
        ),
        # ---- 路径 ----
        DeclareLaunchArgument(
            'workspace_dir', default_value='',
            description='工作区根目录（bag 与 .rviz 的相对路径基准）；留空 = 当前目录',
        ),
        # ---- 可视化 ----
        DeclareLaunchArgument(
            'start_leveling', default_value='false',
            description='是否启动 lidar_leveling 点云调平节点（/<side>/rslidar_points -> '
                        '/<side>/rslidar_points_leveled）；false = 依赖雷达驱动内置旋转补偿',
        ),
        DeclareLaunchArgument(
            'start_rviz', default_value='true', description='是否启动 front/rear 两个 rviz2',
        ),
        DeclareLaunchArgument(
            'front_rviz_config', default_value='front.rviz', description='前雷达 rviz 配置',
        ),
        DeclareLaunchArgument(
            'rear_rviz_config', default_value='rear.rviz', description='后雷达 rviz 配置',
        ),
        DeclareLaunchArgument(
            'rviz_delay_s', default_value='3.0', description='延迟多少秒后启动 rviz2',
        ),
        # ---- 组装 ----
        OpaqueFunction(function=_launch_setup),
    ])
