from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """启动 bag 点云落盘节点（自动检测当前 ros2 bag play 的 bag，保存调平后点云）

    用法:
      ros2 launch bag_cloud_dumper bag_cloud_dumper.launch.py
      ros2 launch bag_cloud_dumper bag_cloud_dumper.launch.py save_every_n:=3   # 每 3 帧保存 1 帧
    """
    save_every_n = LaunchConfiguration('save_every_n')
    return LaunchDescription([
        DeclareLaunchArgument(
            'save_every_n', default_value='1',
            description='每 N 帧保存 1 帧（1=全部保存，2=隔一帧取一帧，3=每三帧取一帧）'),
        Node(
            package='bag_cloud_dumper',
            executable='bag_cloud_dumper_node',
            name='bag_cloud_dumper',
            output='screen',
            parameters=[{'save_every_n': ParameterValue(save_every_n, value_type=int)}],
        ),
    ])
