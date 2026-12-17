from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """启动感知侧「检测信息发布节点」（消抖后的 /perception/* 检测话题唯一发布者）

    输入（检测实例的原始检测结果）:
      /front|rear/elevation_obstacle/boxs                            （障碍物，Boxs）
      /range_image_segmentation_{front,rear}/cliff_edge_points_raw   （边坡，CliffEdgePoints）
    输出（前/后雷达分路，不再发布停车信号）:
      /perception/object_recognition/detection/{front,rear}/objects  （DetectedObjects）
      /perception/cliff_edge/{front,rear}/points                     （CliffEdgePoints）
    """

    pkg_share = get_package_share_directory('perception_common')
    config_file = os.path.join(pkg_share, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='perception_common',
            executable='warning_fusion_node',
            name='warning_fusion',
            output='screen',
            parameters=[config_file],
        ),
    ])
