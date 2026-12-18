from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # front / rear 两个实例，分别跟踪前后雷达数据流（驱动每帧发布的 Header 心跳）。
    # 输入话题按 namespace 解析：namespace=front 且 input_topic=lidar_heartbeat
    #   -> 订阅 /front/lidar_heartbeat；输出绝对话题 /sensing/lidar/<side>/stream_alive
    #   （std_msgs/Bool：true=正常，false=断流）
    front_monitor = Node(
        package='lidar_status_monitor',
        executable='lidar_status_monitor_node',
        name='lidar_status_monitor_node',
        namespace='front',
        parameters=[{
            'lidar_name': 'front',
            'input_topic': 'lidar_heartbeat',
            'status_topic': '/sensing/lidar/front/stream_alive',
            'timeout_s': 1.0,
            'publish_hz': 10.0,
        }],
        output='screen',
    )

    rear_monitor = Node(
        package='lidar_status_monitor',
        executable='lidar_status_monitor_node',
        name='lidar_status_monitor_node',
        namespace='rear',
        parameters=[{
            'lidar_name': 'rear',
            'input_topic': 'lidar_heartbeat',
            'status_topic': '/sensing/lidar/rear/stream_alive',
            'timeout_s': 1.0,
            'publish_hz': 10.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        front_monitor,
        rear_monitor,
    ])
