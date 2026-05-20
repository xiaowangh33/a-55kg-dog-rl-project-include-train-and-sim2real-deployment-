from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """启动 SOEM ROS2 节点的示例 launch 文件。"""
    return LaunchDescription([
        Node(
            package='soem_ros2_node',
            executable='soem_motor_node',
            name='soem_motor_node',
            output='screen',
            parameters=[{
                'ifname': 'enp2s0',          # 根据实际网卡名称修改
                'cycle_time_us': 2000,
                'use_csp_mode': True
            }]
        )
    ])

