import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_file = os.path.join(
        get_package_share_directory('ensam_of'),
        'urdf',
        'ensam_of.urdf'
    )

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'robot_description': robot_desc,
                    'ignore_timestamp': True
                }
            ],
            remappings=[
                ('/joint_states', '/brazo/joint_states')
            ]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=[
                '-d',
                os.path.expanduser('~/brazo_ros2_ws/src/ensam_of/rviz/brazo_automatic.rviz')
            ]
        )
        
    ])
