from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # ambil path package robot
    pkg_bumperbot = get_package_share_directory('bumperbot_description')

    urdf_file = os.path.join(pkg_bumperbot, 'urdf', 'bumperbot.urdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()


    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )


    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'bumperbot',
            '-x', '0.25',
            '-y', '0.25',
            '-z', '0.05'
        ],
        output='screen'
    )


    return LaunchDescription([
        robot_state_publisher,
        spawn_robot
    ])