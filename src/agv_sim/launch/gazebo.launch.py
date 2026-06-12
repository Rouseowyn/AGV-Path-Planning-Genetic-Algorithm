from launch import LaunchDescription
from launch.actions import ExecuteProcess
import os

def generate_launch_description():

    world = os.path.join(
        os.getenv("HOME"),
        "agv_ws/src/agv_sim/worlds/grid_world.world"
    )

    gazebo = ExecuteProcess(
        cmd=["gazebo", "--verbose", world, "-s", "libgazebo_ros_factory.so"],
        output="screen"
    )

    return LaunchDescription([
        gazebo
    ])