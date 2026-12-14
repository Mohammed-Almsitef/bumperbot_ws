from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    talker = Node(
        package="bumperbot_py_examples",
        executable="simple_publisher")
    return LaunchDescription([talker])
