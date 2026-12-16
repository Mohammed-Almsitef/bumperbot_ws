import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bumperbot_description = get_package_share_directory("bumperbot_description")

    # Gazebo looks for package://bumperbot_description/... inside these folders
    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[str(Path(bumperbot_description).parent.resolve())])

    model_arg = DeclareLaunchArgument(name="model", default_value=os.path.join(
        bumperbot_description, "urdf", "bumperbot.urdf.xacro"))

    # empty.sdf, or a world of this package, for example world:=<path>/worlds/test_room.sdf
    world_arg = DeclareLaunchArgument(name="world", default_value="empty.sdf")

    # rviz:=true opens RViz with the LiDAR scan and the camera image
    rviz_arg = DeclareLaunchArgument(name="rviz", default_value="false")

    # gui:=false runs only the simulation server, without the Gazebo window
    gui_arg = DeclareLaunchArgument(name="gui", default_value="true")
    server_only = PythonExpression(["'' if '", LaunchConfiguration("gui"), "' == 'true' else '-s '"])

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]), value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments=[("gz_args", [" -v 4 -r ", server_only, LaunchConfiguration("world")])])

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "bumperbot"])

    # topic@ROS type[Gazebo type, the [ means from Gazebo to ROS 2 only.
    # The sensor topics exist only with the full model, the bridge simply waits for them otherwise.
    # /joint_states is not bridged: the joint_state_broadcaster of ros2_control publishes it.
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        parameters=[{"use_sim_time": True}])

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", os.path.join(bumperbot_description, "rviz", "sensors.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")))

    return LaunchDescription([model_arg, world_arg, rviz_arg, gui_arg, gazebo_resource_path,
                              robot_state_publisher_node, gazebo, gz_spawn_entity,
                              gz_ros2_bridge, rviz_node])
