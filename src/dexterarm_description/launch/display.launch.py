import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_desc = get_package_share_directory('dexterarm_description')
    urdf_path = os.path.join(pkg_desc, 'urdf', 'dexterarm_dual.urdf.xacro')
    rviz_path = os.path.join(pkg_desc, 'rviz', 'dual_arm.rviz')

    use_jsp_arg = DeclareLaunchArgument('use_jsp', default_value='true')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_path, ' use_sim:=false']),
        value_type=str,
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    jsp_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=IfCondition(LaunchConfiguration('use_jsp')),
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_path],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen',
    )

    return LaunchDescription([use_jsp_arg, use_rviz_arg, rsp_node, jsp_node, rviz_node])
