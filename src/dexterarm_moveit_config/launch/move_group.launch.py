import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg_desc = get_package_share_directory('dexterarm_description')
    pkg_moveit = get_package_share_directory('dexterarm_moveit_config')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    moveit_rviz_arg = DeclareLaunchArgument('moveit_rviz', default_value='true')

    moveit_config = (
        MoveItConfigsBuilder('dexterarm_dual', package_name='dexterarm_moveit_config')
        .robot_description(file_path=os.path.join(pkg_desc, 'urdf', 'dexterarm_dual.urdf.xacro'))
        .robot_description_semantic(file_path=os.path.join(pkg_moveit, 'config', 'dexterarm_dual.srdf'))
        .robot_description_kinematics(file_path=os.path.join(pkg_moveit, 'config', 'kinematics.yaml'))
        .joint_limits(file_path=os.path.join(pkg_moveit, 'config', 'joint_limits.yaml'))
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .trajectory_execution(file_path=os.path.join(pkg_moveit, 'config', 'moveit_controllers.yaml'))
        .sensors_3d(file_path=os.path.join(pkg_moveit, 'config', 'sensors_3d.yaml'))
        .to_moveit_configs()
    )

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_moveit, 'rviz', 'moveit_dual.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        condition=IfCondition(LaunchConfiguration('moveit_rviz')),
        output='screen',
    )

    return LaunchDescription([use_sim_time_arg, moveit_rviz_arg, move_group_node, rviz_node])
