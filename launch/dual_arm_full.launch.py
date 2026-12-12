import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_gz = get_package_share_directory('dexterarm_gazebo')
    pkg_moveit = get_package_share_directory('dexterarm_moveit_config')

    headless_arg = DeclareLaunchArgument('headless', default_value='false')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gz, 'launch', 'sim.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless'), 'sim_rviz': 'false'}.items(),
    )

    moveit_launch = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_moveit, 'launch', 'move_group.launch.py')),
                launch_arguments={'use_sim_time': 'true', 'moveit_rviz': LaunchConfiguration('use_rviz')}.items(),
            )
        ],
    )

    left_agent = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='dual_arm_coordinator',
                executable='arm_agent',
                name='left_arm_agent',
                parameters=[{'arm_name': 'left', 'use_sim_time': True}],
                output='screen',
            )
        ],
    )

    right_agent = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='dual_arm_coordinator',
                executable='arm_agent',
                name='right_arm_agent',
                parameters=[{'arm_name': 'right', 'use_sim_time': True}],
                output='screen',
            )
        ],
    )

    coordinator = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='dual_arm_coordinator',
                executable='coordinator',
                name='dual_arm_coordinator',
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        headless_arg,
        use_rviz_arg,
        sim_launch,
        moveit_launch,
        left_agent,
        right_agent,
        coordinator,
    ])
