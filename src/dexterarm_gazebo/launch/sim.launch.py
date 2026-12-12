import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_desc = get_package_share_directory('dexterarm_description')
    pkg_ctrl = get_package_share_directory('dexterarm_control')
    pkg_gz = get_package_share_directory('dexterarm_gazebo')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    urdf_path = os.path.join(pkg_desc, 'urdf', 'dexterarm_dual.urdf.xacro')
    controllers_yaml = os.path.join(pkg_ctrl, 'config', 'controllers.yaml')
    world_path = os.path.join(pkg_gz, 'worlds', 'dual_arm_world.sdf')
    bridge_yaml = os.path.join(pkg_gz, 'config', 'ros_gz_bridge.yaml')
    rviz_path = os.path.join(pkg_desc, 'rviz', 'dual_arm.rviz')

    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'

    urdf_xml = subprocess.check_output(
        ['xacro', urdf_path, 'use_sim:=true', f'controllers_yaml:={controllers_yaml}'],
        text=True,
    )
    urdf_tmp = os.path.join(tempfile.gettempdir(), 'dexterarm_dual_runtime.urdf')
    with open(urdf_tmp, 'w', encoding='utf-8') as f:
        f.write(urdf_xml)

    sdf_xml = subprocess.check_output(['gz', 'sdf', '-p', urdf_tmp], text=True)
    dual_model = ET.fromstring(sdf_xml).find('model')

    world_tree = ET.parse(world_path)
    world_tree.getroot().find('world').append(dual_model)
    runtime_world = os.path.join(tempfile.gettempdir(), 'dexterarm_dual_world_runtime.sdf')
    world_tree.write(runtime_world, encoding='unicode')

    gz_args = f'-r -s {runtime_world}' if headless else f'-r {runtime_world}'

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf_xml, 'use_sim_time': True}],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_yaml}],
        output='screen',
    )

    watchdog = Node(
        package='dexterarm_gazebo',
        executable='controller_watchdog.py',
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_path],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('sim_rviz')),
        output='screen',
    )

    return [gazebo, rsp, bridge, watchdog, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('sim_rviz', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
