import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_robot_nodes(context):
    pkg = get_package_share_directory('finley_sim')
    urdf = xacro.process_file(
        os.path.join(pkg, 'urdf', 'finley.urdf.xacro'),
        mappings={'base_height': LaunchConfiguration('base_height').perform(context)},
    ).toxml()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}],
             output='screen'),
        # Model name must stay "finley": the bridge config's joint_state topic uses it.
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'finley', '-string', urdf, '-x', '0', '-y', '0', '-z', '0'],
             output='screen'),
    ]


def generate_launch_description():
    pkg = get_package_share_directory('finley_sim')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = os.path.join(pkg, 'worlds', 'finley_world.sdf')
    gz_launch = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')

    # Lets Gazebo resolve package://finley_sim/meshes/... (needs the parent of the package dir)
    set_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg))

    gz_with_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-r -v2 {world}'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')))

    # Server only: no window, but the camera sensor still renders and publishes
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-r -s --headless-rendering -v2 {world}'}.items(),
        condition=IfCondition(LaunchConfiguration('headless')))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'ros_gz_bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('base_height', default_value='0.78',
                              description='Chest height above ground in m (feet hang ~0.70 below)'),
        set_resource_path,
        gz_with_gui,
        gz_headless,
        OpaqueFunction(function=make_robot_nodes),
        bridge,
    ])
