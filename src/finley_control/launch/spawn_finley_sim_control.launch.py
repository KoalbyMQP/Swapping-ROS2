'''This launch file will launch finley in the sim with the camera and start the ros2_control nodes necessary for joint actuation'''

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, IncludeLaunchDescription
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    finley_sim = os.path.join(get_package_share_directory('finley_sim'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    rviz_config_dir = os.path.join(
        get_package_share_directory('finley_control'),
        'rviz',
        'humanoid.rviz')

    # Launch simulation using finley_sim launch file
    finley_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(finley_sim, 'spawn_finley_arm_reduced.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    configure_finley_joints = Node(
        package='finley_control',
        executable='spawn_finley_joints.py',
        output='screen',
    )

    # Start joint_trajectory_controller and joint_state_broadcaster controllers.
    # These controllers belong to the ros2_control controller manager package used for joint actuation
    joint_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    rviz2 =  Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir,'--ros-args', '--log-level', 'error'],
        output='screen')

    # This will ensure that the init node will not be ran unti lthe controllers start
    start_initialization = RegisterEventHandler(OnProcessExit(
        target_action=joint_trajectory_controller,
        on_exit=[configure_finley_joints]
    ))

    process_image = Node(
        package='finley_control',
        executable='process_image.py',
        output='screen',
    )

    return LaunchDescription([finley_sim_launch, joint_trajectory_controller, joint_state_broadcaster, rviz2, start_initialization, process_image])