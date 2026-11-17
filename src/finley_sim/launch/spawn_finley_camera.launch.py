'''This launch file points to urdf/Humanoid_URDF_9-10 camera/urdf/Humanoid_URDF_9-10 camera.urdf, 
which is a modified version of the original Humanoid_URDF_9-10.urdf that includes a camera on the head. 
This URDF represents all joints from the waist down as fixed joints to allow for easier testing of 
arm-based IK movements.'''

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    sim_pkg = get_package_share_directory('finley_sim')
    description_pkg = get_package_share_directory('finley_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = os.path.join(sim_pkg, 'worlds', 'finley_world.sdf')
    gz_launch = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
    gz_resource_path = os.path.dirname(description_pkg)

    with open(os.path.join(description_pkg, 'models/Humanoid_URDF_9-10_camera/urdf', 'Humanoid_URDF_9-10_camera.urdf')) as f:
        urdf = f.read()

    # Finds the controller YAML file, then finds the robot URDF file, 
    # then replaces the CONTROLLERS_CONFIG_PATH placeholder with the actual controller file path
    # This all allows for the user of the ROS workspace to seamlessly download, build, and run this launch file
    controllers_path = os.path.join(
        get_package_share_directory('finley_control'),
        'config',
        'controllers.yaml'
    )
    urdf_path = os.path.join(
        get_package_share_directory('finley_description'),
        'models', 'Humanoid_URDF_9-10_camera', 'urdf', 'Humanoid_URDF_9-10_camera.urdf'
    )
    with open(urdf_path, 'r') as file:
        robot_description = file.read()
    robot_description = robot_description.replace(
        'CONTROLLERS_CONFIG_PATH',
        controllers_path
    )

    # Ensures world SDF file can find AprilTag paths 
    os.environ['GZ_SIM_RESOURCE_PATH'] = (
        os.environ.get('GZ_SIM_RESOURCE_PATH', '') 
        + os.pathsep 
        + 'finley_description'
    )

    # This starts the gazebo GUI by calling a launch file in the installed ros_gz_sim package
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-r -v2 {world}'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    # This set the environment variable GZ_SIM_RESOURCE_PATH which essentially allows Gazebo to find the meshes 
    # in the URDF file: <mesh filename="package://finley_description/models/Humanoid_URDF_9-10_camera/meshes/xxxxx.STL" />
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.environ.get('GZ_SIM_RESOURCE_PATH', '') + os.pathsep + gz_resource_path
    )

    # This node build into the Gazebo sim robot_state_publisher packagepublishes the state of 
    # the robot to ROS topics - including joint states - using URDF
    robot_state_pub = Node(
        package='robot_state_publisher', 
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}], 
        output='screen',
    )

    # Keep the name "finley": the bridge config's joint_state topic uses it.
    # This node spawns the robot in Gazebo using the URDF string read above. 
    # The robot is spawned at the origin with a height of base_height above the ground.
    spawn = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=['-name', 'finley', '-string', urdf, '-x', '0', '-y', '0',
                   '-z', '0'],
        output='screen',
    )

    # This node bridges ROS and Gazebo topics. It is configured by the ros_gz_bridge.yaml file,
    # which specifies the topics that the robot can load.
    bridge = Node(
        package='ros_gz_bridge', 
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(sim_pkg, 'config', 'ros_gz_bridge.yaml'),
                     'use_sim_time': True}], 
        output='screen'
    )

    # TF for the camera frames. Keep these in sync with the sensor <pose> in the URDF
    # (CAMERA_LINK / CAMERA_POSE in patch_urdf.py). Args: x y z yaw pitch roll parent child
    # This node orients the camera frame relative to the robot's head frame
    tf_camera = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['0.05', '-0.045', '0', '0', '0', '1.5707963', 'head', 'camera_link'],
    )

    # This node rotates the camera frame to match the XYZ frame used by ROS image processing tools.
    # Z forward, X right, Y down
    tf_optical = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '-1.5707963', '0', '-1.5707963', 'camera_link', 'camera_link_optical'],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', sim_pkg),
        set_gz_resource_path, gz_gui, robot_state_pub, spawn, bridge, tf_camera, tf_optical,
    ])