# Commonly used topics in ROS2 swapping

## Topic 1: 
    /joint_trajectory_controller/joint_trajectory
#### Type: 
    trajectory_msgs/msg/JointTrajectory
#### Data Structure:
    # The header is used to specify the coordinate frame and the reference time for
    # the trajectory durations
    std_msgs/Header header
        builtin_interfaces/Time stamp
            int32 sec
            uint32 nanosec
        string frame_id

    # The names of the active joints in each trajectory point. These names are
    # ordered and must correspond to the values in each trajectory point.
    string[] joint_names

    # Array of trajectory points, which describe the positions, velocities,
    # accelerations and/or efforts of the joints at each time point.
    JointTrajectoryPoint[] points
        float64[] positions
        float64[] velocities
        float64[] accelerations
        float64[] effort
        builtin_interfaces/Duration time_from_start
            int32 sec
            uint32 nanosec


## Topic 2: 
    /dynamic_joint_states
#### Type: 
    control_msgs/msg/DynamicJointState
#### Data Structure:
    std_msgs/Header header
        builtin_interfaces/Time stamp
            int32 sec
            uint32 nanosec
        string frame_id

    # List of resource names, e.g. ["arm_joint_1", "arm_joint_2", "gripper_joint"]
    string[] joint_names

    # Key-value pairs representing interfaces and their corresponding values for each joint listed in `joint_names`
    InterfaceValue[] interface_values
        string[] interface_names
        float64[] values

## Topic 3: 
    /joint_states (similar to /dynamic_joint_states)
#### Type: 
    sensor_msgs/msg/JointState
#### Data Structure:
    # This is a message that holds data to describe the state of a set of torque controlled joints.
    #
    # The state of each joint (revolute or prismatic) is defined by:
    #  * the position of the joint (rad or m),
    #  * the velocity of the joint (rad/s or m/s) and
    #  * the effort that is applied in the joint (Nm or N).
    #
    # Each joint is uniquely identified by its name
    # The header specifies the time at which the joint states were recorded. All the joint states
    # in one message have to be recorded at the same time.
    #
    # This message consists of a multiple arrays, one for each part of the joint state.
    # The goal is to make each of the fields optional. When e.g. your joints have no
    # effort associated with them, you can leave the effort array empty.
    #
    # All arrays in this message should have the same size, or be empty.
    # This is the only way to uniquely associate the joint name with the correct
    # states.

    std_msgs/Header header
        builtin_interfaces/Time stamp
            int32 sec
            uint32 nanosec
        string frame_id

    string[] name
    float64[] position
    float64[] velocity
    float64[] effort
