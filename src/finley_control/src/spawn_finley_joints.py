#!/usr/bin/env python3

'''This file contains a node for setting initial joint positions of the robot. It is used in the spawn_finley_camera.launch.py 
file to set the initial joint positions of the robot for testing'''

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TwistStamped, PoseStamped
from scipy.spatial.transform import Rotation 
from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer
import tf2_geometry_msgs
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
from rclpy.duration import Duration

import math
import time
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

from rclpy.callback_groups import ReentrantCallbackGroup

# This node, upon being ran, will simply publish a JointTrajectory to topic joint_trajectory_controller/joint_trajectory\
# for all motors to move to the 0 position
class SpawnFinleyJoints(Node):
    def __init__(self):

        super().__init__('spawn_finley_joints')

        # listen for joint states
        self.joint_broadcase_sub = self.create_subscription(
            DynamicJointState,
            '/dynamic_joint_states',
            self.set_to_zero,
            10)

        # intit publisher for publishing joint trajectories
        self.joint_publisher = self.create_publisher(JointTrajectory, 
                                                     'joint_trajectory_controller/joint_trajectory', 
                                                     10)
     
    def set_to_zero(self, msg: DynamicJointState):

        zero_traj = JointTrajectory()

        # For every joint in DynamicJointState, use the name to build a JointTrajectory that sends all these joints to 0
        zero_traj.joint_names = msg.joint_names

        point = JointTrajectoryPoint()
        point.positions = [0.0] * len(msg.joint_names)

        point.time_from_start.sec = 2
        point.time_from_start.nanosec = 0

        zero_traj.points.append(point)

        self.joint_publisher.publish(zero_traj)

        # This will kill the node after the first time the joint states are recieved and the trajectory is published
        # This ensures that the node does not keep publishing 0 trajectories as dynamic_joint_states gets republished
        rclpy.shutdown()

    
def main(args=None):
    rclpy.init(args=args)

    node = SpawnFinleyJoints()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt: # when 'ctrl + C' is pressed
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()