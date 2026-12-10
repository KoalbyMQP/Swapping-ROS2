#!/usr/bin/env python3

'''This node is responsible for subscribing to an AprilTag pose and solving Inverse Kinematics to send the wrist joint
to that pose. IK Solver can be called with an action. It will take in a pose and return the joint values necessary to reach that pose'''

import os
import math

from ament_index_python.packages import get_package_share_directory
import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, Pose
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf_transformations import quaternion_from_euler, quaternion_multiply
from ikpy.chain import Chain
from ikpy.utils import geometry
from rclpy.action import ActionServer
from finley_control.srv import SolveArmIK
from finley_control.msg import JointTargets

from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs

urdf_path = os.path.join(
    get_package_share_directory('finley_description'),
    'models', 'Humanoid_URDF_9-10_arm_reduced', 'urdf', 'Humanoid_URDF_9-10_arm_reduced.urdf'
)

class ArmIKSolver(Node):

    def __init__(self):
        super().__init__('arm_ik_solver')

        cb = ReentrantCallbackGroup()

        self.right_chain = Chain.from_urdf_file(urdf_path, 
                                          base="chest", 
                                          tip="hand_right", 
                                          active_links_mask=[False, True, True, True, True, False])
        self.left_chain = Chain.from_urdf_file(urdf_path, 
                                          base="chest", 
                                          tip="hand_left", 
                                          active_links_mask=[False, True, True, True, True, False])

        print("right_chain: ",self.right_chain)

        self.solve_arm_ik = self.create_service(
            SolveArmIK,
            '/solve_arm_ik',
            self.solve_ik,
            callback_group=cb
        )

    def solve_ik(self, request, response):
        goal_pose = request.pose_stamped.pose
        # Rotate origianl quaternion so that hand approach axis is along the AprilTag normal
        # We will likely get rid of this once we have the AprilTag + swap station + tf transform system
        quat = [goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z, goal_pose.orientation.w]
        quat = self.rotate_about_z(quat)

        # Turn target orientation into rotation matrix for IKPY
        rotation = geometry.quaternion_to_rotation_matrix(quat)

        if goal_pose.position.x >= 0.0:
            chain = self.left_chain
        else:
            chain = self.right_chain

        # Calculate joint positions necessary to achieve desired pose using IKPY
        joint_angles = chain.inverse_kinematics(
            target_position=[goal_pose.position.x, goal_pose.position.y, goal_pose.position.z],
            target_orientation=rotation,
            orientation_mode="all")

        # Calculate achieved position using IK joint values and FK
        achieved_frame = chain.forward_kinematics(joint_angles)
        achieved_pos = achieved_frame[:3, 3] # get XYZ values of achieved pose transformation matrix

        # Determine if our IK joint_positions will actually reach the goal
        # using difference between achieved and goal XYZ values
        goal_position = [goal_pose.position.x, goal_pose.position.y, goal_pose.position.z]
        error = np.linalg.norm(goal_position - achieved_pos)
        if error > 0.01:
            self.get_logger().warn(f'Goal position is {error}m out of reach')
            response.success = False
            response.msg = f'Goal position is {error}m out of reach'
            return response

        # Build response if we have found a successful IK solution
        response.success = True
        response.msg = 'IK solution found'
        # Include joint names of only active joints in the chain
        response.joint_targets.joint_names = [
            link.name
            for link, active in zip(chain.links, chain.active_links_mask)
            if active
        ]
        # Include joint targets of only active joints in the chain
        response.joint_targets.joint_angles = [
            float(angle)
            for angle, active in zip(joint_angles, chain.active_links_mask)
            if active
        ]

        return response
    
    # Helper function to rotate a pose 180 degrees about its Z axis
    def rotate_about_z(self, q_orig):
        q_rot = quaternion_from_euler(0, 0, -math.pi / 2)

        return quaternion_multiply(q_orig, q_rot)

def main(args=None):

    rclpy.init(args=args)

    node = ArmIKSolver()    

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()