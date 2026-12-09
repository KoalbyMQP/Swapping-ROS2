#!/usr/bin/env python3

'''This node is responsible for subscribing to an AprilTag pose and solving Inverse Kinematics to send the wrist joint
to that pose.'''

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

from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs

urdf_path = os.path.join(
    get_package_share_directory('finley_description'),
    'models', 'Humanoid_URDF_9-10_camera', 'urdf', 'Humanoid_URDF_9-10_camera.urdf'
)

class IKSolver(Node):

    def __init__(self):
        super().__init__('ik_solver')

        self.goal_pose = Pose()

        self.right_side = None

        self.right_chain = Chain.from_urdf_file(urdf_path, 
                                          base="chest", 
                                          tip="hand_right", 
                                          active_links_mask=[False, True, True, True, True, True])
        self.left_chain = Chain.from_urdf_file(urdf_path, 
                                          base="chest", 
                                          tip="hand_left", 
                                          active_links_mask=[False, True, True, True, True, True])

        self.april_tag_pose_sub = self.create_subscription(
            PoseStamped,
            '/april_tag/pose',
            self.april_tag_pose_callback,
            10
        )

        self.ik_server = ActionServer(
            self,
            SolveIK,
            'ik_solver',
            self.spin_to_localize,
            callback_group=cb)


    def april_tag_pose_callback(self, msg):
        self.goal_pose = msg.pose
        self.solve_ik(self.goal_pose)

    def solve_ik(self, pose):

        q_orig = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]

        # Create a 90-degree (pi/2) rotation around Z
        q_rot = quaternion_from_euler(0, 0, -math.pi / 2)

        # Rotate origianl quaternion 90 degrees around Z so that hand approach axis is along the AprilTag normal
        target_orientation = quaternion_multiply(q_orig, q_rot)

        # Turn target orientation into rotation matrix for IKPY
        target_orientation = geometry.quaternion_to_rotation_matrix(target_orientation)

        # Calculate joint positions necessary to achieve desired pose using IKPY
        joint_positions = self.right_chain.inverse_kinematics(
            target_position=[pose.position.x, pose.position.y, pose.position.z],
            target_orientation=target_orientation,
            orientation_mode="all")

        # Calculate achieved position using IK joint values and FK
        achieved_frame = self.right_chain.forward_kinematics(joint_positions)
        achieved_pos = achieved_frame[:3, 3] # get XYZ values of achieved pose transformation matrix

        # Get XYZ values of goal pose
        goal_position = [pose.position.x, pose.position.y, pose.position.z]

        # Determine if our IK joint_positions will actually reach the goal
        # using achieved and goal XYZ values
        #print("error: ", np.linalg.norm(goal_position - achieved_pos))
        if np.linalg.norm(goal_position - achieved_pos) > 0.01:
            self.get_logger().warn("Goal position is out of reach")
            return

        print("Joint positions: ", joint_positions)

        return joint_positions

    def send_joint_commands(self, joint_positions):
        
        return

def main(args=None):

    rclpy.init(args=args)

    node = IKSolver()    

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