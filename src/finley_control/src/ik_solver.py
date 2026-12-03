#!/usr/bin/env python3

'''This node is responsible for subscribing to an AprilTag pose and solving Inverse Kinematics to send the wrist joint
to that pose.'''

import os

from ament_index_python.packages import get_package_share_directory
import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from ikpy.chain import Chain

from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs

urdf_path = os.path.join(
    get_package_share_directory('finley_description'),
    'models', 'Humanoid_URDF_9-10_camera', 'urdf', 'Humanoid_URDF_9-10_camera.urdf'
)

class IKSolver(Node):

    def __init__(self):
        super().__init__('ik_solver')

        self.chain = Chain.from_urdf_file(urdf_path, base="chest", tip="gripper_right")


        self.april_tag_pose_sub = self.create_subscription(
            PoseStamped,
            '/april_tag/pose',
            self.april_tag_pose_callback,
            10
        )


        print(self.chain)

    def april_tag_pose_callback(self, msg):

        return

    def send_joint_commands(self, joint_angles):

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