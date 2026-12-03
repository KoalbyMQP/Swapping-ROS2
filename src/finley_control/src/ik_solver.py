#!/usr/bin/env python3

'''This node is responsible for subscribing to an AprilTag pose and solving Inverse Kinematics to send the wrist joint
to that pose.'''


import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs


class SolveIK(Node):

    def __init__(self):
        super().__init__('solve_ik')


    def solve_ik(self, pose_stamped):

        return

def main(args=None):

    rclpy.init(args=args)

    node = SolveIK()    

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