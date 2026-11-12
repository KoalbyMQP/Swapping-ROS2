#!/usr/bin/env python3

import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from visualization_msgs.msg import Marker
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped

from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs


class ProcessImage(Node):

    def __init__(self):
        super().__init__('process_image')

        self.bridge = CvBridge()


        # Camera intrinsics
        fx = 277.191
        fy = 277.191
        cx = 160.0
        cy = 120.0

        # intrinsic camera matrix
        self.camera_matrix = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]])

        # Distortion coefficients specific to camera (k1, k2, p1, p2, k3)
        self.dist_coeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

        # AprilTag parameters
        self.tag_size = 0.11  # meters

        # init dictionary for 36_11 AprilTag family as well as parameters for tag detection
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detector_params = cv2.aruco.DetectorParameters_create()

        # TF2
        # This lets you use the command:
        # MSG_IN_NEW_FRAME = self._tf_buffer.transform(MSG_TO_BE_TRANSFORMED,NEW_FRAME, rclpy.duration.Duration(seconds=1))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Subscribers
        self.head_camera_sub = self.create_subscription(
            Image,
            '/head_camera/image',
            self.handle_image,
            qos_profile_sensor_data
        )

        # Publishers
        self.april_tag_pose_pub = self.create_publisher(
            PoseStamped,
            '/april_tag/pose',
            10
        )

        self.april_tag_marker_pub = self.create_publisher(
            Marker,
            '/april_tag/marker',
            10
        )

        self.get_logger().info('Detecting April Tags')


    def handle_image(self, msg):
        """Mostly AI generated function to take in the image, detect April Tags, 
        and find the pose of the tag in reference to the chest frame"""

        # Convert ROS image to OpenCV image
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')

        # Create grayscale image from RGB
        gray_image = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)

        # Detect all AprilTags (corners and ids) using grayscale image
        # corners = pixel coords of the 4 corners of each tag
        # ids = AprilTag IDs
        # rejected = region in image that OpenCV thinks could be an April Tag but is not recognized as a valid marker
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray_image,
            self.dictionary,
            parameters=self.detector_params
        )

        # Return if no april tags found
        if ids is None:
            return

        # Find poses of detected tags
        # rvecs = rotation vectors of each tag relative to camera
        # tvecs = translation vectors of each tag relative to the camera
        # _objPoints = 3D coordinates of the tag corners in the tag's local coordinate system
        rvecs, tvecs, _objPoints = cv2.aruco.estimatePoseSingleMarkers(
            corners,
            self.tag_size,
            self.camera_matrix,
            self.dist_coeffs
        )

        # Find our specific tag
        for i, tag_id in enumerate(ids.flatten()):

            # Position relative to camera optical frame
            x, y, z = tvecs[i][0]

            # Orientation relative to camera optical frame
            camera_pose = PoseStamped()
            camera_pose.header = msg.header

            camera_pose.pose.position.x = float(x)
            camera_pose.pose.position.y = float(y)
            camera_pose.pose.position.z = float(z)

            # Set orientation to 1 for now -- only care about position
            camera_pose.pose.orientation.x = 0.0
            camera_pose.pose.orientation.y = 0.0
            camera_pose.pose.orientation.z = 0.0
            camera_pose.pose.orientation.w = 1.0

            # Transform AprilTag pose from camera frame to chest frame
            chest_pose = self.tf_buffer.transform(camera_pose, 'chest', timeout=Duration(seconds=0.1))
            self.april_tag_pose_pub.publish(chest_pose)

            self.get_logger().info(
                f'Tag {tag_id} in world frame: '
                f'x={chest_pose.pose.position.x:.3f}, '
                f'y={chest_pose.pose.position.y:.3f}, '
                f'z={chest_pose.pose.position.z:.3f}'
            )

            self.publish_marker(chest_pose)


    def publish_marker(self, tag_pose):

        marker = Marker()
        marker.header.frame_id = 'chest'
        marker.type = Marker.SPHERE

        marker.pose.position = tag_pose.pose.position
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8

        self.april_tag_marker_pub.publish(marker)


def main(args=None):

    rclpy.init(args=args)

    node = ProcessImage()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()