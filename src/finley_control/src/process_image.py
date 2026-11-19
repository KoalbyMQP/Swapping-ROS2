#!/usr/bin/env python3
'''This node is responsible for subscribing to an RGB image and a depth image that are aligned with each other, scanning the RGB image for AprilTags,
and then if one is found use the two images to find the pose of the April Tag in the chest frame'''


import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from visualization_msgs.msg import Marker
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs


class ProcessImage(Node):

    def __init__(self):
        super().__init__('process_image')

        self.bridge = CvBridge()

        self.cb_group = MutuallyExclusiveCallbackGroup()

        self.image_count = 0

        # (fx, fy, cx, cy) -- we have mutliple here for mutliple camera resolutions, choose the ones that your RGB and depth cameras use
        # Camera resolution: 640x480
        intrinsics_640 = np.array([554.382, 554.382, 320.0, 240.0])

        # Camera resolution: 1052x780
        intrinsics_1052 = np.array([911.266, 911.266, 526.0, 390.0])

        # Camera resolution: 1280x960
        intrinsics_1280 = np.array([1108.765, 1108.765, 640.0, 480.0])

        # Camera resolution: 2560x1290
        intrinsics_2560 = np.array([1108.765, 1108.765, 640.0, 480.0])

        # Camera resolution: 4208x3120
        intrinsics_4208 = np.array([3645.066, 3645.066, 2104.0, 1560.0])

        # RGB intrinsic camera matrix
        rgb_intrinsics = intrinsics_4208
        self.rgb_intrinsics = rgb_intrinsics
        self.rgb_camera_matrix = np.array([
            [rgb_intrinsics[0], 0.0,               rgb_intrinsics[2]],
            [0.0,               rgb_intrinsics[1], rgb_intrinsics[3]],
            [0.0,               0.0,               1.0]])

        # Depth intrinsic camera matrix
        depth_intrinsics = intrinsics_640
        self.depth_intrinsics = depth_intrinsics
        self.depth_camera_matrix = np.array([
            [depth_intrinsics[0], 0.0,                 depth_intrinsics[2]],
            [0.0,                 depth_intrinsics[1], depth_intrinsics[3]],
            [0.0,                 0.0,                 1.0]])

        

        # Distortion coefficients specific to camera (k1, k2, p1, p2, k3)
        self.dist_coeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

        # Hardcode april tag size. This value doesn't really matter because size does 
        # not matter for pose calculation
        self.tag_size = 0.02  # meters

        # init dictionary for 36_11 AprilTag family as well as parameters for tag detection
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detector_params = cv2.aruco.DetectorParameters_create()
        self.detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        p = self.detector_params
        p.adaptiveThreshWinSizeMin = 20
        p.adaptiveThreshWinSizeMax = 150   # ~ on the order of a tag cell/tag size
        p.adaptiveThreshWinSizeStep = 65
        p.minMarkerPerimeterRate = 0.0046    # 2 cm tag perimeter ≈ 584 px, well above 0.01*4208 ≈ 42 px
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        p.cornerRefinementWinSize = 5
        p.perspectiveRemovePixelPerCell = 8   # default 4; more samples per cell, slower


        # Store april tag corner pixel coordinates
        self.corners = []

        # store april tag depth
        self.depth = 0.0

        # TF2
        # This lets you use the command:
        # MSG_IN_NEW_FRAME = self._tf_buffer.transform(MSG_TO_BE_TRANSFORMED,NEW_FRAME, rclpy.duration.Duration(seconds=1))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Subscribers
        self.rgb_image_sub = self.create_subscription(
            Image,
            '/head_camera/image',
            self.handle_rgb_image,
            qos_profile_sensor_data,
            callback_group=self.cb_group
        )

        '''self.depth_image_sub = self.create_subscription(
            Image,
            '/head_camera/depth_image',
            self.handle_depth_image,
            qos_profile_sensor_data,
            callback_group=self.cb_group
        )'''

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


    def handle_rgb_image(self, msg):
        self.get_logger().info(f'got image {self.image_count}')
        self.image_count += 1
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
        self.corners, ids, rejected = cv2.aruco.detectMarkers(
            gray_image,
            self.dictionary,
            parameters=self.detector_params
        )

        self.get_logger().info(f'processed image {self.image_count}')
        print("corners: ", self.corners)

        # Return if no april tags found
        if ids is None:
            return

        # Find poses of detected tags
        # rvecs = rotation vectors of each tag relative to camera
        # tvecs = translation vectors of each tag relative to the camera
        # _objPoints = 3D coordinates of the tag corners in the tag's local coordinate system
        rvecs, tvecs, _objPoints = cv2.aruco.estimatePoseSingleMarkers(
            self.corners,
            self.tag_size,
            self.rgb_camera_matrix,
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
            try:
                chest_pose = self.tf_buffer.transform(camera_pose, 'chest', timeout=Duration(seconds=0.1))
            except TransformException as exc:
                self.get_logger().warning(f'Could not transform tag pose: {exc}')
                continue

            self.april_tag_pose_pub.publish(chest_pose)

            self.get_logger().info(f'Tag {tag_id} in chest frame: '
                f'x={chest_pose.pose.position.x:.3f}, '
                f'y={chest_pose.pose.position.y:.3f}, '
                f'z={chest_pose.pose.position.z:.3f}'
            )

            self.publish_marker(chest_pose)

    def handle_depth_image(self, msg):
        if self.corners is None or len(self.corners) == 0:
            return

        depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        depths = []
        # Loop through each corner pixel and print the depth of the pixel
        for marker_corners in self.corners:
            for u_r, v_r in marker_corners.reshape(-1, 2):
                
                u_d, v_d = self.rgb_pixel_to_depth_pixel(float(u_r), float(v_r))
                x = int(round(u_d))
                y = int(round(v_d))

                pix_depth = depth_img[y, x]
                # eliminate wild outliers
                if pix_depth < 5:
                    depths.append(depth_img[y, x])

        self.depth = np.mean(depths)
        self.get_logger().info(f'Estimated depth of April Tag is {self.depth}')

    # AI generated math to transform a pixel coordinate in one resolution (RGB) to a pixel coordinate in another resolution (Depth)
    # u and x go in the same direction (right)
    # v and y go in the same direction (down)
    # u,v origin is at the center of the image, while x,y oigin is at the top right corner of the image
    def rgb_pixel_to_depth_pixel(self, u_r, v_r):
        fx_r, fy_r, cx_r, cy_r = self.rgb_intrinsics
        fx_d, fy_d, cx_d, cy_d = self.depth_intrinsics

        x_normal = (u_r - cx_r) / fx_r
        y_normal = (v_r - cy_r) / fy_r

        u_d = x_normal * fx_d + cx_d
        v_d = y_normal * fy_d + cy_d

        return u_d, v_d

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