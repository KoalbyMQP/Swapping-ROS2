#!/usr/bin/env python3
'''This node is responsible for subscribing to an RGB image and a depth image that are aligned with each other, scanning the RGB image for AprilTags,
and then if one is found use the two images to find the pose of the April Tag in the chest frame'''


import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from message_filters import Subscriber, ApproximateTimeSynchronizer

from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs


class ProcessImage(Node):

    def __init__(self):
        super().__init__('process_image')

        self.bridge = CvBridge()

        self.synced_images = 0

        # (fx, fy, cx, cy) -- we have mutliple here for mutliple camera resolutions, choose the ones that your RGB and depth cameras use
        # Camera resolution: 640x480
        intrinsics_640 = np.array([554.382, 554.382, 320.0, 240.0])

        # Camera resolution: 1052x780
        intrinsics_1052 = np.array([911.266, 911.266, 526.0, 390.0])

        # Camera resolution: 1280x960
        intrinsics_1280 = np.array([1108.765, 1108.765, 640.0, 480.0])

        # Camera resolution: 2560x1290
        intrinsics_2560 = np.array([1108.765, 1108.765, 640.0, 480.0])

        # Camera resolution: 3840x2160
        intrinsics_3840 = np.array([3326.296, 3326.296, 1920.0, 1080.0])

        # Camera resolution: 4208x3120
        intrinsics_4208 = np.array([3645.066, 3645.066, 2104.0, 1560.0])

        # RGB intrinsic camera matrix
        rgb_intrinsics = intrinsics_3840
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


        # Store april tag corners pixel coordinates and ids
        self.ids: np.ndarray | None = None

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
        self.rgb_image_sub = Subscriber(
            self,
            Image,
            '/head_camera/image',
            qos_profile_sensor_data,
        )

        self.depth_image_sub = Subscriber(
            self,
            Image,
            '/head_camera/depth_image',
            qos_profile_sensor_data,
        )

        # Synchronizer to sync depth and rgb images based on timestamps
        # (sub1, sub2, max que size, max time difference)
        self.image_sync = ApproximateTimeSynchronizer(
            [self.rgb_image_sub, self.depth_image_sub], queue_size=3, slop=0.001
        )
        self.image_sync.registerCallback(self.handle_images)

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


    def handle_images(self, msg_rgb, msg_d): 

        # Convert ROS image to OpenCV image
        rgb_image = self.bridge.imgmsg_to_cv2(msg_rgb, desired_encoding='rgb8')

        # Create grayscale image from RGB
        gray_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2GRAY)

        # Detect all AprilTags (corners and ids) using grayscale image
        # corners = pixel coords of the 4 corners of each tag
        # ids = AprilTag IDs
        # rejected = region in image that OpenCV thinks could be an April Tag but is not recognized as a valid marker
        corners, self.ids, rejected = cv2.aruco.detectMarkers(
            gray_image,
            self.dictionary,
            parameters=self.detector_params
        )

        # Return if no april tags found
        if self.ids is None:
            self.get_logger().info('No tag found...')
            return

        # Find poses of detected tags
        # rvecs = rotation vectors of each tag relative to camera
        # tvecs = translation vectors of each tag relative to the camera
        # _objPoints = 3D coordinates of the tag corners in the tag's local coordinate system
        rvecs, tvecs, _objPoints = cv2.aruco.estimatePoseSingleMarkers(
            corners,
            self.tag_size,
            self.rgb_camera_matrix,
            self.dist_coeffs
        )

        depths = []
        depth_img = self.bridge.imgmsg_to_cv2(msg_d, desired_encoding='passthrough')

        # Loop thru all sets of corners in corners
        # corners stores as a set of corners for each detected tag -- we are only detecting one for now
        # but will need to readjust when reading multiple
        self.depth = self.tag_depth(corners[0], depth_img)

        # Create pose in camera frame
        cam_pose = PoseStamped()
        cam_pose.header = msg_rgb.header
        # Find the image coordinates of the center of the tag and then convert to camera coordinates using depth
        x_im, y_im = self.find_tag_center(corners[0])
        cam_pose.pose.position.x, cam_pose.pose.position.y, cam_pose.pose.position.z = self.img_to_cam(x_im, y_im, self.depth)
        # Convert OpenCV rotation vector to ROS quaternion
        qx, qy, qz, qw = self.rvec_to_quaternion(self.tag_rvec(corners[0], depth_img))        
        cam_pose.pose.orientation.x = qx
        cam_pose.pose.orientation.y = qy
        cam_pose.pose.orientation.z = qz
        cam_pose.pose.orientation.w = qw

        self.publish_tag_chest_pose(cam_pose)



        self.get_logger().info(f'Estimated depth of April Tag is {self.depth:.4f}')

    # AI generated function to find the depth of an april tag
    # This works by taking the AprilTag corner RGB pixel coordinates, shrinking the area made by these 
    # corners to 90% of the original size (eliminate noisy values on the edge) and then returning the 
    # median value of all the depths at each depth pixel coordinates within that area
    def tag_depth(self, corners, depth_img, scale=0.75):
        """Median depth over the inner `scale` fraction of one detected tag."""
        c = corners.reshape(-1, 2)

        # shrink the quad toward its center (scale applies to side lengths)
        center = c.mean(axis=0)
        c = center + scale * (c - center)

        # map the 4 RGB corners into depth-image pixel coordinates
        pts = np.array([self.rgb_pixel_to_depth_pixel(float(u), float(v)) for u, v in c])

        # fill the quad in a depth-sized mask (fillConvexPoly clips to the image)
        h, w = depth_img.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(pts).astype(np.int32), 1)

        vals = depth_img[mask.astype(bool)]
        vals = vals[np.isfinite(vals) & (vals > 0.0) & (vals < 5.0)]  # drop nan/inf/greater than 5m away
        if vals.size == 0:
            return None
        return float(np.median(vals))

    # Use scipy.spatial.transform library to convert an OpenCV Rodrigues rotation vector to a ROS quaternion
    def rvec_to_quaternion(self, rvec):
        tag_rotation = Rotation.from_rotvec(np.asarray(rvec, dtype=np.float64).reshape(3))
        # Make the quaternion normal to the AprilTag plane, then rotate it 180 degrees to flip its facing direction
        tag_normal = tag_rotation * Rotation.from_euler('y', -90, degrees=True)
        tag_normal_flipped = tag_normal * Rotation.from_euler('z', 180, degrees=True)

        quarternion = tag_normal_flipped.as_quat()
        return quarternion[0], quarternion[1], quarternion[2], quarternion[3]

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

    def depth_plane_normal(self, corners, depth_img, scale=0.75):
        """Unit normal (camera frame) of a plane fit to the depth pixels inside the tag."""
        c = corners.reshape(-1, 2)
        center = c.mean(axis=0)
        c = center + scale * (c - center)
        pts = np.array([self.rgb_pixel_to_depth_pixel(float(u), float(v)) for u, v in c])

        h, w = depth_img.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(pts).astype(np.int32), 1)

        vs, us = np.nonzero(mask)
        z = depth_img[vs, us].astype(np.float64)
        ok = np.isfinite(z) & (z > 0.0) & (z < 5.0)
        us, vs, z = us[ok], vs[ok], z[ok]
        if z.size < 10:
            return None

        fx, fy, cx, cy = self.depth_intrinsics
        P = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], axis=1)
        P -= P.mean(axis=0)
        _, _, vt = np.linalg.svd(P, full_matrices=False)
        return vt[2]  # direction of least variance = plane normal


    def tag_rvec(self, corners, depth_img):
        """Tag rotation vector, choosing between the two IPPE solutions using depth."""
        s = self.tag_size
        obj = np.array([[-s/2,  s/2, 0],
                        [ s/2,  s/2, 0],
                        [ s/2, -s/2, 0],
                        [-s/2, -s/2, 0]], dtype=np.float32)
        img = corners.reshape(4, 2).astype(np.float32)
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
            obj, img, self.rgb_camera_matrix, self.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE)

        plane_n = self.depth_plane_normal(corners, depth_img)
        if plane_n is None:
            return rvecs[0].reshape(3)  # IPPE sorts by reprojection error

        # Tag Z axis is its normal; compare with abs() since the plane normal's sign is arbitrary
        dots = [abs(float(np.dot(cv2.Rodrigues(r)[0][:, 2], plane_n))) for r in rvecs]
        return rvecs[int(np.argmax(dots))].reshape(3)

    def publish_tag_chest_pose(self, camera_pose):
        chest_pose = PoseStamped()
        chest_pose.header = camera_pose.header

        try:
            chest_pose = self.tf_buffer.transform(camera_pose, 'chest', timeout=Duration(seconds=0.1))
            self.april_tag_pose_pub.publish(chest_pose)

        except TransformException as exc:
            self.get_logger().warning(f'Could not transform tag pose: {exc}')

        return

    # average out the x and y image coordinates of the corners to estimate 
    # the center of the tag
    def find_tag_center(self, corners):
        c = np.asarray(corners).reshape(-1, 2)
        x_im = float(c[:, 0].mean())
        y_im = float(c[:, 1].mean())

        return x_im, y_im

    # Convert image pixel coordinates to 3D camera coordinates using RGB camera intrisic parameters and calculated depth value
    def img_to_cam(self, x_im, y_im, tag_depth):

        fx, fy, cx, cy = self.rgb_intrinsics
        Z = tag_depth

        X = (x_im - cx) * Z / fx
        Y = (y_im - cy) * Z / fy

        return X, Y, Z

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