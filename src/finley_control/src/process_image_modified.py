#!/usr/bin/env python3
'''AprilTag pose node (RGB-primary).

Subscribes to an RGB image (plus camera_info and, optionally, a depth image), finds one AprilTag,
solves its pose with PnP from the RGB corners, and publishes it in the target frame (default: chest).

Design notes:
  * Position AND orientation come from PnP on the RGB corners. This needs the real tag size (measure the
    outer black square with calipers) because PnP translation scales directly with it.
  * Depth is only a sanity check (PnP range vs. median depth over the tag). It never drives the pose.
  * Both IPPE solutions are refined and scored. When they are nearly tied (planar ambiguity), the one closest
    to the previously accepted orientation (in the target frame) wins.
  * Poses are smoothed over time in the target frame, with outlier gating.
  * Detection is cheap: a coarse search on a downscaled image, then full-resolution detection in a cropped ROI
    that follows the tag.
'''

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TransformStamped
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException


class PoseFilter:
    '''Exponential smoothing of a pose in a static frame, with outlier gating.

    A measurement that jumps too far from the filtered pose is rejected. If that keeps happening for
    `reset_after` frames in a row, the tag is assumed to have really moved and the filter snaps to it.
    '''

    def __init__(self, alpha, pos_gate, rot_gate_deg, reset_after, timeout):
        self.alpha = alpha
        self.pos_gate = pos_gate
        self.rot_gate_deg = rot_gate_deg
        self.reset_after = reset_after
        self.timeout = timeout
        self.p = None
        self.R = None
        self.last_t = None
        self.rejects = 0

    def prior(self, t):
        '''Current filtered rotation, or None if there is none or it is stale.'''
        if self.R is None or (t - self.last_t) > self.timeout:
            return None
        return self.R

    def update(self, p, R, t):
        '''Returns (position, rotation, accepted).'''
        if self.prior(t) is None:
            self.p, self.R, self.last_t, self.rejects = p, R, t, 0
            return self.p, self.R, True

        dp = float(np.linalg.norm(p - self.p))
        dr = float(np.degrees((self.R.inv() * R).magnitude()))
        if dp > self.pos_gate or dr > self.rot_gate_deg:
            self.rejects += 1
            if self.rejects >= self.reset_after:
                self.p, self.R, self.last_t, self.rejects = p, R, t, 0
                return self.p, self.R, True
            return self.p, self.R, False

        self.rejects = 0
        self.p = self.p + self.alpha * (p - self.p)
        delta = (self.R.inv() * R).as_rotvec()
        self.R = self.R * Rotation.from_rotvec(self.alpha * delta)
        self.last_t = t
        return self.p, self.R, True


class ProcessImage(Node):

    def __init__(self):
        super().__init__('process_image')

        self.bridge = CvBridge()

        # ---------------- Parameters ----------------
        # Tag
        self.tag_size = self._param('tag_size', 0.02)      # meters, outer black square. MEASURE THIS.
        self.tag_id = self._param('tag_id', 0)
        self.target_frame = self._param('target_frame', 'chest')

        # Topics
        rgb_topic = self._param('rgb_topic', '/head_camera/image')
        depth_topic = self._param('depth_topic', '/head_camera/depth_image')
        info_topic = self._param('camera_info_topic', '/head_camera/camera_info')

        # Fallback intrinsics (fx, fy, cx, cy) for an image `fallback_width` pixels wide. Only used when no
        # camera_info has been received. Scaled automatically to the actual image width.
        self.fallback_intrinsics = self._param('fallback_intrinsics', [3326.296, 3326.296, 1920.0, 1080.0])
        self.fallback_width = self._param('fallback_width', 3840)

        # Depth cross-check (depth is aligned to RGB; 16UC1 millimeters or 32FC1 meters)
        self.use_depth_check = self._param('use_depth_check', True)
        self.depth_max_age = self._param('depth_max_age', 0.2)          # s between RGB and depth stamps
        self.depth_tolerance = self._param('depth_tolerance', 0.05)     # allowed relative PnP/depth mismatch
        self.reject_on_depth_mismatch = self._param('reject_on_depth_mismatch', False)

        # Ambiguity handling and filtering
        self.ambiguity_ratio = self._param('ambiguity_ratio', 3.0)      # 2nd/1st reprojection error below this = ambiguous
        self.filter = PoseFilter(
            alpha=self._param('smoothing_alpha', 0.3),                   # 1.0 disables smoothing
            pos_gate=self._param('pos_gate_m', 0.10),
            rot_gate_deg=self._param('rot_gate_deg', 30.0),
            reset_after=self._param('gate_reset_frames', 5),
            timeout=self._param('filter_timeout', 1.0),
        )

        # Detection
        self.coarse_scale = self._param('coarse_scale', 0.5)             # downscale factor for the full-frame search
        self.roi_margin = self._param('roi_margin', 1.0)                 # ROI margin, in tag widths

        # Output
        self.publish_tf = self._param('publish_tf', True)

        # ---------------- Tag geometry ----------------
        s = self.tag_size
        # Corner order matches the detector: top-left, top-right, bottom-right, bottom-left
        self.obj_points = np.array([[-s / 2,  s / 2, 0.0],
                                    [ s / 2,  s / 2, 0.0],
                                    [ s / 2, -s / 2, 0.0],
                                    [-s / 2, -s / 2, 0.0]], dtype=np.float64)

        # ---------------- Detector ----------------
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detect_coarse = self._make_detector(refine=False)
        self.detect_fine = self._make_detector(refine=True)
        self.roi = None   # (x0, y0, x1, y1) in full-resolution pixels

        # ---------------- State ----------------
        self.camera_info = None
        self.latest_depth = None
        self._warned_fallback = False

        # ---------------- TF ----------------
        # spin_thread=True gives the listener its own executor thread, so waiting for a transform inside an
        # image callback cannot block the TF messages that it is waiting for.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.tf_broadcaster = TransformBroadcaster(self)

        # ---------------- Subscribers ----------------
        # Depth of 1: always work on the newest frame instead of a backlog.
        image_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                               history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, rgb_topic, self.handle_rgb, image_qos)
        self.create_subscription(CameraInfo, info_topic, self.handle_camera_info, qos_profile_sensor_data)
        if self.use_depth_check:
            self.create_subscription(Image, depth_topic, self.handle_depth, image_qos)

        # ---------------- Publishers ----------------
        self.pose_pub = self.create_publisher(PoseStamped, '/april_tag/pose', 10)
        # Same pose, rotated so the RViz arrow (+X) points along the tag normal. For visualization only.
        self.display_pub = self.create_publisher(PoseStamped, '/april_tag/pose_display', 10)

        self.get_logger().info(
            f'Detecting AprilTag id {self.tag_id}, tag_size = {self.tag_size * 1000:.1f} mm '
            f'(must be the measured outer black square: position scales directly with it)')

    # ------------------------------------------------------------------
    # Setup helpers
    # ------------------------------------------------------------------
    def _param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _make_detector(self, refine):
        '''Returns a function img -> (corners, ids, rejected). Works with old and new OpenCV aruco APIs.'''
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            p = cv2.aruco.DetectorParameters_create()
        else:
            p = cv2.aruco.DetectorParameters()

        p.adaptiveThreshWinSizeMin = 20
        p.adaptiveThreshWinSizeMax = 150
        p.adaptiveThreshWinSizeStep = 65
        p.perspectiveRemovePixelPerCell = 8
        if refine:
            # Fine pass runs on a tight crop, so the perimeter rate (relative to the crop size) is large
            p.minMarkerPerimeterRate = 0.1
            p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        else:
            p.minMarkerPerimeterRate = 0.01
            p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE

        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(self.dictionary, p)
            return lambda img: detector.detectMarkers(img)
        return lambda img: cv2.aruco.detectMarkers(img, self.dictionary, parameters=p)

    # ------------------------------------------------------------------
    # Subscriber callbacks
    # ------------------------------------------------------------------
    def handle_camera_info(self, msg):
        self.camera_info = msg

    def handle_depth(self, msg):
        self.latest_depth = msg

    def handle_rgb(self, msg):
        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')   # works for rgb8 / bgr8 sources too
        h, w = gray.shape[:2]
        K, D = self.get_intrinsics(w, h)

        # 1. Detect
        corners = self.detect_tag(gray)
        if corners is None:
            self.get_logger().info('No tag found...', throttle_duration_sec=2.0)
            return

        # 2. Camera -> target frame transform at the image capture time
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.1))
        except TransformException as exc:
            self.get_logger().warning(f'Could not get transform to {self.target_frame}: {exc}',
                                      throttle_duration_sec=2.0)
            return
        q = tf.transform.rotation
        t = tf.transform.translation
        R_tc = Rotation.from_quat([q.x, q.y, q.z, q.w])
        t_tc = np.array([t.x, t.y, t.z])

        # 3. PnP, both candidates, pick one
        cands = self.solve_candidates(corners, K, D)
        if not cands:
            self.get_logger().warning('PnP failed', throttle_duration_sec=2.0)
            return
        stamp_sec = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        best, ambiguous = self.choose_candidate(cands, R_tc, stamp_sec)
        err, rvec, tvec = best[0], best[1].reshape(3), best[2].reshape(3)

        # 4. Depth sanity check (never drives the pose)
        if self.use_depth_check:
            consistent = self.check_depth(corners, float(tvec[2]), (w, h), msg.header.stamp)
            if not consistent and self.reject_on_depth_mismatch:
                return

        # 5. Pose in the target frame, then filter
        R_tag = R_tc * Rotation.from_rotvec(rvec)
        p_tag = R_tc.apply(tvec) + t_tc
        p_f, R_f, accepted = self.filter.update(p_tag, R_tag, stamp_sec)
        if not accepted:
            self.get_logger().warning('Rejected pose outlier', throttle_duration_sec=1.0)
            return

        self.publish_pose(msg.header.stamp, p_f, R_f)
        self.get_logger().info(
            f'range={tvec[2]:.4f} m  reproj={err:.2f} px  ambiguous={ambiguous}',
            throttle_duration_sec=1.0)

    # ------------------------------------------------------------------
    # Intrinsics
    # ------------------------------------------------------------------
    def get_intrinsics(self, w, h):
        '''Camera matrix and distortion for a w x h image. Prefers camera_info, scaled to the image size.'''
        info = self.camera_info
        if info is not None and info.width > 0 and info.height > 0:
            K = np.array(info.k, dtype=np.float64).reshape(3, 3)
            K[0, :] *= w / info.width
            K[1, :] *= h / info.height
            D = np.array(info.d, dtype=np.float64) if len(info.d) > 0 else np.zeros(5)
            return K, D

        if not self._warned_fallback:
            self.get_logger().warning(
                'No camera_info received: using fallback intrinsics with zero distortion. '
                'Fine for simulation, not for real hardware.')
            self._warned_fallback = True
        fx, fy, cx, cy = self.fallback_intrinsics
        s = w / float(self.fallback_width)
        K = np.array([[fx * s, 0.0, cx * s],
                      [0.0, fy * s, cy * s],
                      [0.0, 0.0, 1.0]])
        return K, np.zeros(5)

    # ------------------------------------------------------------------
    # Detection (coarse search + full-resolution ROI)
    # ------------------------------------------------------------------
    def detect_tag(self, gray):
        '''Returns the 4x2 corners (full-resolution pixels) of the target tag, or None.'''
        # Tracking: full-resolution detection in the ROI around the last position
        if self.roi is not None:
            corners = self.fine_detect(gray, self.roi)
            if corners is not None:
                self.roi = self.bbox_from_corners(corners, gray.shape)
                return corners
            self.roi = None   # lost it; fall through to a full search

        # Search: cheap detection on a downscaled image, then fine detection in a crop
        roi = self.coarse_search(gray)
        if roi is None:
            return None
        corners = self.fine_detect(gray, roi)
        if corners is None:
            return None
        self.roi = self.bbox_from_corners(corners, gray.shape)
        return corners

    def coarse_search(self, gray):
        s = self.coarse_scale
        small = cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1.0 else gray
        corners = self.find_target(self.detect_coarse, small)
        if corners is None:
            return None
        return self.bbox_from_corners(corners / s, gray.shape)

    def fine_detect(self, gray, roi):
        x0, y0, x1, y1 = roi
        crop = np.ascontiguousarray(gray[y0:y1, x0:x1])
        corners = self.find_target(self.detect_fine, crop)
        if corners is None:
            return None
        return corners + np.array([x0, y0], dtype=np.float64)

    def find_target(self, detect, img):
        '''Runs a detector and returns the corners (4x2) of the tag with id == tag_id, or None.'''
        corners, ids, _ = detect(img)
        if ids is None:
            return None
        idx = np.flatnonzero(ids.ravel() == self.tag_id)
        if idx.size == 0:
            return None
        return corners[idx[0]].reshape(4, 2).astype(np.float64)

    def bbox_from_corners(self, corners, shape):
        h, w = shape[:2]
        x0, y0 = corners.min(axis=0)
        x1, y1 = corners.max(axis=0)
        m = max(self.roi_margin * max(x1 - x0, y1 - y0), 48.0)
        return (int(max(0, x0 - m)), int(max(0, y0 - m)),
                int(min(w, x1 + m)), int(min(h, y1 + m)))

    # ------------------------------------------------------------------
    # Pose estimation
    # ------------------------------------------------------------------
    def solve_candidates(self, corners, K, D):
        '''Both IPPE solutions, LM-refined, as a list of (reprojection_rmse_px, rvec, tvec) sorted best first.'''
        ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            self.obj_points, corners, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return []

        cands = []
        for r, t in zip(rvecs, tvecs):
            r, t = cv2.solvePnPRefineLM(self.obj_points, corners, K, D, r.copy(), t.copy())
            proj, _ = cv2.projectPoints(self.obj_points, r, t, K, D)
            err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - corners) ** 2, axis=1))))
            cands.append((err, r, t))
        cands.sort(key=lambda c: c[0])
        return cands

    def choose_candidate(self, cands, R_tc, stamp_sec):
        '''Pick between the candidates. Returns (candidate, ambiguous).

        If one candidate clearly fits the corners better, it wins. If they are nearly tied, the candidate
        closest to the previous accepted orientation (compared in the target frame) wins.
        '''
        best = cands[0]
        ambiguous = len(cands) > 1 and cands[1][0] < self.ambiguity_ratio * max(cands[0][0], 0.05)

        prior = self.filter.prior(stamp_sec)
        if ambiguous and prior is not None:
            def angle_to_prior(c):
                R_c = R_tc * Rotation.from_rotvec(c[1].reshape(3))
                return (prior.inv() * R_c).magnitude()
            best = min(cands, key=angle_to_prior)
        return best, ambiguous

    # ------------------------------------------------------------------
    # Depth cross-check
    # ------------------------------------------------------------------
    def check_depth(self, corners, z_pnp, rgb_wh, stamp):
        '''Compares the PnP range with the median depth inside the tag. True if consistent or unavailable.'''
        msg = self.latest_depth
        if msg is None:
            return True
        dt = abs((Time.from_msg(msg.header.stamp) - Time.from_msg(stamp)).nanoseconds) * 1e-9
        if dt > self.depth_max_age:
            return True

        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if depth.dtype == np.uint16:                      # OAK / depthai: millimeters
            depth = depth.astype(np.float32) * 0.001
        z_depth = self.tag_depth(corners, depth, rgb_wh)
        if z_depth is None:
            return True

        rel = abs(z_pnp - z_depth) / z_depth
        if rel > self.depth_tolerance:
            self.get_logger().warning(
                f'PnP range {z_pnp:.3f} m vs depth {z_depth:.3f} m ({rel * 100:.1f}% apart). '
                f'Check tag_size, calibration, or depth/RGB alignment.', throttle_duration_sec=2.0)
            return False
        return True

    def tag_depth(self, corners, depth_m, rgb_wh, scale=0.75):
        '''Median depth (meters) over the inner `scale` fraction of the tag. Assumes depth is aligned to RGB,
        so RGB pixels map to depth pixels by the ratio of the image sizes.'''
        rgb_w, rgb_h = rgb_wh
        c = corners.reshape(-1, 2)
        center = c.mean(axis=0)
        c = center + scale * (c - center)

        dh, dw = depth_m.shape[:2]
        pts = c * np.array([dw / float(rgb_w), dh / float(rgb_h)])

        mask = np.zeros((dh, dw), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(pts).astype(np.int32), 1)

        vals = depth_m[mask.astype(bool)]
        vals = vals[np.isfinite(vals) & (vals > 0.0) & (vals < 5.0)]
        if vals.size == 0:
            return None
        return float(np.median(vals))

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------
    def make_pose(self, stamp, p, R):
        q = R.as_quat()   # x, y, z, w
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.target_frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(p[0]), float(p[1]), float(p[2]))
        pose.pose.orientation.x, pose.pose.orientation.y = float(q[0]), float(q[1])
        pose.pose.orientation.z, pose.pose.orientation.w = float(q[2]), float(q[3])
        return pose

    def publish_pose(self, stamp, p, R):
        # Standard tag convention (OpenCV): x right, y up, z out of the tag face
        self.pose_pub.publish(self.make_pose(stamp, p, R))

        # Visualization only: +X along the tag normal, flipped to point into the tag
        R_display = R * Rotation.from_euler('y', -90, degrees=True) * Rotation.from_euler('z', 180, degrees=True)
        self.display_pub.publish(self.make_pose(stamp, p, R_display))

        if self.publish_tf:
            q = R.as_quat()
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.target_frame
            tf.child_frame_id = f'tag36h11_{self.tag_id}'
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (
                float(p[0]), float(p[1]), float(p[2]))
            tf.transform.rotation.x, tf.transform.rotation.y = float(q[0]), float(q[1])
            tf.transform.rotation.z, tf.transform.rotation.w = float(q[2]), float(q[3])
            self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = ProcessImage()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()