#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_srvs.srv import SetBool

from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs

from cv_bridge import CvBridge
import cv2


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")

        # --- Configuration & State ---
        self.detect_enabled = False
        self.base_frame = "world"         # Reference frame in URDF
        self.camera_frame = "camera"      # Fallback camera frame if image header is empty
        self.is_optical_frame = False     # Set True ONLY if frame uses +Z forward, +X right, +Y down
        self.real_object_radius = 1.0     # Physical radius of the round object in meters

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Publishers ---
        self.publisher_camera_detected = self.create_publisher(
            Image, "image_with_rect", 10
        )
        self.publisher_pose = self.create_publisher(
            PointStamped, "detected_object", 10
        )

        # --- Subscribers ---
        self.subscriber_camera = self.create_subscription(
            Image, "camera", self.callback_camera, 10
        )
        self.subscriber_camera_info = self.create_subscription(
            CameraInfo, "camera_info", self.callback_camera_info, 10
        )

        # --- Services ---
        self.service_detect_enable = self.create_service(
            SetBool, "detect_enable", self.detect_enable
        )

        self.get_logger().info("CameraNode has been started (detection disabled by default)")

    def callback_camera_info(self, msg: CameraInfo):
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]
            self.get_logger().info(
                f"Camera intrinsics received: fx={self.fx:.2f}, fy={self.fy:.2f}, "
                f"cx={self.cx:.2f}, cy={self.cy:.2f}"
            )
            # Intrinsics are static; unsubscribe to save CPU
            self.destroy_subscription(self.subscriber_camera_info)
        else:
            self.get_logger().warn(
                "Received invalid CameraInfo (fx or fy is 0)", throttle_duration_sec=5.0
            )

    def callback_camera(self, msg: Image):
        # Respect the SetBool service state
        if not self.detect_enabled:
            return

        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # 1. Convert to grayscale and blur to reduce false circle detections
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2)

        # 2. Detect round shapes (circles)
        circles = cv2.HoughCircles(
            gray,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=50,
            param1=100,
            param2=30,
            minRadius=10,
            maxRadius=200,
        )

        # 3. Draw bounding rectangle and compute 3D position
        if circles is not None:
            for x, y, r in circles[0].astype(int):
                cv2.rectangle(cv_image, (x - r, y - r), (x + r, y + r), (0, 255, 0), 3)

                if self.fx is not None and r > 0:
                    self.publish_base_position(x, y, r, msg.header.stamp, self.camera_frame)
                else:
                    self.get_logger().warn(
                        f"Skipping 3D pose: fx={self.fx}, r={r}", throttle_duration_sec=2.0
                    )

        out_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
        out_msg.header = msg.header
        self.publisher_camera_detected.publish(out_msg)

    def publish_base_position(self, u: int, v: int, r_px: int, stamp, source_frame: str):
        # 1. Pinhole projection in optical coordinates (+Z forward, +X right, +Y down)
        z_opt = (self.fx * self.real_object_radius) / float(r_px)
        x_opt = (u - self.cx) * z_opt / self.fx
        y_opt = (v - self.cy) * z_opt / self.fy

        point_in_cam = PointStamped()
        point_in_cam.header.frame_id = source_frame
        point_in_cam.header.stamp = stamp

        if self.is_optical_frame:
            point_in_cam.point.x = x_opt
            point_in_cam.point.y = y_opt
            point_in_cam.point.z = z_opt
        else:
            # Convert optical frame -> standard ROS link frame (+X forward, +Y left, +Z up)
            point_in_cam.point.x = z_opt
            point_in_cam.point.y = -x_opt
            point_in_cam.point.z = -y_opt

        self.get_logger().info(
            f"[DEBUG] Pixel: (u={u}, v={v}, r={r_px}px) | "
            f"Cam Frame ({source_frame}): x={point_in_cam.point.x:.3f}, "
            f"y={point_in_cam.point.y:.3f}, z={point_in_cam.point.z:.3f}"
        )

        # 2. Transform from camera frame -> base frame using TF2
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                source_frame,
                rclpy.time.Time(),
            )
            point_in_base = tf2_geometry_msgs.do_transform_point(point_in_cam, transform)

            self.get_logger().info(
                f"[DEBUG] Base Frame ({self.base_frame}): "
                f"x={point_in_base.point.x:.3f}, y={point_in_base.point.y:.3f}, "
                f"z={point_in_base.point.z:.3f}"
            )

            # 3. Publish object position in base frame
            self.publisher_pose.publish(point_in_base)

        except (LookupException, ConnectivityException, ExtrapolationException) as ex:
            self.get_logger().warn(
                f"TF lookup failed ({source_frame} -> {self.base_frame}): {ex}",
                throttle_duration_sec=2.0,
            )

    def detect_enable(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self.detect_enabled = request.data
        response.success = True
        response.message = "Detect enabled" if self.detect_enabled else "Detect disabled"
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
