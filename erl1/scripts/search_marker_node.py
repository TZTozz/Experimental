#!/usr/bin/env python3

import math
import os
import random
import cv2
import numpy as np
import rclpy
from rclpy.lifecycle import LifecycleState, TransitionCallbackReturn
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Int32, Bool
from aruco_opencv_msgs.msg import ArucoDetection
from plansys2_support_py.ActionExecutorClient import ActionExecutorClient


class SearchMarkerAction(ActionExecutorClient):

    def __init__(self):
        super().__init__('search_marker_node', 0.2)

        # Declare topics and parameters (overridden by config/action_node.yaml)
        self.declare_parameter('aruco_topic', '/aruco_detections')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('marker_image_topic', '/marker_image')
        self.declare_parameter('detected_marker_topic', '/detected_marker_id')
        self.declare_parameter('treasure_claimed_topic', '/treasure_claimed')
        self.declare_parameter('treasure_image_path', '')
        self.declare_parameter('marker_size', 0.2)
        self.declare_parameter('required_consecutive', 5)
        self.declare_parameter('required_centered', 3)
        self.declare_parameter('center_tolerance', 0.04)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('max_center_vel', 0.35)
        self.declare_parameter('min_center_vel', 0.08)
        self.declare_parameter('search_vel', 0.4)
        self.declare_parameter('lost_timeout_sec', 1.5)
        self.declare_parameter('overlay_timeout_sec', 0.5)
        self.declare_parameter('max_detection_distance', 7.5)
        self.declare_parameter('hint_timeout_sec', 8.0)

        aruco_topic = self.get_parameter('aruco_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        image_topic = self.get_parameter('image_topic').value
        marker_image_topic = self.get_parameter('marker_image_topic').value
        detected_marker_topic = self.get_parameter('detected_marker_topic').value
        treasure_claimed_topic = self.get_parameter('treasure_claimed_topic').value
        treasure_image_path = self.get_parameter('treasure_image_path').value

        self.marker_size_ = float(self.get_parameter('marker_size').value)
        self.required_consecutive_ = int(self.get_parameter('required_consecutive').value)
        self.required_centered_ = int(self.get_parameter('required_centered').value)
        self.center_tolerance_ = float(self.get_parameter('center_tolerance').value)
        self.kp_angular_ = float(self.get_parameter('kp_angular').value)
        self.max_center_vel_ = float(self.get_parameter('max_center_vel').value)
        self.min_center_vel_ = float(self.get_parameter('min_center_vel').value)
        self.search_vel_ = float(self.get_parameter('search_vel').value)
        self.lost_timeout_sec_ = float(self.get_parameter('lost_timeout_sec').value)
        self.overlay_timeout_sec_ = float(self.get_parameter('overlay_timeout_sec').value)
        self.max_detection_distance_ = float(self.get_parameter('max_detection_distance').value)
        self.hint_timeout_sec_ = float(self.get_parameter('hint_timeout_sec').value)

        self.bridge_ = CvBridge()
        self.k_matrix_ = None
        self.latest_markers_ = []
        self.latest_markers_time_ = None

        # Persists across activations to avoid latching onto the marker we just left
        self.last_done_id_ = -1
        self.hint_dir_ = 0.0
        self.hint_time_ = None

        # Celebration overlay state
        self.treasure_found_ = False
        self.celebration_start_time_ = None
        self.treasure_img_ = None

        if treasure_image_path and os.path.isfile(treasure_image_path):
            loaded = cv2.imread(treasure_image_path, cv2.IMREAD_UNCHANGED)
            if loaded is not None:
                if loaded.ndim == 2:
                    loaded = cv2.cvtColor(loaded, cv2.COLOR_GRAY2BGR)
                self.treasure_img_ = loaded
                self.get_logger().info(f'Loaded treasure image: {treasure_image_path}')
            else:
                self.get_logger().warn(
                    f'Could not decode {treasure_image_path}; using built-in chest graphic'
                )
        elif treasure_image_path:
            self.get_logger().warn(
                f'Image not found at {treasure_image_path}; using built-in chest graphic'
            )

        rng = random.Random(42)
        palette = [
            (0, 215, 255),    # Gold
            (60, 245, 255),   # Bright yellow
            (60, 200, 60),    # Green
            (80, 120, 255),   # Coral red
            (255, 200, 80),   # Sky blue
            (220, 100, 255),  # Magenta
        ]
        self.confetti_ = [
            (
                rng.random(),
                rng.random(),
                rng.uniform(0.18, 0.45),
                rng.randint(3, 6),
                rng.choice(palette),
                rng.uniform(0.0, 2.0 * math.pi),
            )
            for _ in range(45)
        ]

        latched_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers
        self.cmd_pub_ = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.marker_img_pub_ = self.create_publisher(Image, marker_image_topic, 10)
        self.marker_id_pub_ = self.create_publisher(
            Int32, detected_marker_topic, latched_qos
        )

        # Subscribers (kept alive across lifecycle states for /marker_image and approach hints)
        self.aruco_sub_ = self.create_subscription(
            ArucoDetection, aruco_topic, self.aruco_callback, 10
        )
        self.cam_info_sub_ = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, 10
        )
        self.image_sub_ = self.create_subscription(
            Image, image_topic, self.image_callback, 10
        )
        self.treasure_sub_ = self.create_subscription(
            Bool, treasure_claimed_topic, self.treasure_claimed_callback, latched_qos
        )

        self._reset_state()

    def _reset_state(self):
        self.target_location_ = ''
        self.state_ = 'IDLE'  # IDLE -> SEARCHING -> CENTERING -> DONE
        self.candidate_id_ = -1
        self.locked_id_ = -1
        self.consecutive_detections_ = 0
        self.centered_frames_ = 0
        self.last_seen_time_ = None
        self.last_angle_error_ = 0.0
        self.active_search_dir_ = 1.0  # +1.0 = CCW (left), -1.0 = CW (right)
        self.progress_ = 0.0

    def _publish_marker_id(self, marker_id: int):
        msg = Int32()
        msg.data = int(marker_id)
        self.marker_id_pub_.publish(msg)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._reset_state()
        self._publish_marker_id(-1)

        if len(self.current_arguments) >= 2:
            self.target_location_ = self.current_arguments[1].lower()

        if self.hint_time_ is not None and self.hint_dir_ != 0.0:
            age = (self.get_clock().now() - self.hint_time_).nanoseconds * 1e-9
            if age <= self.hint_timeout_sec_:
                self.active_search_dir_ = self.hint_dir_
                direction = 'right (CW)' if self.active_search_dir_ < 0 else 'left (CCW)'
                self.get_logger().info(
                    f'Using approach sighting ({age:.1f}s ago): turning {direction}'
                )
        self.hint_dir_ = 0.0
        self.hint_time_ = None

        self.state_ = 'SEARCHING'
        self.get_logger().info(
            f'Searching for closest ArUco marker at location {self.target_location_}'
        )
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        if self.state_ == 'DONE' and self.locked_id_ >= 0:
            self.last_done_id_ = self.locked_id_
        self.hint_dir_ = 0.0
        self.hint_time_ = None
        self.stop_robot()
        self._reset_state()
        return super().on_deactivate(state)

    def camera_info_callback(self, msg: CameraInfo):
        self.k_matrix_ = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def treasure_claimed_callback(self, msg: Bool):
        if msg.data and not self.treasure_found_:
            self.treasure_found_ = True
            self.celebration_start_time_ = self.get_clock().now()
            self.get_logger().info('Treasure claimed! Showing celebration overlay.')
        elif not msg.data and self.treasure_found_:
            self.treasure_found_ = False
            self.celebration_start_time_ = None

    def aruco_callback(self, msg: ArucoDetection):
        self.latest_markers_ = list(msg.markers)
        self.latest_markers_time_ = self.get_clock().now()

        if self.state_ == 'DONE':
            return

        if self.state_ == 'IDLE':
            approach_markers = [
                m for m in msg.markers
                if 0.05 < m.pose.position.z <= self.max_detection_distance_
                and m.marker_id != self.last_done_id_
            ]
            if approach_markers:
                closest = min(approach_markers, key=lambda m: m.pose.position.z)
                angle_error = math.atan2(closest.pose.position.x, closest.pose.position.z)
                self.hint_dir_ = -1.0 if angle_error > 0.0 else 1.0
                self.hint_time_ = self.get_clock().now()
            return

        valid_markers = [
            m for m in msg.markers
            if 0.05 < m.pose.position.z <= self.max_detection_distance_
        ]

        if self.state_ == 'SEARCHING':
            if not valid_markers:
                self.candidate_id_ = -1
                self.consecutive_detections_ = 0
                return

            closest = min(valid_markers, key=lambda m: m.pose.position.z)
            angle_error = math.atan2(closest.pose.position.x, closest.pose.position.z)
            self.last_angle_error_ = angle_error
            self.active_search_dir_ = -1.0 if angle_error > 0.0 else 1.0

            if closest.marker_id == self.candidate_id_:
                self.consecutive_detections_ += 1
            else:
                self.candidate_id_ = closest.marker_id
                self.consecutive_detections_ = 1

            self.last_seen_time_ = self.get_clock().now()
            self.stop_robot()

            if self.consecutive_detections_ >= self.required_consecutive_:
                self.locked_id_ = self.candidate_id_
                self.state_ = 'CENTERING'
                self.centered_frames_ = 0
                self.get_logger().info(
                    f'Confirmed marker ID {self.locked_id_} '
                    f'({self.required_consecutive_} consecutive frames) at {self.target_location_}. Centering...'
                )

        if self.state_ == 'CENTERING':
            target_marker = next(
                (m for m in valid_markers if m.marker_id == self.locked_id_), None
            )
            if target_marker is None:
                self.centered_frames_ = 0
                self.stop_robot()
                return

            self.last_seen_time_ = self.get_clock().now()
            x = target_marker.pose.position.x
            z = target_marker.pose.position.z
            angle_error = math.atan2(x, z)
            self.last_angle_error_ = angle_error

            if abs(angle_error) <= self.center_tolerance_:
                self.stop_robot()
                self.centered_frames_ += 1
                if self.centered_frames_ >= self.required_centered_:
                    self._publish_marker_id(self.locked_id_)
                    self.state_ = 'DONE'
                    self.get_logger().info(
                        f'Centered on marker ID {self.locked_id_} at {self.target_location_} '
                        f'(err={angle_error:.3f} rad)'
                    )
            else:
                self.centered_frames_ = 0
                cmd = -self.kp_angular_ * angle_error
                cmd = max(-self.max_center_vel_, min(self.max_center_vel_, cmd))
                if abs(cmd) < self.min_center_vel_:
                    cmd = math.copysign(self.min_center_vel_, cmd)

                twist = Twist()
                twist.angular.z = cmd
                self.cmd_pub_.publish(twist)

    def _draw_treasure_overlay(self, img: np.ndarray):
        h, w = img.shape[:2]
        u = min(w, h) / 480.0
        t = 0.0
        if self.celebration_start_time_ is not None:
            t = (self.get_clock().now() - self.celebration_start_time_).nanoseconds * 1e-9

        # Dim live camera behind the celebration screen
        dim = img.copy()
        cv2.rectangle(dim, (0, 0), (w, h), (15, 15, 25), -1)
        cv2.addWeighted(dim, 0.48, img, 0.52, 0, img)

        # Falling animated confetti
        for x_frac, y0_frac, speed, radius, color, phase in self.confetti_:
            px = int((x_frac * w + math.sin(t * 3.0 + phase) * 20.0 * u) % w)
            py = int(((y0_frac + t * speed) % 1.0) * h)
            cv2.circle(img, (px, py), max(2, int(radius * u)), color, -1)

        if self.treasure_img_ is not None:
            th, tw = self.treasure_img_.shape[:2]
            scale = min((w * 0.42) / max(tw, 1), (h * 0.48) / max(th, 1))
            nw = max(1, min(w, int(tw * scale)))
            nh = max(1, min(h, int(th * scale)))
            resized = cv2.resize(self.treasure_img_, (nw, nh), interpolation=cv2.INTER_AREA)

            x1 = max(0, min(w - nw, (w - nw) // 2))
            y1 = max(0, min(h - nh, int(h * 0.54) - nh // 2))
            if resized.shape[2] == 4:
                alpha = resized[:, :, 3:4].astype(np.float32) / 255.0
                bgr = resized[:, :, :3].astype(np.float32)
                roi = img[y1:y1 + nh, x1:x1 + nw].astype(np.float32)
                img[y1:y1 + nh, x1:x1 + nw] = (
                    alpha * bgr + (1.0 - alpha) * roi
                ).astype(np.uint8)
            else:
                img[y1:y1 + nh, x1:x1 + nw] = resized[:, :, :3]
        else:
            cx = w // 2
            cy = int(h * 0.56)
            cw = int(170 * u)
            ch = int(85 * u)

            # Pulsing golden glow
            glow = img.copy()
            glow_r = max(1, int((115 + 12 * math.sin(t * 5.0)) * u))
            cv2.circle(glow, (cx, cy + int(10 * u)), glow_r, (0, 200, 255), -1)
            cv2.addWeighted(glow, 0.22, img, 0.78, 0, img)

            # Open lid + dark interior
            lid_pts = np.array([
                [cx - cw // 2, cy],
                [cx + cw // 2, cy],
                [cx + int(cw * 0.44), cy - int(55 * u)],
                [cx - int(cw * 0.44), cy - int(55 * u)],
            ], dtype=np.int32)
            cv2.fillPoly(img, [lid_pts], (18, 45, 92))
            cv2.polylines(img, [lid_pts], True, (0, 210, 255), max(2, int(3 * u)))

            # Pile of overflowing gold coins
            coin_r = max(4, int(13 * u))
            coin_offsets = [
                (-48, -4), (-28, -12), (-8, -18), (12, -16), (32, -10), (50, -3),
                (-36, -2), (-16, -6), (4, -8), (24, -4), (40, -1),
            ]
            for ox, oy in coin_offsets:
                pt = (cx + int(ox * u), cy + int(oy * u))
                cv2.circle(img, pt, coin_r, (0, 215, 255), -1)
                cv2.circle(img, pt, coin_r, (0, 140, 200), 1)
                cv2.circle(
                    img,
                    (pt[0] - coin_r // 3, pt[1] - coin_r // 3),
                    max(1, coin_r // 4),
                    (160, 250, 255),
                    -1,
                )

            # Chest body + gold straps + lock
            cv2.rectangle(img, (cx - cw // 2, cy), (cx + cw // 2, cy + ch), (25, 65, 125), -1)
            cv2.rectangle(
                img, (cx - cw // 2, cy), (cx + cw // 2, cy + ch), (15, 35, 70), max(2, int(3 * u))
            )
            strap_w = max(4, int(14 * u))
            for sx in (cx - int(cw * 0.34), cx + int(cw * 0.34)):
                cv2.rectangle(
                    img, (sx - strap_w // 2, cy), (sx + strap_w // 2, cy + ch), (0, 205, 255), -1
                )
            cv2.rectangle(
                img, (cx - cw // 2, cy), (cx + cw // 2, cy + max(4, int(10 * u))), (0, 215, 255), -1
            )

            lock_w, lock_h = int(28 * u), int(34 * u)
            cv2.rectangle(
                img,
                (cx - lock_w // 2, cy - int(4 * u)),
                (cx + lock_w // 2, cy + lock_h),
                (0, 225, 255),
                -1,
            )
            cv2.circle(img, (cx, cy + int(14 * u)), max(2, int(5 * u)), (20, 30, 50), -1)

            # Blinking 4-point sparkles
            for i, (sx, sy) in enumerate([(-115, -45), (120, -35), (-130, 30), (132, 35)]):
                sr = int((8 + 6 * max(0.0, math.sin(t * 6.0 + i * 1.7))) * u)
                sp = (cx + int(sx * u), cy + int(sy * u))
                cv2.line(img, (sp[0] - sr, sp[1]), (sp[0] + sr, sp[1]), (150, 255, 255), 2)
                cv2.line(img, (sp[0], sp[1] - sr), (sp[0], sp[1] + sr), (150, 255, 255), 2)

        # Top banner: "TREASURE FOUND!"
        font = cv2.FONT_HERSHEY_DUPLEX
        title = 'TREASURE FOUND!'
        title_scale = max(0.7, 1.45 * u)
        title_thick = max(2, int(3 * u))
        (tw, _), _ = cv2.getTextSize(title, font, title_scale, title_thick)
        if tw > int(w * 0.9):
            title_scale *= (w * 0.9) / max(tw, 1)
            (tw, _), _ = cv2.getTextSize(title, font, title_scale, title_thick)
        tx = (w - tw) // 2
        ty = int(h * 0.20)
        cv2.putText(
            img, title, (tx + 3, ty + 3), font, title_scale, (0, 0, 0), title_thick + 2, cv2.LINE_AA
        )
        cv2.putText(
            img, title, (tx, ty), font, title_scale, (0, 225, 255), title_thick, cv2.LINE_AA
        )

        # Bottom subtitle
        sub = 'Key verified - Mission complete'
        sub_scale = max(0.45, 0.7 * u)
        sub_thick = max(1, int(2 * u))
        (sw, _), _ = cv2.getTextSize(sub, font, sub_scale, sub_thick)
        sx = (w - sw) // 2
        sy = int(h * 0.88)
        cv2.putText(
            img, sub, (sx + 2, sy + 2), font, sub_scale, (0, 0, 0), sub_thick + 1, cv2.LINE_AA
        )
        cv2.putText(
            img, sub, (sx, sy), font, sub_scale, (245, 245, 245), sub_thick, cv2.LINE_AA
        )

    def image_callback(self, msg: Image):
        img = self.bridge_.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if self.treasure_found_:
            self._draw_treasure_overlay(img)
            out_msg = self.bridge_.cv2_to_imgmsg(img, encoding='bgr8')
            out_msg.header = msg.header
            self.marker_img_pub_.publish(out_msg)
            return

        h, w = img.shape[:2]

        fresh_detection = (
            self.latest_markers_time_ is not None
            and (self.get_clock().now() - self.latest_markers_time_).nanoseconds * 1e-9
            <= self.overlay_timeout_sec_
        )

        if fresh_detection and self.k_matrix_ is not None:
            fx = self.k_matrix_[0, 0]
            fy = self.k_matrix_[1, 1]
            cx0 = self.k_matrix_[0, 2]
            cy0 = self.k_matrix_[1, 2]

            for marker in self.latest_markers_:
                x = marker.pose.position.x
                y = marker.pose.position.y
                z = marker.pose.position.z
                if z <= 0.05:
                    continue

                u = int(fx * x / z + cx0)
                v = int(fy * y / z + cy0)
                radius = int((self.marker_size_ * math.sqrt(2.0) / 2.0) * fx / z)
                radius = max(5, min(radius, max(h, w)))

                if self.state_ == 'DONE' and marker.marker_id == self.locked_id_:
                    color = (0, 255, 0)
                    label = f'id {marker.marker_id} LOCKED'
                elif self.state_ == 'CENTERING' and marker.marker_id == self.locked_id_:
                    color = (0, 165, 255)
                    label = f'id {marker.marker_id} centering'
                elif (
                    self.state_ == 'SEARCHING'
                    and marker.marker_id == self.candidate_id_
                ):
                    color = (0, 255, 255)
                    label = (
                        f'id {marker.marker_id} '
                        f'({self.consecutive_detections_}/{self.required_consecutive_})'
                    )
                else:
                    color = (0, 0, 255)
                    label = f'id {marker.marker_id}'

                cv2.circle(img, (u, v), radius, color, 2)
                text_pos = (max(5, u - radius), max(25, v - radius - 10))
                cv2.putText(
                    img, label, text_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2
                )

        out_msg = self.bridge_.cv2_to_imgmsg(img, encoding='bgr8')
        out_msg.header = msg.header
        self.marker_img_pub_.publish(out_msg)

    def do_work(self):
        if self.state_ == 'DONE':
            self.stop_robot()
            self.finish(
                True,
                1.0,
                f'Marker {self.locked_id_} confirmed and centered at {self.target_location_}',
            )
            return

        if self.state_ == 'CENTERING':
            if self.last_seen_time_ is not None:
                elapsed = (
                    self.get_clock().now() - self.last_seen_time_
                ).nanoseconds * 1e-9
                if elapsed > self.lost_timeout_sec_:
                    self.get_logger().warn(
                        f'Lost marker ID {self.locked_id_} while centering; resuming search'
                    )
                    self.active_search_dir_ = -1.0 if self.last_angle_error_ > 0.0 else 1.0
                    self.state_ = 'SEARCHING'
                    self.candidate_id_ = -1
                    self.locked_id_ = -1
                    self.consecutive_detections_ = 0
                    self.centered_frames_ = 0
                    return

            self.send_feedback(
                0.85,
                f'Centering marker {self.locked_id_} (err={self.last_angle_error_:.2f} rad)',
            )
            return

        if self.consecutive_detections_ > 0:
            self.stop_robot()
        else:
            twist = Twist()
            twist.angular.z = self.active_search_dir_ * self.search_vel_
            self.cmd_pub_.publish(twist)

        self.progress_ = min(0.75, self.progress_ + 0.02)
        self.send_feedback(
            self.progress_,
            f'Searching marker ({self.consecutive_detections_}/{self.required_consecutive_})',
        )

    def stop_robot(self):
        self.cmd_pub_.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SearchMarkerAction()
    node.trigger_configure()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()