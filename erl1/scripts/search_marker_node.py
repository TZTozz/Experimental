#!/usr/bin/env python3

import math
import rclpy
from rclpy.lifecycle import LifecycleState, TransitionCallbackReturn
from geometry_msgs.msg import Twist
from aruco_opencv_msgs.msg import ArucoDetection
from plansys2_support_py.ActionExecutorClient import ActionExecutorClient


LOCATION_TO_MARKER_ID = {
    'a': 1,
    'b': 2,
    'c': 3,
    'd': 4,
}


class SearchMarkerAction(ActionExecutorClient):

    def __init__(self):
        super().__init__('search_marker_node', 0.2)

        self.cmd_pub_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.aruco_sub_ = self.create_subscription(
            ArucoDetection, '/aruco_detections', self.aruco_callback, 10
        )

        # Filtering & centering parameters
        self.required_consecutive_ = 5
        self.required_centered_ = 3
        self.center_tolerance_ = 0.04  # rad (~2.3 deg)
        self.kp_angular_ = 1.2
        self.max_center_vel_ = 0.35
        self.min_center_vel_ = 0.08
        self.search_vel_ = 0.4
        self.lost_timeout_sec_ = 1.5

        self._reset_state()

    def _reset_state(self):
        self.expected_id_ = -1
        self.target_location_ = ''
        self.state_ = 'IDLE'  # IDLE -> SEARCHING -> CENTERING -> DONE
        self.consecutive_detections_ = 0
        self.centered_frames_ = 0
        self.last_seen_time_ = None
        self.last_angle_error_ = 0.0
        self.progress_ = 0.0

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._reset_state()

        if len(self.current_arguments) >= 2:
            self.target_location_ = self.current_arguments[1].lower()
            self.expected_id_ = LOCATION_TO_MARKER_ID.get(self.target_location_, -1)

        self.state_ = 'SEARCHING'
        self.get_logger().info(
            f'Searching for marker ID {self.expected_id_} at location {self.target_location_}'
        )
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.stop_robot()
        self._reset_state()
        return super().on_deactivate(state)

    def aruco_callback(self, msg: ArucoDetection):
        if self.expected_id_ < 0 or self.state_ in ('IDLE', 'DONE'):
            return

        target_marker = next(
            (m for m in msg.markers if m.marker_id == self.expected_id_), None
        )

        # Target marker not visible in this frame
        if target_marker is None:
            if self.state_ == 'SEARCHING':
                self.consecutive_detections_ = 0
            elif self.state_ == 'CENTERING':
                self.centered_frames_ = 0
                self.stop_robot()
            return

        # Target marker detected in this frame
        self.last_seen_time_ = self.get_clock().now()
        x = target_marker.pose.position.x
        z = max(target_marker.pose.position.z, 1e-3)
        angle_error = math.atan2(x, z)
        self.last_angle_error_ = angle_error

        if self.state_ == 'SEARCHING':
            self.consecutive_detections_ += 1
            if self.consecutive_detections_ >= self.required_consecutive_:
                self.state_ = 'CENTERING'
                self.centered_frames_ = 0
                self.get_logger().info(
                    f'Confirmed marker ID {self.expected_id_} ({self.required_consecutive_} consecutive frames). Centering...'
                )

        if self.state_ == 'CENTERING':
            if abs(angle_error) <= self.center_tolerance_:
                self.stop_robot()
                self.centered_frames_ += 1
                if self.centered_frames_ >= self.required_centered_:
                    self.state_ = 'DONE'
                    self.get_logger().info(
                        f'Centered on marker ID {self.expected_id_} at {self.target_location_} (err={angle_error:.3f} rad)'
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

    def do_work(self):
        if self.expected_id_ < 0:
            self.stop_robot()
            self.finish(False, 0.0, f'Unknown location: {self.target_location_}')
            return

        if self.state_ == 'DONE':
            self.stop_robot()
            self.finish(
                True,
                1.0,
                f'Marker {self.expected_id_} confirmed and centered at {self.target_location_}',
            )
            return

        if self.state_ == 'CENTERING':
            if self.last_seen_time_ is not None:
                elapsed = (
                    self.get_clock().now() - self.last_seen_time_
                ).nanoseconds * 1e-9
                if elapsed > self.lost_timeout_sec_:
                    self.get_logger().warn(
                        f'Lost marker ID {self.expected_id_} while centering; resuming search'
                    )
                    self.state_ = 'SEARCHING'
                    self.consecutive_detections_ = 0
                    self.centered_frames_ = 0
                    return

            self.send_feedback(
                0.85,
                f'Centering marker {self.expected_id_} (err={self.last_angle_error_:.2f} rad)',
            )
            return

        # Default: SEARCHING state
        twist = Twist()
        twist.angular.z = self.search_vel_
        self.cmd_pub_.publish(twist)

        self.progress_ = min(0.75, self.progress_ + 0.02)
        self.send_feedback(
            self.progress_,
            f'Searching marker {self.expected_id_} ({self.consecutive_detections_}/{self.required_consecutive_})',
        )

    def stop_robot(self):
        self.cmd_pub_.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SearchMarkerAction()
    node.trigger_configure()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()