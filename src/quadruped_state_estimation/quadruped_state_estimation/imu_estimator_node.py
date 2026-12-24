#!/usr/bin/env python3
"""ROS 2 IMU State Estimator Node for Dingo-X.

Implements Sections 5.1-5.6 of `docs/ARCHITECTURE_CONTRACT.md`:

Subscriptions (200 Hz input):
  - `/imu/data_raw` (`sensor_msgs/msg/Imu`, SENSOR_DATA QoS: BEST_EFFORT/VOLATILE/KEEP_LAST(5))

Publishers (100 Hz output, `frame_id='base_link'`):
  - `/imu/data_filtered` (`sensor_msgs/msg/Imu`, STATE_PUB QoS: RELIABLE/VOLATILE/KEEP_LAST(10))
  - `/quadruped/body_rpy` (`geometry_msgs/msg/Vector3Stamped`, STATE_PUB QoS)

Services:
  - `/quadruped/calibrate_imu` (`std_srvs/srv/Trigger`): non-blocking calibration using the
    recent 200-sample ring buffer; rejects cleanly when the robot is actively moving.
"""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from quadruped_state_estimation.imu_filter import (
    ImuAttitudeFilter,
    ImuEstimate,
    ImuFilterConfig,
    rpy_to_quaternion,
)


MAX_IMU_DT_S: float = 0.05
CALIBRATION_BUFFER_SIZE: int = 200
MIN_CALIBRATION_SAMPLES: int = 20

# Stationary validation thresholds for non-blocking ring-buffer calibration
CALIB_MAX_GYRO_STD_RADS: float = 0.08
CALIB_MAX_GYRO_NORM_RADS: float = 0.35
CALIB_MAX_ACCEL_STD_MPS2: float = 0.50
CALIB_MAX_ACCEL_G_ERR: float = 0.15

# Realistic diagonal covariances for filtered IMU output (row-major 3x3)
ORIENTATION_COVARIANCE: Tuple[float, ...] = (
    1.0e-4, 0.0, 0.0,
    0.0, 1.0e-4, 0.0,
    0.0, 0.0, 1.0e-2,  # Higher yaw variance (unobservable from accelerometer)
)
ANGULAR_VELOCITY_COVARIANCE: Tuple[float, ...] = (
    2.5e-5, 0.0, 0.0,
    0.0, 2.5e-5, 0.0,
    0.0, 0.0, 2.5e-5,
)
LINEAR_ACCELERATION_COVARIANCE: Tuple[float, ...] = (
    4.0e-4, 0.0, 0.0,
    0.0, 4.0e-4, 0.0,
    0.0, 0.0, 4.0e-4,
)


class ImuEstimatorNode(Node):
    """200 Hz-in / 100 Hz-out acceleration-gated complementary IMU attitude estimator."""

    def __init__(self) -> None:
        super().__init__("imu_estimator_node")

        # ------------------------------------------------------------------
        # 1. Declare & load parameters matching dingo_x_params.yaml
        # ------------------------------------------------------------------
        self.declare_parameter("imu_filter.alpha", 0.996)
        self.declare_parameter("imu_filter.accel_gate_min_g", 0.92)
        self.declare_parameter("imu_filter.accel_gate_max_g", 1.08)
        self.declare_parameter("imu_filter.max_accel_fusion_gyro_rads", 0.80)
        self.declare_parameter("imu_filter.bias_learning_rate", 0.002)

        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("output_rate_hz", 100.0)
        self.declare_parameter("base_frame_id", "base_link")

        alpha = float(self.get_parameter("imu_filter.alpha").value)
        accel_gate_min_g = float(self.get_parameter("imu_filter.accel_gate_min_g").value)
        accel_gate_max_g = float(self.get_parameter("imu_filter.accel_gate_max_g").value)
        max_gyro_gate = float(self.get_parameter("imu_filter.max_accel_fusion_gyro_rads").value)
        bias_learning_rate = float(self.get_parameter("imu_filter.bias_learning_rate").value)

        publish_rate_param = float(self.get_parameter("publish_rate_hz").value)
        output_rate_param = float(self.get_parameter("output_rate_hz").value)
        if not math.isclose(publish_rate_param, 100.0, rel_tol=0.0, abs_tol=1e-9):
            publish_rate_hz = publish_rate_param
        else:
            publish_rate_hz = output_rate_param

        if not math.isfinite(publish_rate_hz) or publish_rate_hz <= 0.0:
            self.get_logger().warning(
                f"Invalid publish_rate_hz ({publish_rate_hz}); falling back to 100.0 Hz."
            )
            publish_rate_hz = 100.0

        self._publish_rate_hz: float = publish_rate_hz
        self._base_frame_id: str = str(self.get_parameter("base_frame_id").value) or "base_link"

        # ------------------------------------------------------------------
        # 2. Initialize attitude filter & 200-sample calibration ring buffer
        # ------------------------------------------------------------------
        self._filter_config = ImuFilterConfig(
            alpha=alpha,
            accel_gate_min_g=accel_gate_min_g,
            accel_gate_max_g=accel_gate_max_g,
            max_accel_fusion_gyro_rads=max_gyro_gate,
            bias_learning_rate=bias_learning_rate,
        )
        self._filter = ImuAttitudeFilter(config=self._filter_config)

        # Ring buffer of recent (gyro_xyz, accel_xyz) samples for instant calibration
        self._calib_buffer: Deque[Tuple[np.ndarray, np.ndarray]] = deque(
            maxlen=CALIBRATION_BUFFER_SIZE
        )
        self._last_imu_time_s: Optional[float] = None
        self._latest_estimate: Optional[ImuEstimate] = None

        # ------------------------------------------------------------------
        # 3. Contract Section 5.2 QoS profiles, pubs, sub, and service
        # ------------------------------------------------------------------
        sensor_data_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        state_pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._imu_raw_sub = self.create_subscription(
            Imu,
            "/imu/data_raw",
            self._imu_raw_callback,
            sensor_data_qos,
        )

        self._imu_filtered_pub = self.create_publisher(
            Imu,
            "/imu/data_filtered",
            state_pub_qos,
        )
        self._body_rpy_pub = self.create_publisher(
            Vector3Stamped,
            "/quadruped/body_rpy",
            state_pub_qos,
        )

        self._calibrate_srv = self.create_service(
            Trigger,
            "/quadruped/calibrate_imu",
            self._calibrate_imu_callback,
        )

        self._publish_timer = self.create_timer(
            1.0 / self._publish_rate_hz,
            self._publish_timer_callback,
        )

        self.get_logger().info(
            f"imu_estimator_node started (alpha={alpha:.3f}, "
            f"accel_gate=[{accel_gate_min_g:.2f}, {accel_gate_max_g:.2f}] g, "
            f"bias_lr={bias_learning_rate:.4f}, pub_rate={self._publish_rate_hz:.1f} Hz, "
            f"frame='{self._base_frame_id}')"
        )

    # ------------------------------------------------------------------
    # Subscription Callback (200 Hz full-rate filter update)
    # ------------------------------------------------------------------
    def _extract_stamp_seconds(self, msg: Imu) -> float:
        """Extract message timestamp in seconds, falling back to ROS clock if unset."""
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if stamp_s > 0.0 and math.isfinite(stamp_s):
            return stamp_s
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _imu_raw_callback(self, msg: Imu) -> None:
        """Process raw IMU sample at full 200 Hz input rate."""
        accel = np.array(
            [
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
            ],
            dtype=np.float64,
        )
        gyro = np.array(
            [
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
            ],
            dtype=np.float64,
        )

        current_time_s = self._extract_stamp_seconds(msg)
        if self._last_imu_time_s is None:
            dt = 0.0
        else:
            raw_dt = current_time_s - self._last_imu_time_s
            dt = max(0.0, min(MAX_IMU_DT_S, raw_dt))
        self._last_imu_time_s = current_time_s

        if np.all(np.isfinite(gyro)) and np.all(np.isfinite(accel)):
            self._calib_buffer.append((gyro, accel))

        estimate = self._filter.update(accel, gyro, dt)
        if estimate.valid:
            self._latest_estimate = estimate

    # ------------------------------------------------------------------
    # Publisher Timer (100 Hz filtered state output)
    # ------------------------------------------------------------------
    def _publish_timer_callback(self) -> None:
        """Publish filtered IMU message and REP-103 body RPY at 100 Hz."""
        est = self._latest_estimate
        if est is None:
            return

        stamp_msg = self.get_clock().now().to_msg()
        quat = rpy_to_quaternion(est.roll, est.pitch, est.yaw)

        imu_msg = Imu()
        imu_msg.header.stamp = stamp_msg
        imu_msg.header.frame_id = self._base_frame_id
        imu_msg.orientation.x = float(quat[0])
        imu_msg.orientation.y = float(quat[1])
        imu_msg.orientation.z = float(quat[2])
        imu_msg.orientation.w = float(quat[3])
        imu_msg.orientation_covariance = list(ORIENTATION_COVARIANCE)

        imu_msg.angular_velocity.x = float(est.angular_velocity[0])
        imu_msg.angular_velocity.y = float(est.angular_velocity[1])
        imu_msg.angular_velocity.z = float(est.angular_velocity[2])
        imu_msg.angular_velocity_covariance = list(ANGULAR_VELOCITY_COVARIANCE)

        imu_msg.linear_acceleration.x = float(est.linear_acceleration[0])
        imu_msg.linear_acceleration.y = float(est.linear_acceleration[1])
        imu_msg.linear_acceleration.z = float(est.linear_acceleration[2])
        imu_msg.linear_acceleration_covariance = list(LINEAR_ACCELERATION_COVARIANCE)

        self._imu_filtered_pub.publish(imu_msg)

        rpy_msg = Vector3Stamped()
        rpy_msg.header.stamp = stamp_msg
        rpy_msg.header.frame_id = self._base_frame_id
        rpy_msg.vector.x = float(est.roll)
        rpy_msg.vector.y = float(est.pitch)
        rpy_msg.vector.z = float(est.yaw)

        self._body_rpy_pub.publish(rpy_msg)

    # ------------------------------------------------------------------
    # Non-Blocking Stationary Calibration Service
    # ------------------------------------------------------------------
    def _calibrate_imu_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Calibrate gyro bias & level trim from the recent 200-sample ring buffer."""
        n_samples = len(self._calib_buffer)
        if n_samples < MIN_CALIBRATION_SAMPLES:
            response.success = False
            response.message = (
                f"Calibration rejected: insufficient IMU samples "
                f"({n_samples}/{MIN_CALIBRATION_SAMPLES} minimum)."
            )
            self.get_logger().warning(response.message)
            return response

        gyro_samples = np.array([sample[0] for sample in self._calib_buffer], dtype=np.float64)
        accel_samples = np.array([sample[1] for sample in self._calib_buffer], dtype=np.float64)

        gyro_std_norm = float(np.linalg.norm(np.std(gyro_samples, axis=0)))
        mean_gyro_norm = float(np.linalg.norm(np.mean(gyro_samples, axis=0)))
        accel_std_norm = float(np.linalg.norm(np.std(accel_samples, axis=0)))
        mean_accel_g = (
            float(np.linalg.norm(np.mean(accel_samples, axis=0)))
            / self._filter_config.gravity_mps2
        )

        if (
            gyro_std_norm > CALIB_MAX_GYRO_STD_RADS
            or mean_gyro_norm > CALIB_MAX_GYRO_NORM_RADS
            or accel_std_norm > CALIB_MAX_ACCEL_STD_MPS2
            or abs(mean_accel_g - 1.0) > CALIB_MAX_ACCEL_G_ERR
        ):
            response.success = False
            response.message = (
                f"Calibration rejected: robot is moving "
                f"(gyro_std={gyro_std_norm:.4f} rad/s, mean_gyro={mean_gyro_norm:.4f} rad/s, "
                f"accel_std={accel_std_norm:.4f} m/s^2, mean_accel={mean_accel_g:.3f} g)."
            )
            self.get_logger().warning(response.message)
            return response

        try:
            result = self._filter.calibrate_from_buffer(
                gyro_samples=gyro_samples,
                accel_samples=accel_samples,
                zero_level_trim=True,
            )
        except ValueError as exc:
            response.success = False
            response.message = f"Calibration failed: {exc}"
            self.get_logger().error(response.message)
            return response

        self._latest_estimate = self._filter.last_estimate
        bias = result["gyro_bias"]
        response.success = True
        response.message = (
            f"IMU calibrated from {result['num_gyro_samples']} stationary samples: "
            f"gyro_bias=[{bias[0]:.5f}, {bias[1]:.5f}, {bias[2]:.5f}] rad/s, "
            f"trim=(roll={result['roll_trim']:.4f}, pitch={result['pitch_trim']:.4f}) rad."
        )
        self.get_logger().info(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuEstimatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
