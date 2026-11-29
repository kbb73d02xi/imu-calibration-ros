"""Republish raw IMU messages with a saved calibration applied."""
from __future__ import annotations

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from imu_calib.calibrator import Calibration, ImuSample, correct


class ApplyCalibrationNode(Node):
    def __init__(self) -> None:
        super().__init__("imu_apply_calibration")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("output_topic", "/imu/data")
        self.declare_parameter("calibration_file", "imu_calibration.yaml")

        calibration_file = self.get_parameter("calibration_file").value
        with open(calibration_file, encoding="utf-8") as handle:
            document = yaml.safe_load(handle)["imu_calibration"]
        self._calibration = Calibration(
            accel_bias=tuple(document["accel_bias"]),
            gyro_bias=tuple(document["gyro_bias"]),
            accel_scale=tuple(document["accel_scale"]),
            sample_count=int(document.get("sample_count", 0)),
        )

        self._publisher = self.create_publisher(
            Imu, self.get_parameter("output_topic").value, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu,
            self.get_parameter("imu_topic").value,
            self._on_imu,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"calibration loaded from {calibration_file}")

    def _on_imu(self, msg: Imu) -> None:
        sample = correct(
            self._calibration,
            ImuSample(
                ax=msg.linear_acceleration.x,
                ay=msg.linear_acceleration.y,
                az=msg.linear_acceleration.z,
                gx=msg.angular_velocity.x,
                gy=msg.angular_velocity.y,
                gz=msg.angular_velocity.z,
            ),
        )
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.linear_acceleration.x = sample.ax
        out.linear_acceleration.y = sample.ay
        out.linear_acceleration.z = sample.az
        out.angular_velocity.x = sample.gx
        out.angular_velocity.y = sample.gy
        out.angular_velocity.z = sample.gz
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self._publisher.publish(out)


def main() -> None:
    rclpy.init()
    node = ApplyCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
