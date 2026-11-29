"""Collect a static IMU window, estimate calibration and write it as YAML."""
from __future__ import annotations

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from imu_calib.calibrator import CalibrationError, ImuSample, estimate
from imu_calib.stationarity import StationarityGate


class CalibrateNode(Node):
    """Sample /imu/data_raw while the gate is quiet, then persist calibration."""

    def __init__(self) -> None:
        super().__init__("imu_calibrate")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("sample_count", 2000)
        self.declare_parameter("gate_window", 50)
        self.declare_parameter("output_file", "imu_calibration.yaml")

        self._samples: list[ImuSample] = []
        self._sample_target = int(self.get_parameter("sample_count").value)
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._output_file = str(self.get_parameter("output_file").value)
        self._gate = StationarityGate(window=int(self.get_parameter("gate_window").value))
        self._armed = False
        self._done = False

        self._status = self.create_publisher(String, "/imu_calibrate/status", 10)
        self.create_subscription(
            Imu,
            self.get_parameter("imu_topic").value,
            self._on_imu,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f"waiting for {self._sample_target} samples of stillness on "
            f"{self.get_parameter('imu_topic').value}"
        )

    def _on_imu(self, msg: Imu) -> None:
        if self._done:
            return
        if msg.header.frame_id != self._frame_id:
            return

        sample = ImuSample(
            ax=msg.linear_acceleration.x,
            ay=msg.linear_acceleration.y,
            az=msg.linear_acceleration.z,
            gx=msg.angular_velocity.x,
            gy=msg.angular_velocity.y,
            gz=msg.angular_velocity.z,
        )
        if not self._gate.update(sample):
            if self._armed and self._samples:
                self.get_logger().info("motion detected, restarting capture")
                self._status.publish(String(data="restarted: motion detected"))
                self._samples.clear()
                self._armed = False
            return

        if not self._armed:
            self._armed = True
            self.get_logger().info("sensor is still, capture started")
            self._status.publish(String(data="capturing"))

        self._samples.append(sample)
        if len(self._samples) < self._sample_target:
            if len(self._samples) % 200 == 0:
                self._status.publish(String(data=f"collecting {len(self._samples)}"))
            return

        self._done = True
        try:
            calibration = estimate(self._samples)
        except CalibrationError as exc:
            self.get_logger().error(f"calibration rejected: {exc}")
            self._status.publish(String(data=f"rejected: {exc}"))
            return

        document = {"frame_id": self._frame_id, "imu_calibration": calibration.to_dict()}
        with open(self._output_file, "w", encoding="utf-8") as handle:
            yaml.safe_dump(document, handle, sort_keys=False)
        self.get_logger().info(f"calibration written to {self._output_file}")
        self._status.publish(String(data="done"))


def main() -> None:
    rclpy.init()
    node = CalibrateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
