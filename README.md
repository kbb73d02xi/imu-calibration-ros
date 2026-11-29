# imu-calibration-ros

Static calibration for a 6-axis IMU on a ROS 2 robot.

MEMS IMUs ship with a bias and a scale error. Both feed straight into the
attitude estimate, so a stationary robot drifts and a gravity-aligned one
reads the wrong magnitude. This package removes that offset in two steps:
`calibrate` records a still window and fits the accelerometer and gyroscope
biases plus one gravity scale from the mean vector, then
`apply_calibration` republishes the corrected stream.

The accelerometer bias absorbs the full static mean, so the filter output is
gravity compensated: a resting sensor reads zero on all six axes. Consumers
that need the gravity vector, such as an attitude filter, must add it back
from the known mounting orientation.

The fit is deliberately simple: mean bias, gravity-norm scale, and hard
rejection of windows whose standard deviation or gravity norm looks wrong.
It needs the sensor resting on the robot in its normal mounting, and it is
not a substitute for temperature calibration or axis misalignment work.

## Frames and topics

| Frame | Meaning |
| --- | --- |
| `imu_link` | Sensor frame as mounted, REP-103 axes, origin at the die. |

| Topic | Type | Direction |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | in |
| `/imu/data` | `sensor_msgs/msg/Imu` | out, bias and scale removed, gravity gone |
| `/imu_calibrate/status` | `std_msgs/msg/String` | in-progress and result text |

Samples whose `header.frame_id` is not `imu_link` are ignored, so a driver
that publishes a second IMU on the same graph cannot poison the window.
Orientation fields pass through unchanged.

## Install

```bash
sudo apt install ros-$ROS_DISTRO-desktop python3-yaml
colcon build --packages-select imu_calib
source install/setup.bash
```

## Usage

1. Park the robot on a rigid surface, motors disabled, and drive it. The
   recorder arms itself only after `gate_window` consecutive quiet samples
   and restarts the capture if the sensor moves again.
2. Record a window:

   ```bash
   ros2 launch imu_calib calibrate.launch.py \
       imu_topic:=/imu/data_raw frame_id:=imu_link sample_count:=2000
   ```

3. Confirm `imu_calibration.yaml` was written next to your working directory
   and that the log does not say `calibration rejected`.
4. Run the filter in front of the consumers:

   ```bash
   ros2 run imu_calib apply_calibration --ros-args \
       -p calibration_file:=imu_calibration.yaml
   ```

Re-run calibration after remounting the sensor or after a large temperature
swing. The output file holds `accel_bias`, `gyro_bias`, `accel_scale` and the
sample count; keep it with the robot's config, not in this repo.

## Launch files

`launch/calibrate.launch.py` starts the recorder with `imu_topic`,
`frame_id`, `sample_count` and `output_file` as launch arguments. The same
values can be loaded from `config/imu.yaml`.

## Layout

```
imu_calib/calibrator.py        bias and scale estimation, no rclpy
imu_calib/stationarity.py      stillness gate that arms and restarts capture
imu_calib/calibrate_node.py    recorder node, writes the YAML
imu_calib/apply_calibration.py filter node, applies the YAML
launch/calibrate.launch.py     launch arguments for the recorder
config/imu.yaml                example parameter file for both nodes
test/                          estimator tests
```

## Tests

```bash
colcon test --packages-select imu_calib
```

## TODO

- Fit per-axis scale instead of a single scalar once an axis alignment
  routine exists.
