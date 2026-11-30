"""Read-only provisional MPU-family ROS IMU feed; never commands motors.

This publishes in the sensor's raw frame, not base_link. Both standard 0x68
and observed 0x74 WHO_AM_I values are accepted with matching calibration.
Do not fuse this topic until chip, mounting transform, axes and scale are verified.
"""
import argparse
import json
import math
from pathlib import Path
import struct
import time

try:
    from .pi5_imu_check import I2cReader, ACCEL_LSB_PER_G, GYRO_LSB_PER_DPS
except ImportError:
    from pi5_imu_check import I2cReader, ACCEL_LSB_PER_G, GYRO_LSB_PER_DPS


ACCEPTED_IDENTITIES = (0x68, 0x74)


def validated_yaw_turns(paths):
    if len(paths) != 2:
        raise ValueError("both measured clockwise and counterclockwise turn checks required")
    for path, expected in zip(paths, (-90, 90)):
        report = json.loads(Path(path).read_text())
        actual = report["imu_integrated_xyz_degrees"]
        if (report["physical_turn_degrees"] != expected or
                len(actual) != 3 or not all(math.isfinite(v) for v in actual) or
                abs(actual[2] - expected) > 5 or
                max(abs(actual[0]), abs(actual[1])) > 5 or
                report["samples"] < 100 or report["duration_seconds"] < 2):
            raise ValueError(f"measured yaw-axis turn check not accepted: {path}")


def convert(raw, gyro_config, accel_config, gyro_bias):
    if gyro_config & 0xe0 or accel_config & 0xe0:
        raise ValueError("unexpected IMU range configuration")
    accel_scale = 9.80665 / ACCEL_LSB_PER_G[(accel_config >> 3) & 3]
    gyro_scale = math.pi / 180 / GYRO_LSB_PER_DPS[(gyro_config >> 3) & 3]
    return (tuple(v * accel_scale for v in raw[:3]),
            tuple(v * gyro_scale - math.radians(bias) for v, bias in zip(raw[4:], gyro_bias)))


def load_calibration(path, reader, expected_id=None):
    data = json.loads(Path(path).read_text())
    identity = reader.read(0x75, 1)[0]
    if (identity not in ACCEPTED_IDENTITIES or
            (expected_id is not None and identity != expected_id) or
            identity != data.get("who_am_i") or
            not data.get("stationary_check_passed") or
            data.get("address") != "0x68"):
        raise ValueError("IMU identity or stationary calibration does not match current hardware")
    for register, name in ((0x1b, "gyro_config"), (0x1c, "accel_config")):
        if reader.read(register, 1)[0] != data[name]:
            raise ValueError(f"{name} changed since stationary calibration")
    bias = data["gyro_bias_dps_provisional"]
    if len(bias) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in bias):
        raise ValueError("invalid gyro bias calibration")
    return data, bias


def main():
    import rclpy
    from sensor_msgs.msg import Imu

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/kenny-imu")
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--accept-id", type=lambda s: int(s, 0), choices=ACCEPTED_IDENTITIES,
                        help="optional extra identity check (0x68 or 0x74); calibration must always match")
    parser.add_argument("--yaw-checks", nargs=2, type=Path, metavar=("CLOCKWISE", "COUNTERCLOCKWISE"),
                        help="publish a second yaw-only ROS topic after both measured 90-degree checks")
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 3600:
        parser.error("seconds must be positive and no more than one hour")
    try:
        if args.yaw_checks:
            validated_yaw_turns(args.yaw_checks)
        with I2cReader(args.device, 0x68) as reader:
            data, bias = load_calibration(args.calibration, reader, args.accept_id)
            rclpy.init()
            node = rclpy.create_node("kenny_imu_unverified")
            pub = node.create_publisher(Imu, "/kenny/imu/unverified", 10)
            yaw_pub = node.create_publisher(Imu, "/kenny/imu/yaw_rate_candidate", 10) if args.yaw_checks else None
            node.get_logger().warning(
                f"Raw sensor-frame IMU only (WHO_AM_I={data['who_am_i']:#x}); "
                "chip identity not established; yaw-only candidate requires verified turn reports")
            deadline = time.monotonic() + args.seconds
            count = 0
            consecutive_io_errors = 0
            try:
                while rclpy.ok() and time.monotonic() < deadline:
                    start = time.monotonic()
                    try:
                        raw = struct.unpack(">hhhhhhh", reader.read(0x3b, 14))
                    except OSError as exc:
                        consecutive_io_errors += 1
                        if consecutive_io_errors == 1 or consecutive_io_errors % 10 == 0:
                            node.get_logger().warning(
                                f"Transient IMU I2C read error ({consecutive_io_errors}/25): {exc}")
                        if consecutive_io_errors >= 25:
                            raise
                        time.sleep(0.04)
                        continue
                    consecutive_io_errors = 0
                    accel, gyro = convert(raw, data["gyro_config"], data["accel_config"], bias)
                    msg = Imu()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    msg.header.frame_id = "imu_link_unverified"
                    msg.orientation_covariance[0] = -1.0  # No orientation estimate.
                    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
                    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
                    # Conservative provisional variance. Not an EKF tuning.
                    msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = (
                        msg.angular_velocity_covariance[8]) = math.radians(2)**2
                    msg.linear_acceleration_covariance[0] = msg.linear_acceleration_covariance[4] = (
                        msg.linear_acceleration_covariance[8]) = .5**2
                    pub.publish(msg)
                    if yaw_pub:
                        # A yaw rate about vertical is independent of where the
                        # sensor sits on a rigid level chassis. The two measured
                        # turns validated this z sign/scale, not x/y axes.
                        yaw = Imu()
                        yaw.header = msg.header
                        yaw.header.frame_id = "base_link"
                        yaw.orientation_covariance[0] = -1.0
                        yaw.angular_velocity.z = gyro[2]
                        yaw.angular_velocity_covariance[0] = yaw.angular_velocity_covariance[4] = 1e6
                        yaw.angular_velocity_covariance[8] = math.radians(2)**2
                        yaw.linear_acceleration_covariance[0] = -1.0
                        yaw_pub.publish(yaw)
                    count += 1
                    time.sleep(max(0, start + .02 - time.monotonic()))
            finally:
                print(f"Provisional IMU samples published: {count}", flush=True)
                node.destroy_node()
                rclpy.try_shutdown()
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        parser.exit(1, f"IMU ROS publisher stopped: {exc}\n")


if __name__ == "__main__":
    main()
