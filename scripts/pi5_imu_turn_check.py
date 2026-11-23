"""Compare read-only IMU yaw integration with an operator-measured chassis turn."""
import argparse
import json
import math
from pathlib import Path
import time


START_RATE = math.radians(2)
SETTLE_SECONDS = 1.2


def integrate(samples):
    """Trapezoidal integration of timestamped gyro XYZ in rad/s."""
    totals = [0., 0., 0.]
    for (last, old), (stamp, new) in zip(samples, samples[1:]):
        dt = stamp - last
        if not 0 < dt <= .12:
            raise ValueError(f"IMU sample gap {dt:.3f}s invalidates turn")
        for i in range(3):
            totals[i] += (old[i] + new[i]) * dt / 2
    return tuple(math.degrees(value) for value in totals)


def main():
    import rclpy
    from sensor_msgs.msg import Imu

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected-degrees", required=True, type=float,
                        help="operator-measured turn; clockwise negative from above")
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.expected_degrees) or not 5 <= abs(args.expected_degrees) <= 360:
        parser.error("specify a physically measured turn of 5–360 degrees")
    if not math.isfinite(args.seconds) or not 10 <= args.seconds <= 300:
        parser.error("seconds must be 10–300")
    rclpy.init()
    node = rclpy.create_node("kenny_imu_turn_check")
    state = {"samples": [], "started": None, "last_motion": None, "fault": None,
             "finished": False}

    def receive(msg):
        now = time.monotonic()
        if msg.header.frame_id != "imu_link_unverified":
            state["fault"] = "unexpected IMU frame"
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = node.get_clock().now().nanoseconds / 1e9 - stamp
        if not 0 <= age < .3:
            state["fault"] = "stale IMU timestamp"
            return
        rates = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        if not all(math.isfinite(rate) for rate in rates):
            state["fault"] = "non-finite gyro reading"
            return
        if state["started"] is None:
            if abs(rates[2]) <= START_RATE:
                return
            state["started"] = now
            print("Turn detected; recording until Kenny is still for 1.2 seconds.", flush=True)
        state["samples"].append((stamp, rates))
        if abs(rates[2]) > START_RATE:
            state["last_motion"] = now
        if state["last_motion"] is not None and now - state["last_motion"] >= SETTLE_SECONDS:
            state["finished"] = True

    node.create_subscription(Imu, "/kenny/imu/unverified", receive, 10)
    print(f"READY: motors OFF. Rotate Kenny {args.expected_degrees:+.1f}° "
          "(clockwise negative viewed from above), then hold still.", flush=True)
    deadline = time.monotonic() + args.seconds
    try:
        while rclpy.ok() and time.monotonic() < deadline and not state["finished"] and not state["fault"]:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if state["fault"]:
        parser.exit(1, f"IMU turn check failed: {state['fault']}\n")
    if not state["finished"]:
        parser.exit(1, "IMU turn check timed out; no complete turn and settling recorded.\n")
    try:
        angles = integrate(state["samples"])
    except ValueError as exc:
        parser.exit(1, f"IMU turn check failed: {exc}\n")
    error = angles[2] - args.expected_degrees
    report = {"physical_turn_degrees": args.expected_degrees,
              "imu_integrated_xyz_degrees": [round(angle, 2) for angle in angles],
              "yaw_error_degrees": round(error, 2),
              "samples": len(state["samples"]),
              "duration_seconds": round(state["samples"][-1][0] - state["samples"][0][0], 2),
              "identity_verified": False, "fused_into_odometry": False}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    if abs(error) > 10:
        parser.exit(2, "IMU turn error exceeds 10°; do not fuse this calibration.\n")


if __name__ == "__main__":
    main()
