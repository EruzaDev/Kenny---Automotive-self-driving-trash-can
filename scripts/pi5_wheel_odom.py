"""Commissioning odometry for two KENNY_SIDE_V3 boards. Never commands motors."""
import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import time

if __package__:
    from .test_wheel_odometer import DifferentialDriveOdometry
else:
    from test_wheel_odometer import DifferentialDriveOdometry


@dataclass(frozen=True)
class Status:
    uptime: int
    armed: int
    sequence: int
    c0: int
    c1: int
    errors0: int
    errors1: int
    pwm0: int
    pwm1: int


def parse_status(line):
    fields = line.split()
    if len(fields) != 10 or fields[0] != "S":
        return None
    try:
        result = Status(*(int(field) for field in fields[1:]))
    except ValueError:
        return None
    return result if result.uptime >= 0 and result.armed in (0, 1) else None


class StatusTimeout(RuntimeError):
    """No complete matching serial reply before the caller's deadline."""


def poll(link, *, identify=False, deadline=None):
    # The only two bytestrings ever written to a controller by this program.
    command = b"HELLO\n" if identify else b"STATUS\n"
    if deadline is None:
        deadline = time.monotonic() + 0.25
    if time.monotonic() >= deadline:
        raise StatusTimeout(f"{link.port}: serial transaction deadline expired")
    link.write(command)
    pending = bytearray()
    while time.monotonic() < deadline:
        # A USB scheduling delay may split one line across read timeouts.
        # Only parse a complete line, never a truncated status/firmware reply.
        pending.extend(link.read_until(size=256))
        if len(pending) > 512:
            raise RuntimeError(f"{link.port}: oversized serial reply")
        if not pending.endswith(b"\n"):
            continue
        line = pending.decode("ascii", errors="replace").strip()
        pending.clear()
        result = (line if line.startswith("KENNY_SIDE_V3 115200 ") else None) if identify else parse_status(line)
        if result is not None:
            return result
    raise StatusTimeout(f"{link.port}: no valid {command.decode().strip()} reply")


def identify_board(link):
    # Opening some USB adapters resets the board. Retry only the startup
    # handshake; a telemetry failure after startup must still stop odometry.
    deadline = time.monotonic() + 2.0
    while True:
        try:
            return poll(link, identify=True)
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise


def checked_ticks(current, previous, signs, counts_per_rev, *, dashboard=False, max_error_delta=0):
    if not dashboard and (current.armed or current.pwm0 or current.pwm1):
        raise RuntimeError("wheel board armed or reporting nonzero PWM; commissioning stopped")
    if previous is not None:
        elapsed_ms = current.uptime - previous.uptime
        if not 0 < elapsed_ms <= 500:
            raise RuntimeError("wheel board reset or status is stale; odometry stopped")
        d0, d1 = current.errors0 - previous.errors0, current.errors1 - previous.errors1
        if d0 < 0 or d1 < 0 or d0 > max_error_delta or d1 > max_error_delta:
            raise RuntimeError("encoder error counter changed; odometry stopped")
        limit = counts_per_rev * 6 * elapsed_ms / 1000 + 4  # Reject jumps, not a speed controller.
        if max(abs(current.c0 - previous.c0), abs(current.c1 - previous.c1)) > limit:
            raise RuntimeError("implausible encoder jump; odometry stopped")
    return (current.c0 * signs[0] + current.c1 * signs[1]) / 2


def serial_pairs(links):
    # Only the read-only mapping node uses this loop. Never publish one
    # wheel paired with stale data from the other, and never reopen/reset a
    # controller mid-map. The drive bridge still uses strict deadlines.
    last_good = time.monotonic()
    retrying = False
    while True:
        start = time.monotonic()
        try:
            status = tuple(poll(link, deadline=start + .09) for link in links)
        except StatusTimeout as exc:
            if time.monotonic() - last_good >= .40:
                raise RuntimeError(f"{exc}; no fresh synchronized odometry for 400 ms") from exc
            if not retrying:
                print(f"Read-only odometry: {exc}; skipping pair and retrying", flush=True)
            retrying = True
            continue
        now = time.monotonic()
        if now - start > .15 or now - last_good > .45:
            raise RuntimeError("wheel status arrived too late; odometry stopped")
        last_good = now
        retrying = False
        yield (start + now) / 2, status
        time.sleep(max(0.0, 0.05 - (time.monotonic() - start)))


def dashboard_pair(payload, ports, now, previous):
    try:
        rows = json.loads(payload)
        if len(rows) != 2:
            return None
        by_port = {}
        for port, stamp, raw in rows:
            if type(stamp) not in (float, int) or not 0 <= now - stamp <= 0.35:
                return None
            status = parse_status(raw)
            if status is None:
                return None
            by_port[port] = stamp, status
        left, right = (by_port[port] for port in ports)
    except (AttributeError, KeyError, TypeError, ValueError):
        return None
    stamps = left[0], right[0]
    if abs(stamps[0] - stamps[1]) > 0.10 or any(a <= b for a, b in zip(stamps, previous)):
        return None
    return stamps, (left[1], right[1])


def dashboard_pairs(path, ports):
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
        receiver.bind(str(path))
        try:
            path.chmod(0o600)
            receiver.settimeout(0.10)
            last = (0, 0)
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                try:
                    payload = receiver.recv(2048)
                except TimeoutError:
                    continue
                pair = dashboard_pair(payload, ports, time.monotonic(), last)
                if pair is not None:
                    last, status = pair
                    deadline = time.monotonic() + 0.45
                    yield sum(last) / 2, status
            raise RuntimeError("no fresh synchronized dashboard encoder data; odometry stopped")
        finally:
            path.unlink(missing_ok=True)


def ros_odometry(args, links=None, dashboard_socket=None):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from tf2_ros import TransformBroadcaster

    integrator = DifferentialDriveOdometry(args.wheel_radius, args.track_width, args.counts_per_rev)
    previous = (None, None)
    last_pair = None
    dashboard = dashboard_socket is not None
    pairs = dashboard_pairs(dashboard_socket, args.ports) if dashboard else serial_pairs(links)
    rclpy.init(args=[])
    node = rclpy.create_node("kenny_wheel_odom")
    publisher = node.create_publisher(Odometry, "/odom", 10)
    broadcaster = TransformBroadcaster(node)
    try:
        while rclpy.ok():
            sampled_at, status = next(pairs)
            if last_pair is not None and not 0 < sampled_at - last_pair <= 0.5:
                raise RuntimeError("wheel status arrived too late; odometry stopped")
            left = checked_ticks(status[0], previous[0], args.left_signs, args.counts_per_rev, dashboard=dashboard)
            right = checked_ticks(status[1], previous[1], args.right_signs, args.counts_per_rev, dashboard=dashboard)
            pose = integrator.update_from_ticks(left, right, sampled_at)
            previous, last_pair = status, sampled_at

            msg = Odometry()
            age = max(0.0, time.monotonic() - sampled_at)
            msg.header.stamp = (node.get_clock().now() - Duration(seconds=age)).to_msg()
            msg.header.frame_id = "odom"
            msg.child_frame_id = "base_link"
            msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x_m, pose.y_m
            orientation = msg.pose.pose.orientation
            orientation.z = math.sin(pose.theta_rad / 2)
            orientation.w = math.cos(pose.theta_rad / 2)
            msg.twist.twist.linear.x = pose.linear_mps
            msg.twist.twist.angular.z = pose.angular_rps
            # Provisional only: do not use for calibrated sensor fusion.
            for i, uncertainty in enumerate((0.1, 0.1, 1e3, 1e3, 1e3, 0.2)):
                msg.pose.covariance[7 * i] = uncertainty
                msg.twist.covariance[7 * i] = uncertainty

            tf = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
            tf.transform.translation.x, tf.transform.translation.y = pose.x_m, pose.y_m
            tf.transform.rotation = orientation
            publisher.publish(msg)
            broadcaster.sendTransform(tf)
    finally:
        pairs.close()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ports", nargs=2, metavar="PORT", help="Verified board paths in left/right order for ROS")
    parser.add_argument("--probe", action="store_true", help="Print firmware and encoder status; do not start ROS")
    parser.add_argument("--dashboard-socket", type=Path,
                        help="receive dashboard telemetry instead of opening serial ports")
    parser.add_argument("--wheel-radius", type=float, help="Measured loaded wheel radius in meters")
    parser.add_argument("--track-width", type=float, help="Measured effective left/right track in meters")
    parser.add_argument("--counts-per-rev", type=float, help="Verified encoder counts per wheel revolution")
    for side in ("left", "right"):
        parser.add_argument(f"--{side}-signs", nargs=2, type=int, choices=(-1, 1),
                            metavar=("C0", "C1"), help="Signs that make forward wheel rotation positive")
    args = parser.parse_args()
    if args.probe and args.dashboard_socket:
        parser.error("--probe cannot be used with --dashboard-socket")
    if not args.probe:
        for value in (args.wheel_radius, args.track_width, args.counts_per_rev):
            if value is None or not math.isfinite(value) or value <= 0:
                parser.error("provide a positive measured wheel radius, track width and counts per rev")
        if args.left_signs is None or args.right_signs is None:
            parser.error("provide both verified encoder signs for each board")
        if args.dashboard_socket and (len(set(args.ports)) != 2 or
                any(Path(port).parent != Path("/dev/serial/by-path") for port in args.ports)):
            parser.error("dashboard mode requires the two by-path names in left/right order")
        if not args.dashboard_socket and args.ports != ["/dev/kenny-wheel-left", "/dev/kenny-wheel-right"]:
            parser.error("ROS mode requires the container wrapper's --wheel-odom flag")
    try:
        if args.dashboard_socket:
            ros_odometry(args, dashboard_socket=args.dashboard_socket)
            return
        ports = [Path(port).resolve(strict=True) for port in args.ports]
        if any(not port.is_char_device() for port in ports) or ports[0].samefile(ports[1]):
            raise RuntimeError("specify two different wheel serial devices")
        with ExitStack() as stack:
            links = []
            for port in ports:
                link = serial.Serial(baudrate=115200, timeout=0.04, write_timeout=0.1, exclusive=True)
                link.port = str(port)
                link.dtr = link.rts = False
                links.append(stack.enter_context(link))
            for original, link in zip(args.ports, links):
                firmware = identify_board(link)
                status = poll(link)
                checked_ticks(status, None, (1, 1), args.counts_per_rev)
                print(f"{original}: {firmware}; {status}", flush=True)
            if not args.probe:
                ros_odometry(args, links)
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"Wheel odometry: {exc}\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
