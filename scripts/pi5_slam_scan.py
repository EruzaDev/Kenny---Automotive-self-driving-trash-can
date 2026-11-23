"""Resample the YDLIDAR scan onto a fixed angular grid for SLAM Toolbox."""
import math


BEAM_COUNT = 360
ANGLE_MIN = -math.pi
ANGLE_INCREMENT = math.tau / BEAM_COUNT
ANGLE_MAX = ANGLE_MIN + (BEAM_COUNT - 1) * ANGLE_INCREMENT


def beam_indices(size, first, increment):
    """Return the nearest measured beam, or None where the scan has no coverage."""
    if size < 2 or not math.isfinite(first) or not math.isfinite(increment) or increment == 0:
        raise ValueError("invalid source angle grid")
    if abs(increment) * (size - 1) > math.tau + 0.05:
        raise ValueError("source angle grid covers more than one revolution")
    first = math.remainder(first, math.tau)
    indices = []
    for beam in range(BEAM_COUNT):
        target = ANGLE_MIN + beam * ANGLE_INCREMENT
        best = None
        closest = 0.5 + 1e-5
        for offset in (-math.tau, 0, math.tau):
            source = (target + offset - first) / increment
            index = math.floor(source + 0.5)
            error = abs(source - index)
            if 0 <= index < size and error <= closest:
                best, closest = index, error
        indices.append(best)
    return indices


def normalize_ranges(scan):
    if (not math.isfinite(scan.range_min) or not math.isfinite(scan.range_max)
            or not 0 <= scan.range_min < scan.range_max):
        raise ValueError("invalid source range limits")
    indices = beam_indices(len(scan.ranges), scan.angle_min, scan.angle_increment)
    ranges = []
    intensities = []
    have_intensity = len(scan.intensities) == len(scan.ranges)
    for index in indices:
        value = scan.ranges[index] if index is not None else math.inf
        valid = math.isfinite(value) and scan.range_min <= value <= scan.range_max
        ranges.append(value if valid else math.inf)
        if have_intensity:
            intensities.append(scan.intensities[index] if valid else 0.0)
    return ranges, intensities


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("kenny_slam_scan")
    publisher = node.create_publisher(LaserScan, "/scan_slam", 10)

    def receive(scan):
        try:
            ranges, intensities = normalize_ranges(scan)
        except ValueError as exc:
            node.get_logger().warning(f"Skipping malformed scan: {exc}", throttle_duration_sec=2.0)
            return
        if not any(math.isfinite(value) for value in ranges):
            return
        normalized = LaserScan(
            header=scan.header,
            angle_min=ANGLE_MIN, angle_max=ANGLE_MAX, angle_increment=ANGLE_INCREMENT,
            scan_time=scan.scan_time, range_min=scan.range_min, range_max=scan.range_max,
            ranges=ranges, intensities=intensities,
        )
        # This copy is for 2D SLAM, which uses the original header timestamp.
        # Bin selection does not provide known acquisition times for each new ray.
        publisher.publish(normalized)

    node.create_subscription(LaserScan, "/scan", receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
