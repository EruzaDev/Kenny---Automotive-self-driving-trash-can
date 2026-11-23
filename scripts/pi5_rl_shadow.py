"""SHADOW-MODE RL policy on the real robot. Never commands motors.

Builds the trained policy's kenny-geometric-v3 observation from live ROS data
and publishes what the policy *would* do, for comparison with what the robot
actually does under manual / Nav2 control:

  /kenny/shadow/policy_cmd  geometry_msgs/TwistStamped  suggested (v, omega)
  /kenny/shadow/status      std_msgs/String (JSON)      inputs, health, action

Inputs: /scan, depth image + camera_info, /odom, Nav2 /plan and /goal_pose,
TF <route frame> -> base_link, and optional pose covariance (e.g. /amcl_pose).
Missing or stale inputs are encoded as invalid / "lost", exactly as in sim.

Output topics are fixed and contain no "cmd_vel"; there is no option to
remap them onto the drive path. Run inside the ROS container:

  bash scripts/pi5_ros2_container.bash python3 scripts/pi5_rl_shadow.py \
      --model releases/dynamic-v3-seed2/model/best.zip --log artifacts/pi5/shadow.jsonl

Known gaps: no cliff sensors (downward_valid=0), LiDAR x/y offset not applied,
no marker localization. See docs/RL_SHADOW_MODE.md.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from kenny_rl.config import RobotConfig  # noqa: E402
from kenny_rl.shadow import (NumpyPolicy, ObservationBuilder, depth_columns,  # noqa: E402
                             lidar_bins, route_lookahead)

OUTPUT_CMD = "/kenny/shadow/policy_cmd"
OUTPUT_STATUS = "/kenny/shadow/status"
assert "cmd_vel" not in OUTPUT_CMD and "cmd_vel" not in OUTPUT_STATUS

LIDAR_STALE = 0.5
DEPTH_STALE = 0.5
ODOM_STALE = 0.3
POSE_STALE = 2.0
LOST_UNCERTAINTY = 0.5


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def depth_metres(msg):
    if msg.encoding in ("16UC1", "mono16"):
        raw = np.frombuffer(msg.data, dtype=np.uint16)
        scale = 0.001
    elif msg.encoding == "32FC1":
        raw = np.frombuffer(msg.data, dtype=np.float32)
        scale = 1.0
    else:
        raise ValueError(f"unsupported depth encoding {msg.encoding}")
    if msg.is_bigendian != (sys.byteorder == "big"):
        raw = raw.byteswap()
    per_row = msg.step // raw.itemsize
    return raw.reshape(msg.height, per_row)[:, :msg.width].astype(np.float32)*scale


def load_model_settings(model_path):
    """Robot geometry and world size the policy was trained with."""
    folder = Path(model_path).parent
    contract = json.loads((folder/"contract.json").read_text())
    robot = RobotConfig(**contract["robot"])
    env = {}
    if (folder/"config.json").exists():
        env = json.loads((folder/"config.json").read_text()).get("environment", {})
    size = env.get("world_size", 12.0)
    world = (env.get("world_width") or size, env.get("world_height") or size)
    return robot, world, contract


class Shadow:
    def __init__(self, node, args):
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
        from nav_msgs.msg import Odometry, Path as NavPath
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        from std_msgs.msg import String
        import tf2_ros

        self.node, self.args = node, args
        self.robot, world, contract = load_model_settings(args.model)
        self.policy = NumpyPolicy.load(args.model)
        self.builder = ObservationBuilder(self.robot, contract["history"], world, contract["dt"])
        self.TwistStamped, self.String = TwistStamped, String
        self.scan = self.depth = self.info = self.odom = self.plan = self.goal = None
        self.stamp = {}
        self.uncertainty, self.last_pose_fix = None, None
        self.log = open(args.log, "a", buffering=1) if args.log else None

        node.create_subscription(LaserScan, "/scan", self._keep("scan"), qos_profile_sensor_data)
        node.create_subscription(Image, args.depth_topic, self._keep("depth"), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, args.depth_info_topic, self._keep("info"), qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self._keep("odom"), 10)
        node.create_subscription(NavPath, "/plan", self._keep("plan"), 10)
        node.create_subscription(PoseStamped, "/goal_pose", self._keep("goal"), 10)
        node.create_subscription(PoseWithCovarianceStamped, args.pose_topic, self._pose, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node)
        self.cmd_pub = node.create_publisher(TwistStamped, OUTPUT_CMD, 10)
        self.status_pub = node.create_publisher(String, OUTPUT_STATUS, 10)
        node.create_timer(contract["dt"], self.tick)
        node.get_logger().info(f"SHADOW MODE: policy suggestions on {OUTPUT_CMD}; no motor commands.")

    def _keep(self, name):
        def callback(msg):
            setattr(self, name, msg)
            self.stamp[name] = time.monotonic()
        return callback

    def _pose(self, msg):
        c = msg.pose.covariance
        self.uncertainty = math.sqrt(max(c[0], c[7], 0.))
        self.last_pose_fix = time.monotonic()

    def _fresh(self, name, limit, now):
        return name in self.stamp and now - self.stamp[name] <= limit

    def _robot_pose(self, frame):
        from rclpy.time import Time
        try:
            t = self.tf_buffer.lookup_transform(frame, "base_link", Time())
        except Exception:
            return None
        tr, q = t.transform.translation, t.transform.rotation
        return np.array([tr.x, tr.y, yaw_of(q)])

    def tick(self):
        now = time.monotonic()
        r, flags = self.robot, []
        # LiDAR: stale or absent -> whole scan invalid (sim outage convention).
        if self._fresh("scan", LIDAR_STALE, now):
            s = self.scan
            lidar = lidar_bins(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                               r, yaw_offset=self.args.laser_yaw)
            lidar_age = now - self.stamp["scan"]
        else:
            lidar, lidar_age = (np.full(72, r.lidar_range), np.zeros(72, bool)), 1.
            flags.append("lidar_stale")
        if self._fresh("depth", DEPTH_STALE, now) and self.info is not None:
            k = self.info.k
            try:
                dr, dv, fr, fv = depth_columns(depth_metres(self.depth), k[0], k[4], k[2], k[5], r)
            except ValueError as exc:
                flags.append(str(exc))
                dr, dv, fr, fv = np.full(36, r.camera_range), np.zeros(36, bool), np.full(12, r.camera_range), np.zeros(12, bool)
        else:
            dr, dv, fr, fv = np.full(36, r.camera_range), np.zeros(36, bool), np.full(12, r.camera_range), np.zeros(12, bool)
            flags.append("depth_stale")
        velocity = np.zeros(2)
        if self._fresh("odom", ODOM_STALE, now):
            tw = self.odom.twist.twist
            velocity = np.array([tw.linear.x, tw.angular.z])
        else:
            flags.append("odom_stale")
        route_points, route_valid, goal_local = np.zeros((3, 2)), np.zeros(3), np.zeros(2)
        frame = ((self.plan.header.frame_id if self.plan is not None else "") or
                 (self.goal.header.frame_id if self.goal is not None else "") or "map")
        pose = self._robot_pose(frame)
        if pose is None:
            flags.append(f"no_tf_{frame}_to_base_link")
        else:
            if self.plan is not None and self.plan.poses:
                route = [(p.pose.position.x, p.pose.position.y) for p in self.plan.poses]
                route_points, route_valid = route_lookahead(route, pose)
            else:
                flags.append("no_plan")
            if self.goal is not None:
                g = np.array([self.goal.pose.position.x, self.goal.pose.position.y]) - pose[:2]
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                goal_local = np.array([c*g[0] + s_*g[1], -s_*g[0] + c*g[1]])
            else:
                flags.append("no_goal")
        if self.uncertainty is not None and now - self.last_pose_fix <= POSE_STALE and pose is not None:
            uncertainty, fix_age = self.uncertainty, now - self.last_pose_fix
        else:
            uncertainty, fix_age = LOST_UNCERTAINTY, 30.
            flags.append("localization_lost")
        obs_frame = self.builder.frame(
            lidar=lidar, depth=(dr, dv), floor=(fr, fv), measured_velocity=velocity,
            route_points=route_points, route_valid=route_valid, goal_local=goal_local,
            executed=self.builder.executed_from_velocity(velocity), uncertainty=uncertainty,
            marker_age_s=fix_age, lidar_age_s=min(lidar_age, 1.))
        action = self.policy.predict(self.builder.push(obs_frame))
        self.builder.requested = action.astype(float)
        v, w = self.builder.to_velocity(action)
        flags.append("no_cliff_sensors")  # always: downward_valid is 0

        msg = self.TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.cmd_pub.publish(msg)
        status = {"t": time.time(), "action": [float(a) for a in action], "policy_v": v, "policy_w": w,
                  "actual_v": float(velocity[0]), "actual_w": float(velocity[1]),
                  "lidar_valid": int(lidar[1].sum()), "lidar_min": float(np.min(lidar[0])),
                  "depth_valid": int(dv.sum()), "depth_min": float(np.min(dr)),
                  "floor_valid": int(fv.sum()), "floor_drop_min": float(np.min(fr)),
                  "route_valid": int(route_valid.sum()), "goal_local": goal_local.tolist(),
                  "uncertainty": float(uncertainty), "flags": flags}
        self.status_pub.publish(self.String(data=json.dumps(status)))
        if self.log:
            self.log.write(json.dumps(status) + "\n")

    def close(self):
        if self.log:
            self.log.close()
            self.log = None


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default="releases/dynamic-v3-seed2/model/best.zip")
    p.add_argument("--depth-topic", default="/camera/depth/image_raw")
    p.add_argument("--depth-info-topic", default="/camera/depth/camera_info")
    p.add_argument("--pose-topic", default="/amcl_pose",
                   help="PoseWithCovarianceStamped localization source (health only)")
    p.add_argument("--laser-yaw", type=float, default=0.0,
                   help="Measured LiDAR yaw relative to base_link, radians")
    p.add_argument("--log", help="Append one JSON line per tick")
    args = p.parse_args(argv)
    import rclpy
    rclpy.init()
    node = rclpy.create_node("kenny_rl_shadow")
    shadow = Shadow(node, args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        shadow.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
