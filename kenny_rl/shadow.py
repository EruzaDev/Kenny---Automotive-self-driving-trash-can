"""Real-sensor observation adapter and torch-free policy for SHADOW MODE only.

Builds the exact ``kenny-geometric-v3`` frame (see ``env.FEATURES`` and
``KennyEnv._frame``) from real LiDAR, depth, odometry and route data, and runs
the trained SB3 actor with NumPy. Nothing here commands motors: the ROS node
``scripts/pi5_rl_shadow.py`` only publishes the policy's *suggested* velocity
on a ``/kenny/shadow/*`` topic for side-by-side comparison.

Known, deliberate gaps (documented in the node and docs):
- No downward cliff sensors exist, so ``downward_valid`` is always 0. The sim
  guard treats that as a full stop; the real robot has no cliff protection.
- LiDAR x/y mount offset is ignored (only yaw is applied) until measured.
- Marker localization does not exist on the Pi; health comes from the pose
  covariance of whatever localizer is running, or reports "lost".
"""
from collections import deque
import io
import json
import math
import pickle
import zipfile
from pathlib import Path

import numpy as np

from .config import RobotConfig

# Copied from env.py so this module imports without gymnasium (the ROS
# container has only NumPy). tests/test_shadow.py asserts they stay identical.
FEATURES = [("lidar_range", 72), ("lidar_valid", 72),
            ("depth_range", 36), ("depth_valid", 36),
            ("floor_drop_range", 12), ("floor_valid", 12),
            ("downward_hazard", 3), ("downward_valid", 3),
            ("route_points_xy", 6), ("route_valid", 3),
            ("goal_relative_xy", 2), ("measured_velocity", 2),
            ("previous_requested_action", 2), ("previous_executed_action", 2),
            ("localization_health", 3), ("sensor_age_and_guard", 3)]
FRAME_SIZE = sum(n for _, n in FEATURES)
SCHEMA_VERSION = "kenny-geometric-v3"
ROUTE_LOOKAHEAD_DISTANCES = np.array([.5, 1., 2.])

LIDAR_BINS = 72
DEPTH_BINS = 36
FLOOR_BINS = 12
# Points within this height of the floor plane are treated as floor, not
# obstacles; points this far below it are a drop (stair/edge). Provisional.
FLOOR_BAND = 0.05
DROP_DEPTH = 0.06
MIN_COLUMN_VALID_FRACTION = 0.3


def _feature_slices():
    out, start = {}, 0
    for name, size in FEATURES:
        out[name] = slice(start, start + size)
        start += size
    return out


SLICES = _feature_slices()


# --------------------------------------------------------------------------
# Sensor conversion
# --------------------------------------------------------------------------

def lidar_bins(ranges, angle_min, angle_increment, range_min, range_max,
               robot=None, yaw_offset=0.0):
    """LaserScan -> 72 sim-style bins (centres at -pi + k*5 deg, base frame).

    Each bin takes the closest valid return within +/-2.5 deg. ``+inf`` means
    "no return within range" (free, valid). 0, NaN, -inf and out-of-limits
    readings are invalid. Invalid bins carry the max-range placeholder with
    validity 0, exactly like the simulator; never "observed free".
    """
    robot = robot or RobotConfig()
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment*np.arange(len(r)) + yaw_offset
    index = np.floor((np.mod(angles + math.pi + math.pi/LIDAR_BINS, 2*math.pi)) /
                     (2*math.pi/LIDAR_BINS)).astype(int) % LIDAR_BINS
    finite = np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= range_max)
    free = np.isposinf(r)
    out = np.full(LIDAR_BINS, robot.lidar_range)
    valid = np.zeros(LIDAR_BINS, dtype=bool)
    np.minimum.at(out, index[finite], np.clip(r[finite], .02, robot.lidar_range))
    valid[index[finite]] = True
    valid[index[free]] = True
    return out, valid


def depth_columns(depth_m, fx, fy, cx, cy, robot=None, stride=4):
    """Depth image (metres, 0/NaN invalid) -> obstacle and floor-drop columns.

    Pixels are projected with the robot's configured camera height and pitch
    into the base frame. Obstacles: points above the floor band and below
    robot height + 5 cm. Drops: points clearly below the floor plane.
    Returns (depth_range, depth_valid, floor_range, floor_valid) in the sim's
    36- and 12-bin azimuth layouts across the configured horizontal FOV.
    """
    robot = robot or RobotConfig()
    if not (math.isfinite(fx) and math.isfinite(fy) and fx > 0 and fy > 0):
        raise ValueError("camera intrinsics fx and fy must be finite and positive")
    d = np.asarray(depth_m, dtype=float)[::stride, ::stride]
    if d.ndim != 2 or d.size == 0:
        raise ValueError("depth image must be a non-empty 2D array")
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u = u*stride
    v = v*stride
    ok = np.isfinite(d) & (d > 0)
    p = math.radians(robot.camera_pitch_deg)

    def to_body(depth):
        # Optical frame (x right, y down, z forward) -> pitched body (fwd, left, up).
        fwd, left, up = depth, -(u - cx)*depth/fx, -(v - cy)*depth/fy
        return fwd*math.cos(p) - up*math.sin(p), left, fwd*math.sin(p) + up*math.cos(p)

    fwd, left, up = to_body(np.where(ok, d, 0.))
    z = robot.camera_height + up
    horizontal = np.hypot(fwd, left)
    # Column assignment uses the pixel's ray direction, so invalid pixels
    # still count toward the column's total.
    ray_fwd, ray_left, _ = to_body(np.ones_like(d))
    azimuth = np.arctan2(ray_left, ray_fwd)
    half = math.radians(robot.camera_hfov_deg/2)

    def columns(bins, mask_hit):
        # Sim bin centres are linspace(-half, half, bins).
        step = (2*half)/(bins - 1)
        col = np.floor((azimuth + half + step/2)/step).astype(int)
        inside = (col >= 0) & (col < bins)
        total = np.bincount(col[inside], minlength=bins)
        seen = np.bincount(col[inside & ok], minlength=bins)
        rng = np.full(bins, robot.camera_range)
        hit = inside & ok & mask_hit
        if np.any(hit):
            np.minimum.at(rng, col[hit], np.clip(horizontal[hit], 0., robot.camera_range))
        valid = (total > 0) & (seen >= MIN_COLUMN_VALID_FRACTION*total)
        return np.where(valid, rng, robot.camera_range), valid

    obstacle = (z > FLOOR_BAND) & (z < robot.height + .05) & (horizontal >= robot.camera_min_range)
    depth_range, depth_valid = columns(DEPTH_BINS, obstacle)
    drop = z < -DROP_DEPTH
    floor_range, floor_valid = columns(FLOOR_BINS, drop)
    return depth_range, depth_valid, floor_range, floor_valid


def route_lookahead(route_xy, pose):
    """Sample a world-frame route at 0.5/1/2 m arc length, in the base frame.

    Mirrors ``KennyEnv._lookahead``. ``pose`` is (x, y, yaw) in the route frame.
    """
    route = np.asarray(route_xy, dtype=float).reshape(-1, 2)
    if not len(route):
        return np.zeros((3, 2)), np.zeros(3)
    xy, theta = np.asarray(pose[:2], dtype=float), float(pose[2])

    def local(points):
        rot = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
        return (np.asarray(points) - xy) @ rot

    if len(route) == 1:
        return local(np.repeat(route, 3, axis=0)), np.ones(3)
    starts, segments = route[:-1], np.diff(route, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    ok = lengths > 1e-9
    t = np.zeros(len(segments))
    t[ok] = np.clip(np.sum((xy - starts[ok])*segments[ok], axis=1)/np.square(lengths[ok]), 0., 1.)
    projections = starts + t[:, None]*segments
    i = int(np.argmin(np.linalg.norm(projections - xy, axis=1)))
    forward = np.vstack((projections[i], route[i+1:]))
    fl = np.linalg.norm(np.diff(forward, axis=0), axis=1)
    cumulative = np.concatenate(([0.], np.cumsum(fl)))
    points = []
    for distance in ROUTE_LOOKAHEAD_DISTANCES:
        distance = min(distance, cumulative[-1])
        if distance >= cumulative[-1] - 1e-9:
            points.append(forward[-1])
            continue
        k = int(np.searchsorted(cumulative, distance, side="right") - 1)
        if fl[k] <= 1e-9:
            points.append(forward[k+1])
            continue
        f = (distance - cumulative[k])/fl[k]
        points.append(forward[k] + f*(forward[k+1] - forward[k]))
    return local(np.asarray(points)), np.ones(3)


# --------------------------------------------------------------------------
# Frame assembly
# --------------------------------------------------------------------------

class ObservationBuilder:
    """Assemble v3 frames and the 4-frame history from real measurements."""

    def __init__(self, robot=None, history=4, world_size=(12.0, 12.0), dt=0.1):
        self.robot = robot or RobotConfig()
        self.history = deque(maxlen=history)
        self.world_size = np.asarray(world_size, dtype=float)
        self.dt = dt
        self.requested = np.array([-1., 0.])

    def frame(self, *, lidar, depth, floor, measured_velocity, route_points, route_valid,
              goal_local, executed, uncertainty, marker_age_s, lidar_age_s, intervened=False):
        r = self.robot
        values = [lidar[0]/r.lidar_range, lidar[1],
                  depth[0]/r.camera_range, depth[1],
                  floor[0]/r.camera_range, floor[1],
                  np.zeros(3), np.zeros(3),  # no downward cliff sensors fitted
                  np.asarray(route_points).ravel()/3., route_valid,
                  np.asarray(goal_local)/self.world_size,
                  np.asarray(measured_velocity)/np.array([r.max_speed, r.max_turn_rate]),
                  self.requested, executed,
                  [uncertainty/.5, min(marker_age_s/30., 1.), float(uncertainty < .35)],
                  [lidar_age_s, 0., float(intervened)]]
        frame = np.clip(np.concatenate([np.asarray(v, dtype=float).ravel() for v in values]),
                        -1, 1).astype(np.float32)
        if frame.shape != (FRAME_SIZE,):
            raise AssertionError(f"frame has {frame.size} features, expected {FRAME_SIZE}")
        return frame

    def push(self, frame):
        if not self.history:
            for _ in range(self.history.maxlen):
                self.history.append(frame.copy())  # same as env.reset()
        else:
            self.history.append(frame)
        return np.concatenate(self.history).astype(np.float32)

    def executed_from_velocity(self, velocity):
        """Map a (v, omega) actually commanded/measured to action units."""
        r = self.robot
        return np.clip([2*velocity[0]/r.max_speed - 1, velocity[1]/r.max_turn_rate], -1, 1)

    def to_velocity(self, action):
        r = self.robot
        a = np.clip(np.asarray(action, dtype=float), -1, 1)
        return float((a[0] + 1)/2*r.max_speed), float(a[1]*r.max_turn_rate)


# --------------------------------------------------------------------------
# Torch-free SB3 actor
# --------------------------------------------------------------------------

class _TorchStateUnpickler(pickle.Unpickler):
    """Read a torch ``state_dict`` zip into NumPy without importing torch."""

    _DTYPES = {"FloatStorage": np.float32, "DoubleStorage": np.float64,
               "HalfStorage": np.float16, "LongStorage": np.int64,
               "IntStorage": np.int32, "BoolStorage": np.bool_}

    def __init__(self, data, archive, prefix):
        super().__init__(data)
        self.archive, self.prefix = archive, prefix

    def find_class(self, module, name):
        if module == "collections" and name == "OrderedDict":
            from collections import OrderedDict
            return OrderedDict
        if module == "torch._utils" and name == "_rebuild_tensor_v2":
            return self._rebuild
        if module == "torch" and name in self._DTYPES:
            return self._DTYPES[name]
        raise pickle.UnpicklingError(f"refusing to load {module}.{name}")

    def persistent_load(self, pid):
        _, dtype, key, _location, numel = pid
        raw = self.archive.read(f"{self.prefix}/data/{key}")
        return np.frombuffer(raw, dtype=dtype, count=numel)

    @staticmethod
    def _rebuild(storage, offset, size, stride, *_):
        if not size:
            return storage[offset:offset+1].reshape(()).copy()
        item = storage.itemsize
        return np.lib.stride_tricks.as_strided(
            storage[offset:], shape=tuple(size), strides=tuple(s*item for s in stride)).copy()


def load_state_dict(pth_bytes):
    archive = zipfile.ZipFile(io.BytesIO(pth_bytes))
    pkl = next(n for n in archive.namelist() if n.endswith("/data.pkl"))
    prefix = pkl.rsplit("/", 1)[0]
    return _TorchStateUnpickler(io.BytesIO(archive.read(pkl)), archive, prefix).load()


class NumpyPolicy:
    """Deterministic SB3 MlpPolicy actor (tanh MLP -> action mean, clipped)."""

    def __init__(self, layers):
        self.layers = layers  # list of (W, b); hidden layers then action head

    @classmethod
    def load(cls, model_zip, contract_path=None):
        model_zip = Path(model_zip)
        contract_path = Path(contract_path) if contract_path else model_zip.with_name("contract.json")
        contract = json.loads(contract_path.read_text())
        if (contract.get("version") != SCHEMA_VERSION or contract.get("frame_size") != FRAME_SIZE
                or [list(f) for f in contract.get("features", [])] != [list(f) for f in FEATURES]):
            raise ValueError(f"{contract_path}: not a {SCHEMA_VERSION} contract matching this adapter")
        with zipfile.ZipFile(model_zip) as z:
            data = json.loads(z.read("data"))
            state = load_state_dict(z.read("policy.pth"))
        kwargs = data.get("policy_kwargs", {})
        if set(kwargs) - {"net_arch"}:
            raise ValueError(f"unsupported policy_kwargs {kwargs}; only default Tanh MLPs are handled")
        hidden = sorted({int(k.split(".")[2]) for k in state if k.startswith("mlp_extractor.policy_net.")
                         and k.endswith(".weight")})
        layers = [(state[f"mlp_extractor.policy_net.{i}.weight"], state[f"mlp_extractor.policy_net.{i}.bias"])
                  for i in hidden]
        layers.append((state["action_net.weight"], state["action_net.bias"]))
        if any(k.startswith("features_extractor.") and "weight" in k for k in state):
            raise ValueError("custom feature extractors are not supported")
        expected = FRAME_SIZE*contract["history"]
        if layers[0][0].shape[1] != expected or layers[-1][0].shape[0] != 2:
            raise ValueError(f"network shape {layers[0][0].shape}->{layers[-1][0].shape} "
                             f"does not match {expected} inputs / 2 actions")
        policy = cls(layers)
        policy.contract = contract
        return policy

    def predict(self, observation):
        x = np.asarray(observation, dtype=np.float32)
        for weight, bias in self.layers[:-1]:
            x = np.tanh(weight @ x + bias)
        weight, bias = self.layers[-1]
        return np.clip(weight @ x + bias, -1., 1.)
