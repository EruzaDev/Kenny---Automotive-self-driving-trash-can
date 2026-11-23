"""Read-only MPU-family I2C bringup and stationary gyro-bias measurement.

No sensor configuration registers are written. A WHO_AM_I value other than
0x68 is reported, not silently assumed to be an MPU-6050.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import statistics
import struct
import time


I2C_SLAVE = 0x0703
ACCEL_LSB_PER_G = (16384., 8192., 4096., 2048.)
GYRO_LSB_PER_DPS = (131., 65.5, 32.8, 16.4)
REGISTER = {"who_am_i": 0x75, "power_management": 0x6b,
            "gyro_config": 0x1b, "accel_config": 0x1c}
FIELDS = ("ax", "ay", "az", "temperature", "gx", "gy", "gz")


class I2cReader:
    def __init__(self, device, address):
        if not 0x08 <= address <= 0x77:
            raise ValueError("invalid 7-bit I2C address")
        self.fd = os.open(device, os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except BaseException:
            os.close(self.fd)
            raise

    def read(self, register, count):
        os.write(self.fd, bytes([register]))
        payload = os.read(self.fd, count)
        if len(payload) != count:
            raise OSError(f"short I2C read at register {register:#x}")
        return payload

    def close(self):
        os.close(self.fd)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def summarize(samples, gyro_config, accel_config):
    if not samples:
        raise ValueError("no IMU samples")
    if gyro_config & 0xe0 or accel_config & 0xe0:
        raise ValueError("unexpected range-configuration bits")
    gyro_scale = GYRO_LSB_PER_DPS[(gyro_config >> 3) & 3]
    accel_scale = ACCEL_LSB_PER_G[(accel_config >> 3) & 3]
    means = {name: statistics.mean(row[i] for row in samples) for i, name in enumerate(FIELDS)}
    deviations = {name: statistics.pstdev(row[i] for row in samples) for i, name in enumerate(FIELDS)}
    gravity_g = math.sqrt(sum(means[key] ** 2 for key in ("ax", "ay", "az"))) / accel_scale
    gyro_bias = [means[key] / gyro_scale for key in ("gx", "gy", "gz")]
    gyro_noise = [deviations[key] / gyro_scale for key in ("gx", "gy", "gz")]
    # Reject a moving sensor; a successful stationary check does not establish
    # the physical axis orientation or prove the chip's scale factors.
    stationary = (0.75 <= gravity_g <= 1.25 and
                  all(noise < 1.5 for noise in gyro_noise) and
                  all(deviations[key] / accel_scale < .05 for key in ("ax", "ay", "az")))
    return {"samples": len(samples),
            "mean_raw": {key: round(value, 2) for key, value in means.items()},
            "stddev_raw": {key: round(value, 2) for key, value in deviations.items()},
            "gravity_g_provisional": round(gravity_g, 4),
            "gyro_bias_dps_provisional": [round(value, 4) for value in gyro_bias],
            "gyro_noise_dps_provisional": [round(value, 4) for value in gyro_noise],
            "stationary_check_passed": stationary}


def measure(reader, seconds, rate):
    registers = {name: reader.read(register, 1)[0] for name, register in REGISTER.items()}
    samples = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        started = time.monotonic()
        samples.append(struct.unpack(">hhhhhhh", reader.read(0x3b, 14)))
        time.sleep(max(0, started + 1 / rate - time.monotonic()))
    return {**registers, **summarize(samples, registers["gyro_config"], registers["accel_config"])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/i2c-1")
    parser.add_argument("--address", type=lambda value: int(value, 0), default=0x68)
    parser.add_argument("--seconds", type=float, default=6)
    parser.add_argument("--rate", type=float, default=50)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not all(math.isfinite(value) and value > 0 for value in (args.seconds, args.rate)):
        parser.error("seconds and rate must be positive and finite")
    if not .5 <= args.seconds <= 120 or not 2 <= args.rate <= 200:
        parser.error("choose 0.5–120 seconds and 2–200 samples/s")
    try:
        with I2cReader(args.device, args.address) as reader:
            result = measure(reader, args.seconds, args.rate)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"IMU read-only check failed: {exc}\n")
    result.update(address=hex(args.address), device=args.device,
                  standard_mpu6050_identity=result["who_am_i"] == 0x68,
                  caution="Raw register check only; chip identity, mounting axes, temperature/scale and "
                          "gyro bias must be verified before odometry fusion.")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    if not result["stationary_check_passed"]:
        parser.exit(2, "IMU moved or measurements failed stationary bounds; calibration not accepted.\n")


if __name__ == "__main__":
    main()
