#!/usr/bin/env python3
"""
Autonomous Precision-Navigation Micro-Robot Controller (Raspberry Pi / Python)
Author: Vishesh Goyal | Science Olympiad Electric Vehicle (2nd Place Nationals, 3rd State)

Hardware Architecture (3 cm Wide Differential-Drive Micro-Robot):
  - Compute     : Raspberry Pi (Linux / GPIO / I2C)
  - Odometry    : Dual quadrature wheel encoders (Left + Right, true 4x Gray-code decoding)
  - IMU         : I2C IMU for yaw rate (MPU-6050, ICM-20948 and BNO055 are detected automatically)
  - Actuation   : Dual DC micro-metal gearmotors via a TB6612FNG-style H-bridge with hardware PWM
                  (active closed-loop braking, NO open-loop reverse braking)
  - Trigger     : Top-mounted pushbutton (pencil-tap start trigger) + onboard status LEDs

Control Stack (100 Hz Fixed-Timestep Loop):
  1. 25 cm Empirical Distance Calibration Table (7.00 m - 10.00 m) with piecewise linear interpolation
  2. Complementary Heading Fusion (high-rate IMU gyro + low-drift wheel odometry)
  3. Smooth C2 Curved-Arc Trajectory Planner (clears 5 cm obstacle cans and aligns to centerline)
  4. Trapezoidal Velocity Profile (slip-limited soft accel + distance-based decel)
  5. Dual-PID Closed-Loop Controller (Longitudinal Distance PID + Heading/Cross-Track PID)
     with anti-windup clamping, derivative filtering, stiction compensation, and precision settle verification

About this version:
  This is a rebuilt version of the competition controller. It is tested in simulation and on an emulated
  Raspberry Pi (test_micro_robot.py), not yet on the robot itself. Before a real run, match PinMap to
  your wiring, run --check, and re-measure CALIBRATION_TABLE_M.

Setup on the Pi:
  1. Enable I2C, and add this line to /boot/firmware/config.txt, then reboot:
       dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
  2. python3 -m venv .venv && .venv/bin/pip install "gpiod>=2" smbus2
  3. sudo .venv/bin/python micro_robot_pid.py --check          (sensors and motor directions)
  4. sudo .venv/bin/python micro_robot_pid.py --target 8.50    (waits for the pencil tap)

Without a robot:
  python3 micro_robot_pid.py --target 8.50 --simulate
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import logging
import math
import os
import signal
import statistics
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

try:
    import gpiod  # type: ignore
except ImportError:
    gpiod = None

try:
    import smbus2  # type: ignore
except ImportError:
    smbus2 = None


logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("micro_robot")


class RobotError(RuntimeError):
    """A fault that must stop the run. The motors are always switched off on the way out."""


@dataclasses.dataclass(frozen=True)
class RobotConfig:
    # Physical geometry (3 cm wide chassis)
    wheel_diameter_m: float = 0.032        # 32 mm wheels
    track_width_m: float = 0.028           # 28 mm wheel-to-wheel track width
    encoder_cpr: int = 12                  # Counts per motor shaft revolution (4x quadrature)
    gear_ratio: float = 50.0               # 50:1 micro-metal gearmotor

    # Control loop timing
    loop_hz: float = 100.0
    max_run_time_s: float = 13.0           # Safety watchdog timeout

    # Trapezoidal velocity limits (tuned to prevent wheel slip on gym floors)
    max_speed_mps: float = 1.20            # Completes 7-10 m runs in ~7.2 - 10.0 s (< 12 s spec)
    accel_mps2: float = 1.50               # Slip-limited soft acceleration ramp
    decel_mps2: float = 1.75               # Controlled braking ramp
    min_crawl_mps: float = 0.07            # Minimum cruise speed before final closed-loop settle

    # Longitudinal Distance PID gains (final approach & active closed-loop damping)
    dist_kp: float = 7.50
    dist_ki: float = 2.80
    dist_kd: float = 0.45
    dist_i_limit: float = 0.12
    stiction_ff_duty: float = 0.035        # Feedforward to overcome motor/gearbox static friction

    # Heading / Arc Tracking PID gains (stable with up to ~10 ms of gyro, I2C and Linux scheduling delay)
    head_kp: float = 0.82
    head_ki: float = 0.10
    head_kd: float = 0.015
    head_i_limit: float = 0.15

    # Sensor fusion weight (alpha on IMU gyro vs. differential wheel odometry)
    imu_fusion_alpha: float = 0.92

    # Precision stop settling criteria
    stop_tol_m: float = 0.0020             # +/- 2.0 mm target window (beats +/- 5 mm spec)
    stop_vel_tol_mps: float = 0.010        # < 10 mm/s
    settle_hold_s: float = 0.15            # Must hold cleanly inside window for 150 ms

    # Curved-arc obstacle clearance (offset peak at track midpoint to clear 5 cm cans)
    arc_lateral_offset_m: float = 0.18

    @property
    def meters_per_tick(self) -> float:
        return (math.pi * self.wheel_diameter_m) / (self.encoder_cpr * self.gear_ratio)


@dataclasses.dataclass(frozen=True)
class PinMap:
    """BCM GPIO numbers. These are defaults: match them to your wiring, or pass --config pins.json."""
    gpio_chip: str = "/dev/gpiochip0"
    i2c_bus: int = 1                       # SDA = GPIO 2, SCL = GPIO 3

    # H-bridge (TB6612FNG naming). PWM uses the Pi's hardware PWM on GPIO 12 and 13.
    pwm_chip: int = 0
    pwm_left_channel: int = 0              # GPIO 12 -> PWMA
    pwm_right_channel: int = 1             # GPIO 13 -> PWMB
    left_in1: int = 5
    left_in2: int = 6
    right_in1: int = 16
    right_in2: int = 26
    standby: int = 25

    # Quadrature encoders
    left_enc_a: int = 17
    left_enc_b: int = 27
    right_enc_a: int = 22
    right_enc_b: int = 23

    # Pencil-tap button (to ground) and status LEDs
    start_button: int = 24
    led_ready: int = 20
    led_running: int = 21

    # Set to -1 if --check reports that something runs backwards
    left_motor_sign: int = 1
    right_motor_sign: int = 1
    left_encoder_sign: int = 1
    right_encoder_sign: int = 1
    imu_sign: int = 1                      # Yaw rate must be positive when the robot turns left

    def gpio_pins(self) -> List[int]:
        return [self.left_in1, self.left_in2, self.right_in1, self.right_in2, self.standby,
                self.left_enc_a, self.left_enc_b, self.right_enc_a, self.right_enc_b,
                self.start_button, self.led_ready, self.led_running]

    @classmethod
    def load(cls, path: str) -> "PinMap":
        with open(path) as f:
            values = json.load(f)
        unknown = set(values) - {field.name for field in dataclasses.fields(cls)}
        if unknown:
            raise ValueError(f"Unknown name in {path}: {', '.join(sorted(unknown))}")
        return cls(**values)


# Empirical distance calibration table measured every 0.25 m across 7.00 m - 10.00 m
CALIBRATION_TABLE_M: Dict[float, float] = {
    7.00: 7.018, 7.25: 7.269, 7.50: 7.521, 7.75: 7.772,
    8.00: 8.024, 8.25: 8.275, 8.50: 8.527, 8.75: 8.779,
    9.00: 9.031, 9.25: 9.282, 9.50: 9.534, 9.75: 9.786,
    10.00: 10.038,
}


def interpolate_calibrated_distance(target_m: float, table: Dict[float, float] = CALIBRATION_TABLE_M) -> float:
    """Piecewise linear interpolation across 25 cm calibration checkpoints."""
    keys = sorted(table.keys())
    if target_m <= keys[0]:
        slope = (table[keys[1]] - table[keys[0]]) / (keys[1] - keys[0])
        return table[keys[0]] + slope * (target_m - keys[0])
    if target_m >= keys[-1]:
        slope = (table[keys[-1]] - table[keys[-2]]) / (keys[-1] - keys[-2])
        return table[keys[-1]] + slope * (target_m - keys[-1])
    for i in range(len(keys) - 1):
        x0, x1 = keys[i], keys[i + 1]
        if x0 <= target_m <= x1:
            frac = (target_m - x0) / (x1 - x0)
            return table[x0] + frac * (table[x1] - table[x0])
    return target_m


def wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class QuadratureDecoder:
    """Glitch-free 4x Gray-code quadrature state machine (bidirectional)."""
    _TRANSITION_TABLE = (
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0,
    )

    def __init__(self, initial_a: int = 0, initial_b: int = 0) -> None:
        self._state = ((initial_a & 1) << 1) | (initial_b & 1)
        self.ticks: int = 0

    def update(self, a: int, b: int) -> int:
        new_state = ((a & 1) << 1) | (b & 1)
        idx = (self._state << 2) | new_state
        self.ticks += self._TRANSITION_TABLE[idx]
        self._state = new_state
        return self.ticks


class PIDController:
    """PID controller with integral anti-windup clamping and low-pass filtered derivative."""

    def __init__(
        self, kp: float, ki: float, kd: float,
        i_limit: float, out_limit: float, d_alpha: float = 0.25,
    ) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = abs(i_limit)
        self.out_limit = abs(out_limit)
        self.d_alpha = d_alpha
        self.reset()

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_err: Optional[float] = None
        self._d_filt = 0.0

    def compute(self, error: float, dt: float) -> float:
        if dt <= 1e-6:
            return 0.0
        self._integral = clamp(self._integral + error * dt, -self.i_limit, self.i_limit)
        raw_d = 0.0 if self._prev_err is None else (error - self._prev_err) / dt
        self._d_filt = self.d_alpha * raw_d + (1.0 - self.d_alpha) * self._d_filt
        self._prev_err = error
        out = self.kp * error + self.ki * self._integral + self.kd * self._d_filt
        return clamp(out, -self.out_limit, self.out_limit)


class PoseEstimator:
    """Fuses dual quadrature wheel encoders with I2C IMU yaw rate via complementary filtering."""

    def __init__(self, cfg: RobotConfig) -> None:
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0
        self.s_m = 0.0
        self.x_m = 0.0
        self.y_m = 0.0
        self.theta_rad = 0.0
        self.v_mps = 0.0

    def update(self, left_ticks: int, right_ticks: int, imu_yaw_rate_rps: float, dt: float) -> None:
        dl = (left_ticks - self.prev_left_ticks) * self.cfg.meters_per_tick
        dr = (right_ticks - self.prev_right_ticks) * self.cfg.meters_per_tick
        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks

        ds = 0.5 * (dl + dr)
        dtheta_odom = (dr - dl) / self.cfg.track_width_m
        dtheta_imu = imu_yaw_rate_rps * dt

        dtheta = self.cfg.imu_fusion_alpha * dtheta_imu + (1.0 - self.cfg.imu_fusion_alpha) * dtheta_odom
        theta_mid = wrap_angle(self.theta_rad + 0.5 * dtheta)
        self.theta_rad = wrap_angle(self.theta_rad + dtheta)

        self.s_m += ds
        self.x_m += ds * math.cos(theta_mid)
        self.y_m += ds * math.sin(theta_mid)
        self.v_mps = 0.35 * (ds / max(dt, 1e-6)) + 0.65 * self.v_mps


def desired_arc_heading(x_m: float, total_dist_m: float, lateral_offset_m: float) -> Tuple[float, float]:
    """C2-continuous sinusoidal arc clearing 5 cm obstacle cans and finishing straight on centerline."""
    u = clamp(x_m / max(total_dist_m, 1e-3), 0.0, 1.0)
    y_ref = lateral_offset_m * (math.sin(math.pi * u) ** 2)
    dydx = (lateral_offset_m * math.pi / total_dist_m) * math.sin(2.0 * math.pi * u)
    return y_ref, math.atan(dydx)


def compute_trapezoidal_speed(dist_traveled_m: float, dist_remaining_m: float, cfg: RobotConfig) -> float:
    if dist_remaining_m <= 0.0:
        return 0.0
    v_accel = math.sqrt(max(0.0, 2.0 * cfg.accel_mps2 * max(dist_traveled_m, 0.005)))
    v_decel = math.sqrt(max(0.0, 2.0 * cfg.decel_mps2 * dist_remaining_m))
    v_cmd = min(cfg.max_speed_mps, v_accel, v_decel)
    return max(v_cmd, cfg.min_crawl_mps) if dist_remaining_m > cfg.stop_tol_m else v_cmd


class RobotHardware:
    def read_sensors(self) -> Tuple[int, int, float]:
        raise NotImplementedError

    def set_motors(self, left_duty: float, right_duty: float) -> None:
        raise NotImplementedError

    def wait_for_start_trigger(self) -> None:
        raise NotImplementedError

    def brake_and_cleanup(self) -> None:
        raise NotImplementedError


class SimulatedMicroRobot(RobotHardware):
    """2D differential-drive physics model with motor lag, asymmetry, and static friction."""

    def __init__(self, cfg: RobotConfig) -> None:
        self.cfg = cfg
        self.v_l = self.v_r = 0.0
        self.ticks_l = self.ticks_r = 0.0
        self.x = self.y = self.theta = self.yaw_rate = 0.0
        self.duty_l = self.duty_r = 0.0

    def wait_for_start_trigger(self) -> None:
        log.info("[SIM] Pencil-tap start trigger received.")

    def set_motors(self, left_duty: float, right_duty: float) -> None:
        self.duty_l = clamp(left_duty, -1.0, 1.0)
        self.duty_r = clamp(right_duty, -1.0, 1.0)

    def step(self, dt: float) -> None:
        tau, max_v = 0.055, 1.35
        target_vl = self.duty_l * max_v * 0.985
        target_vr = self.duty_r * max_v * 1.015
        self.v_l += (target_vl - self.v_l) * (dt / tau)
        self.v_r += (target_vr - self.v_r) * (dt / tau)

        if abs(self.duty_l) < 0.03 and abs(self.v_l) < 0.02:
            self.v_l = 0.0
        if abs(self.duty_r) < 0.03 and abs(self.v_r) < 0.02:
            self.v_r = 0.0

        dl, dr = self.v_l * dt, self.v_r * dt
        self.ticks_l += dl / self.cfg.meters_per_tick
        self.ticks_r += dr / self.cfg.meters_per_tick

        ds = 0.5 * (dl + dr)
        dtheta = (dr - dl) / self.cfg.track_width_m
        self.yaw_rate = dtheta / max(dt, 1e-6)
        self.theta = wrap_angle(self.theta + dtheta)
        self.x += ds * math.cos(self.theta)
        self.y += ds * math.sin(self.theta)

    def read_sensors(self) -> Tuple[int, int, float]:
        return int(round(self.ticks_l)), int(round(self.ticks_r)), self.yaw_rate

    def brake_and_cleanup(self) -> None:
        self.duty_l = self.duty_r = 0.0


class YawGyro:
    """Yaw rate from whichever supported IMU answers on the I2C bus.

    A background thread integrates the gyro at about 500 Hz. The control loop then gets the mean rate
    since its last read, which covers the same time span as the encoder counts. Using single samples
    instead let the heading drift by several degrees per run.
    """
    SAMPLE_S = 0.002
    MAX_SILENCE_S = 0.1

    def __init__(self, bus, sign: int = 1) -> None:
        self.bus = bus
        self.sign = sign
        self.bias_dps = 0.0
        self.name = ""
        self._thread: Optional[threading.Thread] = None
        self._stop_flag = threading.Event()
        self._lock = threading.Lock()
        for probe in (self._probe_bno055, self._probe_mpu6050, self._probe_icm20948):
            if probe():
                log.info("IMU found: %s at 0x%02X", self.name, self._addr)
                return
        raise RobotError("No supported IMU on the I2C bus (run: i2cdetect -y 1)")

    def _find(self, addresses: Tuple[int, ...], register: int, ids: Tuple[int, ...]) -> bool:
        for addr in addresses:
            try:
                if self.bus.read_byte_data(addr, register) in ids:
                    self._addr = addr
                    return True
            except OSError:
                continue
        return False

    def _use(self, name: str, register: int, lsb_per_dps: float, byteorder: str) -> bool:
        self.name, self._reg, self._lsb, self._order = name, register, lsb_per_dps, byteorder
        return True

    def _probe_bno055(self) -> bool:
        if not self._find((0x28, 0x29), 0x00, (0xA0,)):
            return False
        self.bus.write_byte_data(self._addr, 0x3D, 0x00)      # OPR_MODE: config
        time.sleep(0.03)
        self.bus.write_byte_data(self._addr, 0x07, 0x01)      # Register page 1
        self.bus.write_byte_data(self._addr, 0x0A, 0x10)      # GYR_CONFIG_0: 116 Hz filter, +/-2000 dps
        self.bus.write_byte_data(self._addr, 0x07, 0x00)
        self.bus.write_byte_data(self._addr, 0x3D, 0x03)      # OPR_MODE: raw gyro, no fusion delay
        time.sleep(0.03)
        return self._use("BNO055", 0x18, 16.0, "little")

    def _probe_mpu6050(self) -> bool:
        if not self._find((0x68, 0x69), 0x75, (0x68, 0x70, 0x71)):   # Also MPU-6500 and MPU-9250
            return False
        self.bus.write_byte_data(self._addr, 0x6B, 0x01)      # PWR_MGMT_1: wake, gyro clock
        time.sleep(0.05)
        self.bus.write_byte_data(self._addr, 0x1A, 0x02)      # CONFIG: ~98 Hz low-pass filter
        self.bus.write_byte_data(self._addr, 0x1B, 0x18)      # GYRO_CONFIG: +/-2000 dps
        return self._use("MPU-6050", 0x47, 16.4, "big")

    def _probe_icm20948(self) -> bool:
        for addr in (0x68, 0x69):
            try:
                self.bus.write_byte_data(addr, 0x7F, 0x00)    # Register bank 0
            except OSError:
                continue
        if not self._find((0x68, 0x69), 0x00, (0xEA,)):
            return False
        self.bus.write_byte_data(self._addr, 0x06, 0x01)      # PWR_MGMT_1: wake, best clock
        time.sleep(0.05)
        self.bus.write_byte_data(self._addr, 0x7F, 0x20)      # Register bank 2
        self.bus.write_byte_data(self._addr, 0x01, 0x17)      # GYRO_CONFIG_1: ~120 Hz filter, +/-2000 dps
        self.bus.write_byte_data(self._addr, 0x7F, 0x00)
        return self._use("ICM-20948", 0x37, 16.4, "big")

    def _raw_dps(self) -> float:
        data = self.bus.read_i2c_block_data(self._addr, self._reg, 2)
        return int.from_bytes(bytes(data), self._order, signed=True) / self._lsb

    def calibrate(self, samples: int = 200, interval_s: float = 0.005) -> None:
        """Measure the gyro's zero offset. The robot must be standing still."""
        readings = []
        for _ in range(samples):
            readings.append(self._raw_dps())
            time.sleep(interval_s)
        if statistics.pstdev(readings) > 1.0:
            raise RobotError("Robot must be still while the gyro is zeroed")
        self.bias_dps = statistics.fmean(readings)

    def read_rps(self) -> float:
        """Yaw rate right now, in rad/s."""
        return self.sign * math.radians(self._raw_dps() - self.bias_dps)

    def start(self) -> None:
        self._rate = self.read_rps()
        self._angle = self._read_angle = 0.0
        self._time = self._read_time = time.monotonic()
        self._thread = threading.Thread(target=self._integrate, daemon=True)
        self._thread.start()

    def _integrate(self) -> None:
        while not self._stop_flag.wait(self.SAMPLE_S):
            try:
                rate = self.read_rps()
            except OSError:
                continue                                  # mean_rps() raises if the silence lasts
            now = time.monotonic()
            with self._lock:
                self._angle += 0.5 * (rate + self._rate) * (now - self._time)
                self._rate, self._time = rate, now

    def mean_rps(self) -> float:
        """Mean yaw rate in rad/s since the previous call."""
        with self._lock:
            now = time.monotonic()
            silence = now - self._time
            if silence > self.MAX_SILENCE_S:
                raise RobotError("IMU stopped answering")
            angle = self._angle + self._rate * silence    # Extend the last sample to this instant
            mean = (angle - self._read_angle) / max(now - self._read_time, 1e-6)
            self._read_angle, self._read_time = angle, now
            return mean

    def stop(self) -> None:
        self._stop_flag.set()
        if self._thread is not None:
            self._thread.join()


class SysfsPwm:
    """One hardware PWM channel, through the kernel's /sys/class/pwm files."""
    PERIOD_NS = 50_000                     # 20 kHz, above hearing

    def __init__(self, root: str, chip: int, channel: int) -> None:
        chip_dir = os.path.join(root, f"pwmchip{chip}")
        self.dir = os.path.join(chip_dir, f"pwm{channel}")
        if not os.path.isdir(chip_dir):
            raise RobotError(f"{chip_dir} not found: add the pwm-2chan overlay to config.txt and reboot")
        if not os.path.isdir(self.dir):
            with open(os.path.join(chip_dir, "export"), "w") as f:
                f.write(str(channel))
            time.sleep(0.1)
        self._write("duty_cycle", 0)
        self._write("period", self.PERIOD_NS)
        self._write("enable", 1)

    def _write(self, name: str, value: int) -> None:
        with open(os.path.join(self.dir, name), "w") as f:
            f.write(str(value))

    def set(self, duty: float) -> None:
        self._write("duty_cycle", int(clamp(duty, 0.0, 1.0) * self.PERIOD_NS))

    def off(self) -> None:
        self._write("duty_cycle", 0)
        self._write("enable", 0)


class EncoderReader(threading.Thread):
    """Decodes both encoders from kernel-timestamped GPIO edges, so none are missed between control steps."""

    def __init__(self, request, pins: PinMap) -> None:
        super().__init__(daemon=True)
        self.request = request
        self.dropped = 0
        self._stop_flag = threading.Event()
        self._last_seq: Optional[int] = None
        lines = [pins.left_enc_a, pins.left_enc_b, pins.right_enc_a, pins.right_enc_b]
        levels = [v.value for v in request.get_values(lines)]
        self._level = dict(zip(lines, levels))
        self.left = QuadratureDecoder(*levels[:2])
        self.right = QuadratureDecoder(*levels[2:])
        self._wheel = {lines[0]: (self.left, lines[0], lines[1]), lines[1]: (self.left, lines[0], lines[1]),
                       lines[2]: (self.right, lines[2], lines[3]), lines[3]: (self.right, lines[2], lines[3])}

    def run(self) -> None:
        rising = gpiod.EdgeEvent.Type.RISING_EDGE
        while not self._stop_flag.is_set():
            if not self.request.wait_edge_events(0.02):
                continue
            for event in self.request.read_edge_events():
                if self._last_seq is not None and event.global_seqno != self._last_seq + 1:
                    self.dropped += event.global_seqno - self._last_seq - 1
                self._last_seq = event.global_seqno
                self._level[event.line_offset] = int(event.event_type == rising)
                decoder, a, b = self._wheel[event.line_offset]
                decoder.update(self._level[a], self._level[b])

    def stop(self) -> None:
        self._stop_flag.set()
        if self.is_alive():
            self.join()


class PiRobotHardware(RobotHardware):
    """Drives the real robot: gpiod for encoders, button and LEDs, hardware PWM for motors, I2C for the IMU."""

    def __init__(self, cfg: RobotConfig, pins: PinMap = PinMap(), bus=None,
                 pwm_root: str = "/sys/class/pwm") -> None:
        if gpiod is None or not hasattr(gpiod, "request_lines"):
            raise RobotError('The gpiod library (version 2) is missing: pip install "gpiod>=2"')
        if bus is None:
            if smbus2 is None:
                raise RobotError("The smbus2 library is missing: pip install smbus2")
            bus = smbus2.SMBus(pins.i2c_bus)
        self.cfg, self.pins, self.bus, self._pwm_root = cfg, pins, bus, pwm_root
        self._closed = False
        self._direction = (0, 0)
        self._zero = (0, 0)
        self._requests: List = []
        self._pwm: List[SysfsPwm] = []
        self._encoders: Optional[EncoderReader] = None
        self.imu: Optional[YawGyro] = None
        try:
            self._open()
        except BaseException:
            self.brake_and_cleanup()
            raise

    def _open(self) -> None:
        p, line = self.pins, gpiod.line
        self._out = self._request({(p.left_in1, p.left_in2, p.right_in1, p.right_in2, p.standby, p.led_ready,
                                    p.led_running): gpiod.LineSettings(direction=line.Direction.OUTPUT,
                                                                       output_value=line.Value.INACTIVE)})
        for channel in (p.pwm_left_channel, p.pwm_right_channel):
            self._pwm.append(SysfsPwm(self._pwm_root, p.pwm_chip, channel))
        self.imu = YawGyro(self.bus, p.imu_sign)
        self._button = self._request({p.start_button: gpiod.LineSettings(
            direction=line.Direction.INPUT, edge_detection=line.Edge.FALLING, bias=line.Bias.PULL_UP)})
        encoder_lines = self._request({(p.left_enc_a, p.left_enc_b, p.right_enc_a, p.right_enc_b): gpiod.LineSettings(
            direction=line.Direction.INPUT, edge_detection=line.Edge.BOTH, bias=line.Bias.PULL_UP)},
            event_buffer_size=1024)
        self._encoders = EncoderReader(encoder_lines, p)
        self._encoders.start()
        self.imu.start()

    def _request(self, config, **kwargs):
        request = gpiod.request_lines(self.pins.gpio_chip, config, consumer="micro_robot", **kwargs)
        self._requests.append(request)
        return request

    def _set(self, levels: Dict[int, int]) -> None:
        self._out.set_values({pin: gpiod.line.Value(level) for pin, level in levels.items()})

    @property
    def dropped_edges(self) -> int:
        return self._encoders.dropped

    def _ticks(self) -> Tuple[int, int]:
        return (self.pins.left_encoder_sign * self._encoders.left.ticks,
                self.pins.right_encoder_sign * self._encoders.right.ticks)

    def read_sensors(self) -> Tuple[int, int, float]:
        left, right = self._ticks()
        return left - self._zero[0], right - self._zero[1], self.imu.mean_rps()

    def set_motors(self, left_duty: float, right_duty: float) -> None:
        left, right = left_duty * self.pins.left_motor_sign, right_duty * self.pins.right_motor_sign
        direction = ((left > 0) - (left < 0), (right > 0) - (right < 0))
        if direction != self._direction:
            p = self.pins
            levels = {p.standby: 1}
            for sign, in1, in2 in ((direction[0], p.left_in1, p.left_in2), (direction[1], p.right_in1, p.right_in2)):
                levels[in1], levels[in2] = int(sign >= 0), int(sign <= 0)     # Zero duty = both high = short brake
            self._set(levels)
            self._direction = direction
        self._pwm[0].set(abs(left))
        self._pwm[1].set(abs(right))

    def wait_for_start_trigger(self) -> None:
        for attempt in range(5):
            try:
                self.imu.calibrate()
                break
            except RobotError as exc:
                log.warning("%s (attempt %d of 5)", exc, attempt + 1)
        else:
            raise RobotError("Could not zero the gyro: keep the robot still")
        while self._button.wait_edge_events(0):               # Ignore taps from before the robot was ready
            self._button.read_edge_events()
        self._set({self.pins.led_ready: 1})
        log.info("Ready. Tap the button with the pencil to start.")
        while not self._button.wait_edge_events(0.5):
            pass
        self._button.read_edge_events()
        self._zero = self._ticks()
        self.imu.mean_rps()                                  # Start the first averaging interval now
        self._set({self.pins.led_ready: 0, self.pins.led_running: 1})

    def brake_and_cleanup(self) -> None:
        if self._closed:
            return
        self._closed = True
        p = self.pins
        try:
            if self._direction != (0, 0):
                self._set({p.left_in1: 1, p.left_in2: 1, p.right_in1: 1, p.right_in2: 1})
                time.sleep(0.2)
        finally:
            for pwm in self._pwm:
                pwm.off()
            if self._requests:
                self._set({p.standby: 0, p.led_ready: 0, p.led_running: 0})
            if self._encoders is not None:
                self._encoders.stop()
                if self._encoders.dropped:
                    log.warning("%d encoder edges were lost, so the distance is off", self._encoders.dropped)
            if self.imu is not None:
                self.imu.stop()
            for request in self._requests:
                request.release()
            self.bus.close()


class StallGuard:
    """Stops the run if a driven wheel does not move: a jam, a loose motor wire, or a dead encoder."""

    def __init__(self, min_duty: float = 0.25, limit_s: float = 0.4) -> None:
        self.min_duty, self.limit_s = min_duty, limit_s
        self._ticks = [0, 0]
        self._still_s = [0.0, 0.0]

    def check(self, ticks: Tuple[int, int], duty: Tuple[float, float], dt: float) -> None:
        for i, side in enumerate(("left", "right")):
            moving = ticks[i] != self._ticks[i] or abs(duty[i]) < self.min_duty
            self._still_s[i] = 0.0 if moving else self._still_s[i] + dt
            self._ticks[i] = ticks[i]
            if self._still_s[i] > self.limit_s:
                raise RobotError(f"The {side} wheel is driven but its encoder is not counting")


def check_hardware(hw: PiRobotHardware, watch_s: float = 8.0) -> List[str]:
    """Bring-up check: shows live sensors, then spins each wheel. Returns the problems it found."""
    print(f"IMU: {hw.imu.name}")
    print("Push the robot forward: both counts must go up. Turn it left: yaw must be positive.")
    end = time.monotonic() + watch_s
    while time.monotonic() < end:
        left, right, yaw = hw.read_sensors()
        print(f"  left {left:6d}   right {right:6d}   yaw {math.degrees(yaw):+7.1f} deg/s")
        time.sleep(0.5)
    print("Now lift the wheels off the ground, hold the robot still, and press the start button.")
    hw.wait_for_start_trigger()
    problems = []
    for i, side in enumerate(("left", "right")):
        before = hw.read_sensors()[i]
        hw.set_motors(0.35 if i == 0 else 0.0, 0.35 if i == 1 else 0.0)
        time.sleep(0.6)
        hw.set_motors(0.0, 0.0)
        time.sleep(0.3)
        moved = hw.read_sensors()[i] - before
        if moved > 20:
            print(f"  {side}: OK ({moved} counts)")
        elif moved < -20:
            problems.append(f"{side} counts backwards: if the wheel spun forward set {side}_encoder_sign to -1, "
                            f"otherwise set {side}_motor_sign to -1")
        else:
            problems.append(f"{side} encoder did not count: check the {side} motor and encoder wiring")
    for problem in problems:
        print(f"  {problem}")
    return problems


def run_competition_course(
    target_distance_m: float,
    hw: RobotHardware,
    cfg: RobotConfig = RobotConfig(),
    lateral_arc_m: Optional[float] = None,
    sim_dt: Optional[float] = None,
) -> List[Dict[str, float]]:
    """Execute full closed-loop run with active settling (no open-loop reverse braking)."""
    cal_target_m = interpolate_calibrated_distance(target_distance_m)
    arc_offset = cfg.arc_lateral_offset_m if lateral_arc_m is None else lateral_arc_m

    pose = PoseEstimator(cfg)
    dist_pid = PIDController(cfg.dist_kp, cfg.dist_ki, cfg.dist_kd, cfg.dist_i_limit, out_limit=1.0)
    head_pid = PIDController(cfg.head_kp, cfg.head_ki, cfg.head_kd, cfg.head_i_limit, out_limit=0.45)

    guard = StallGuard()
    duty = (0.0, 0.0)

    try:
        hw.wait_for_start_trigger()
    except BaseException:
        hw.brake_and_cleanup()
        raise
    log.info("Starting run: target=%.3f m (cal=%.3f m) | arc=%.3f m", target_distance_m, cal_target_m, arc_offset)

    dt_nominal = 1.0 / cfg.loop_hz
    t_elapsed = 0.0
    settled_time = 0.0
    t_prev = time.monotonic()
    telemetry: List[Dict[str, float]] = []

    try:
        while t_elapsed < cfg.max_run_time_s:
            if sim_dt is not None:
                dt = sim_dt
                if isinstance(hw, SimulatedMicroRobot):
                    hw.step(dt)
                t_elapsed += dt
            else:
                now = time.monotonic()
                dt = max(now - t_prev, 1e-4)
                t_prev = now
                t_elapsed += dt

            l_ticks, r_ticks, yaw_rate = hw.read_sensors()
            guard.check((l_ticks, r_ticks), duty, dt)
            pose.update(l_ticks, r_ticks, yaw_rate, dt)

            dist_err = cal_target_m - pose.x_m

            if abs(dist_err) <= cfg.stop_tol_m and abs(pose.v_mps) <= cfg.stop_vel_tol_mps:
                settled_time += dt
                duty = (0.0, 0.0)
                hw.set_motors(*duty)
                if settled_time >= cfg.settle_hold_s:
                    log.info(
                        "Settled at x=%.4f m (err=%+.2f mm), y=%+.2f mm in %.2f s",
                        pose.x_m, dist_err * 1000.0, pose.y_m * 1000.0, t_elapsed,
                    )
                    break
            else:
                settled_time = 0.0

                if dist_err > 0.12:
                    v_ref = compute_trapezoidal_speed(pose.x_m, dist_err, cfg)
                    v_err = v_ref - pose.v_mps
                    base_duty = clamp(v_ref / 1.35 + 0.90 * v_err, 0.0, 1.0)
                else:
                    # Precision closed-loop positioning with stiction feedforward
                    pid_out = dist_pid.compute(dist_err, dt)
                    ff = math.copysign(cfg.stiction_ff_duty, dist_err) if abs(dist_err) > cfg.stop_tol_m else 0.0
                    base_duty = clamp(pid_out + ff, -0.55, 0.55)

                y_ref, theta_ref = desired_arc_heading(pose.x_m, cal_target_m, arc_offset)
                cross_track_err = y_ref - pose.y_m
                theta_cmd = wrap_angle(theta_ref + math.atan2(2.4 * cross_track_err, max(abs(pose.v_mps), 0.25)))
                head_err = wrap_angle(theta_cmd - pose.theta_rad)
                turn_duty = head_pid.compute(head_err, dt)

                if abs(dist_err) < 0.04:
                    turn_duty *= 0.20

                duty = (clamp(base_duty - turn_duty, -1.0, 1.0), clamp(base_duty + turn_duty, -1.0, 1.0))
                hw.set_motors(*duty)

            telemetry.append({
                "t": t_elapsed, "x": pose.x_m, "y": pose.y_m,
                "theta_deg": math.degrees(pose.theta_rad), "v": pose.v_mps,
                "err_mm": dist_err * 1000.0,
            })

            if sim_dt is None:
                sleep_s = dt_nominal - (time.monotonic() - t_prev)
                if sleep_s > 0:
                    time.sleep(sleep_s)
        else:
            log.warning("Safety timeout after %.1f s without settling", t_elapsed)
    finally:
        hw.brake_and_cleanup()

    return telemetry


def main() -> int:
    parser = argparse.ArgumentParser(description="Autonomous Micro-Robot Dual-PID Controller")
    parser.add_argument("--target", type=float, default=8.50, help="Target distance in meters (7.00 - 10.00)")
    parser.add_argument("--arc", type=float, default=0.18, help="Midpoint lateral arc offset in meters")
    parser.add_argument("--simulate", action="store_true", help="Run built-in 2D physics simulation test")
    parser.add_argument("--check", action="store_true", help="Check the robot's sensors and motor directions")
    parser.add_argument("--config", metavar="PINS.JSON", help="JSON file that overrides PinMap values")
    args = parser.parse_args()
    if not 7.0 <= args.target <= 10.0:
        parser.error("--target must be between 7.00 and 10.00 m")

    config = RobotConfig()
    if args.simulate:
        sim = SimulatedMicroRobot(config)
        last = run_competition_course(args.target, sim, config, lateral_arc_m=args.arc, sim_dt=0.01)[-1]
        print(f"SIM SUMMARY -> Final x={last['x']:.4f} m | err={last['err_mm']:+.2f} mm | "
              f"y={last['y']*1000:+.2f} mm | time={last['t']:.2f} s")
        return 0

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))     # So a kill also brakes the motors
    try:
        hw = PiRobotHardware(config, PinMap.load(args.config) if args.config else PinMap())
        if args.check:
            try:
                return 1 if check_hardware(hw) else 0
            finally:
                hw.brake_and_cleanup()
        last = run_competition_course(args.target, hw, config, lateral_arc_m=args.arc)[-1]
        print(f"RUN SUMMARY -> x={last['x']:.4f} m | err={last['err_mm']:+.2f} mm | time={last['t']:.2f} s")
        return 0
    except KeyboardInterrupt:
        log.info("Stopped.")
        return 1
    except (RobotError, OSError, ValueError) as exc:
        log.error("%s", exc)
        log.error("To run without a robot, add --simulate")
        return 1


if __name__ == "__main__":
    sys.exit(main())
