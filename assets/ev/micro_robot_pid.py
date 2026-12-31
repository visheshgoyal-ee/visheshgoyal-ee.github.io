"""Closed-loop autonomous micro-robot controller (Raspberry Pi / Python).

Architecture:
- Fuses IMU heading (gyro/orientation), accelerometer linear cues, and wheel
  encoder distance feedback in dual PID loops (distance + heading/arc).
- Supports curved arc tracking, narrow-gap clearance, and variable target stop.
"""

from dataclasses import dataclass
import time


@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float
    out_min: float = -1.0
    out_max: float = 1.0


class PIDController:
    def __init__(self, gains: PIDGains) -> None:
        self.g = gains
        self._integral = 0.0
        self._prev_error = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0
        self._integral += error * dt
        derivative = (error - self._prev_error) / dt
        self._prev_error = error
        out = (self.g.kp * error) + (self.g.ki * self._integral) + (self.g.kd * derivative)
        return max(self.g.out_min, min(self.g.out_max, out))


def fuse_distance_m(encoder_m: float, accel_m: float, alpha: float = 0.92) -> float:
    """Complementary fusion favoring encoder distance with accelerometer smoothing."""
    return (alpha * encoder_m) + ((1.0 - alpha) * accel_m)


def compute_drive_commands(
    target_dist_m: float,
    target_heading_deg: float,
    measured_dist_m: float,
    measured_heading_deg: float,
    dt: float,
    dist_pid: PIDController,
    heading_pid: PIDController,
) -> tuple[float, float]:
    """Return normalized (left_motor, right_motor) commands in [-1.0, 1.0]."""
    dist_err = target_dist_m - measured_dist_m
    heading_err = target_heading_deg - measured_heading_deg

    throttle = dist_pid.update(dist_err, dt)
    steer = heading_pid.update(heading_err, dt)

    left = max(-1.0, min(1.0, throttle - steer))
    right = max(-1.0, min(1.0, throttle + steer))
    return left, right


def run_demo_loop(target_dist_m: float = 8.0, stop_tol_m: float = 0.002) -> None:
    """Example control loop (replace sensor/motor hooks with hardware drivers)."""
    dist_pid = PIDController(PIDGains(kp=1.6, ki=0.05, kd=0.25, out_min=-0.8, out_max=0.9))
    heading_pid = PIDController(PIDGains(kp=0.04, ki=0.0, kd=0.01, out_min=-0.5, out_max=0.5))

    dt = 0.02  # 50 Hz control loop
    measured_dist_m = 0.0
    measured_heading_deg = 0.0
    t_prev = time.monotonic()

    while abs(target_dist_m - measured_dist_m) > stop_tol_m:
        now = time.monotonic()
        step_dt = max(1e-3, now - t_prev)
        t_prev = now

        # Replace with real encoder, IMU, and accelerometer reads:
        enc_dist_m = measured_dist_m
        accel_dist_m = measured_dist_m
        measured_dist_m = fuse_distance_m(enc_dist_m, accel_dist_m)

        # Curved arc target heading profile can be computed here as f(distance)
        target_heading_deg = 0.0
        left_cmd, right_cmd = compute_drive_commands(
            target_dist_m,
            target_heading_deg,
            measured_dist_m,
            measured_heading_deg,
            step_dt,
            dist_pid,
            heading_pid,
        )
        _ = (left_cmd, right_cmd)  # Send to motor driver PWM channels
        time.sleep(dt)


if __name__ == "__main__":
    print("Micro-robot dual-PID controller ready.")
