#!/usr/bin/env python3
"""
pid_controller.py
-----------------
Independent per-wheel PID controller for the 4-wheel skid steer robot.

Subscriptions:
  /motor_pwm  (std_msgs/Int32MultiArray)   – target PWM values [M3,M4,M2,M1]
  /enc_val    (std_msgs/Float32MultiArray) – actual wheel velocities m/s [M3,M4,M2,M1]

Publications:
  /pid_output (std_msgs/Float32MultiArray) – PID-corrected PWM [M3,M4,M2,M1]

PID equation (per wheel):
  error      = target_velocity − actual_velocity
  integral  += error × dt
  derivative = (error − prev_error) / dt
  output     = kp×error + ki×integral + kd×derivative
  output     = clamp(output, −255, 255)

Target velocity is derived from the target PWM by reversing the
velocity_to_pwm mapping used in motor_controller:
  target_velocity = (target_pwm / 255) × max_speed

Parameters:
  kp          (float, default: 1.2)
  ki          (float, default: 0.05)
  kd          (float, default: 0.01)
  max_speed   (float, default: 0.5 m/s)
  max_pwm     (float, default: 255)
"""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32MultiArray


MAX_PWM   = 255.0
MAX_SPEED = 0.5   # m/s


def clamp(value: float, lo: float, hi: float) -> float:
    """Clamp value to [lo, hi]."""
    return max(lo, min(hi, value))


class PIDController:
    """Single-wheel PID state object."""

    def __init__(self, kp: float, ki: float, kd: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral   = 0.0
        self.prev_error = 0.0

    def update(self, error: float, dt: float) -> float:
        """Compute one PID step and return the correction output."""
        if dt <= 0.0:
            return 0.0

        self.integral  += error * dt
        derivative      = (error - self.prev_error) / dt
        self.prev_error = error

        output = (self.kp * error
                  + self.ki * self.integral
                  + self.kd * derivative)
        return clamp(output, -MAX_PWM, MAX_PWM)

    def reset(self):
        self.integral   = 0.0
        self.prev_error = 0.0


class PIDControllerNode(Node):
    """ROS 2 node running four independent PID controllers (one per wheel)."""

    def __init__(self):
        super().__init__('pid_controller')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('kp',        1.2)
        self.declare_parameter('ki',        0.05)
        self.declare_parameter('kd',        0.01)
        self.declare_parameter('max_speed', MAX_SPEED)

        kp            = self.get_parameter('kp').value
        ki            = self.get_parameter('ki').value
        kd            = self.get_parameter('kd').value
        self.max_speed = self.get_parameter('max_speed').value

        self.get_logger().info(
            f'PID controller started | kp={kp} ki={ki} kd={kd}')

        # ── Four independent PID controllers [M3, M4, M2, M1] ───────────────
        self.pids = [PIDController(kp, ki, kd) for _ in range(4)]

        # ── Latest data ──────────────────────────────────────────────────────
        self._target_pwm = [0, 0, 0, 0]   # from /motor_pwm
        self._actual_vel = [0.0, 0.0, 0.0, 0.0]  # from /enc_val
        self._last_time  = time.monotonic()

        # ── Subscriptions ────────────────────────────────────────────────────
        self.pwm_sub = self.create_subscription(
            Int32MultiArray, '/motor_pwm', self.pwm_callback, 10)
        self.enc_sub = self.create_subscription(
            Float32MultiArray, '/enc_val', self.enc_callback, 10)

        # ── Publisher ────────────────────────────────────────────────────────
        self.output_pub = self.create_publisher(
            Float32MultiArray, '/pid_output', 10)

        # ── Timer: compute PID at 20 Hz ───────────────────────────────────────
        self.timer = self.create_timer(0.05, self.compute_pid)

    # ────────────────────────────────────────────────────────────────────────
    def pwm_callback(self, msg: Int32MultiArray):
        """Update target PWM [M3, M4, M2, M1]."""
        if len(msg.data) == 4:
            self._target_pwm = list(msg.data)

    def enc_callback(self, msg: Float32MultiArray):
        """Update actual wheel velocities [M3, M4, M2, M1]."""
        if len(msg.data) == 4:
            self._actual_vel = list(msg.data)

    # ────────────────────────────────────────────────────────────────────────
    def compute_pid(self):
        """
        Run one PID step for each wheel and publish /pid_output.

        Converts target PWM → target velocity for a dimensionless comparison
        with encoder velocity, then scales PID output back to PWM range.
        """
        now = time.monotonic()
        dt  = now - self._last_time
        self._last_time = now

        outputs = []
        for i in range(4):
            # Convert target PWM to equivalent velocity [m/s]
            target_vel = (self._target_pwm[i] / MAX_PWM) * self.max_speed
            actual_vel = self._actual_vel[i]

            error  = target_vel - actual_vel
            # Scale error back to PWM domain for PID output
            error_pwm = (error / self.max_speed) * MAX_PWM

            correction = self.pids[i].update(error_pwm, dt)

            # Final output = target PWM + PID correction
            final_pwm = clamp(self._target_pwm[i] + correction,
                               -MAX_PWM, MAX_PWM)
            outputs.append(final_pwm)

        msg = Float32MultiArray()
        msg.data = [float(v) for v in outputs]
        self.output_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PIDControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
