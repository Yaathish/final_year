#!/usr/bin/env python3
"""
motor_controller.py
-------------------
Motor controller node for 4-wheel skid steer robot.

Converts geometry_msgs/Twist into per-wheel PWM values, sends them to the
Arduino over serial, and publishes the target PWM and direction signs.

Motor mapping (Adafruit Motor Shield V1 with L293D):
  M3 → Front Left
  M4 → Front Right
  M2 → Back Left
  M1 → Back Right

Serial command format (Arduino parses this):
  "PWM3,PWM4,PWM2,PWM1\n"
  Example: "120,-120,120,-120\n"

Subscriptions:
  /cmd_vel_safe  (geometry_msgs/Twist)        – filtered velocity command
  /pid_output    (std_msgs/Float32MultiArray)  – PID-corrected PWM [only if use_pid=True]

Publications:
  /motor_pwm     (std_msgs/Int32MultiArray)    – target PWM [M3,M4,M2,M1]
  /mot_sign      (std_msgs/Int32MultiArray)    – direction signs [M3,M4,M2,M1]

Parameters:
  use_pid        (bool,  default: True)
  serial_port    (str,   default: '/dev/ttyUSB1')
  baud_rate      (int,   default: 115200)
  max_speed      (float, default: 0.5 m/s)  – max linear speed for normalisation
  track_width    (float, default: 0.165 m)  – left-right wheel distance
"""

import math
import time
import threading
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray, Float32MultiArray


# ─── Robot geometry ──────────────────────────────────────────────────────────
TRACK_WIDTH = 0.165   # metres (left-right wheel distance)
MAX_SPEED   = 0.5     # m/s — maximum expected linear velocity for PWM scaling
MAX_PWM     = 255


def velocity_to_pwm(velocity: float, max_speed: float) -> int:
    """Map a wheel velocity (m/s) to integer PWM in [-255, 255]."""
    pwm = int((velocity / max_speed) * MAX_PWM)
    return max(-MAX_PWM, min(MAX_PWM, pwm))


class MotorController(Node):
    """Converts Twist → skid-steer PWM, sends to Arduino, publishes topics."""

    def __init__(self):
        super().__init__('motor_controller')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('use_pid',     True)
        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        self.declare_parameter('baud_rate',   115200)
        self.declare_parameter('max_speed',   MAX_SPEED)
        self.declare_parameter('track_width', TRACK_WIDTH)

        self.use_pid     = self.get_parameter('use_pid').value
        port             = self.get_parameter('serial_port').value
        baud             = self.get_parameter('baud_rate').value
        self.max_speed   = self.get_parameter('max_speed').value
        self.track_width = self.get_parameter('track_width').value

        self.get_logger().info(
            f'Motor controller started | use_pid={self.use_pid} | '
            f'port={port} | baud={baud}')

        # ── Internal state ───────────────────────────────────────────────────
        # PWM order: [M3, M4, M2, M1]
        self._target_pwm  = [0, 0, 0, 0]   # from Twist → velocity conversion
        self._pid_pwm     = [0, 0, 0, 0]   # from /pid_output (if use_pid)
        self._lock        = threading.Lock()

        # ── Serial connection ─────────────────────────────────────────────────
        self._serial      = None
        self._port        = port
        self._baud        = baud
        self._connect_serial()

        # ── Watchdog: reconnect if serial drops ──────────────────────────────
        self._serial_thread = threading.Thread(
            target=self._serial_watchdog, daemon=True)
        self._serial_thread.start()

        # ── Subscribers ─────────────────────────────────────────────────────
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel_safe', self.cmd_callback, 10)

        if self.use_pid:
            self.pid_sub = self.create_subscription(
                Float32MultiArray, '/pid_output', self.pid_callback, 10)
            self.get_logger().info('PID mode: listening to /pid_output')
        else:
            self.get_logger().info('Direct mode: using raw Twist PWM')

        # ── Publishers ───────────────────────────────────────────────────────
        self.pwm_pub  = self.create_publisher(Int32MultiArray, '/motor_pwm',  10)
        self.sign_pub = self.create_publisher(Int32MultiArray, '/mot_sign',   10)

        # ── Timer: send serial + publish at 20 Hz ────────────────────────────
        self.timer = self.create_timer(0.05, self.send_command)

    # ────────────────────────────────────────────────────────────────────────
    # Serial helpers
    # ────────────────────────────────────────────────────────────────────────
    def _connect_serial(self):
        """Attempt to open the serial port; log result."""
        try:
            self._serial = serial.Serial(
                self._port, self._baud, timeout=1.0)
            time.sleep(2.0)   # wait for Arduino reset
            self.get_logger().info(f'Serial connected: {self._port}')
        except serial.SerialException as e:
            self._serial = None
            self.get_logger().error(f'Serial open failed: {e} – will retry')

    def _serial_watchdog(self):
        """Background thread that reconnects serial if disconnected."""
        while True:
            time.sleep(3.0)
            if self._serial is None or not self._serial.is_open:
                self.get_logger().warn('Serial disconnected – reconnecting…')
                self._connect_serial()

    def _write_serial(self, line: str):
        """Write a line to serial; handle exceptions gracefully."""
        if self._serial is None or not self._serial.is_open:
            return
        try:
            self._serial.write(line.encode('utf-8'))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write error: {e}')
            self._serial = None   # trigger reconnect

    # ────────────────────────────────────────────────────────────────────────
    # Callbacks
    # ────────────────────────────────────────────────────────────────────────
    def cmd_callback(self, msg: Twist):
        """
        Convert Twist to skid-steer wheel velocities, then to PWM.

        Skid-steer model:
          v_left  = linear.x - angular.z * (track_width / 2)
          v_right = linear.x + angular.z * (track_width / 2)

        Motor assignment:
          M3 (FL) = v_left
          M2 (BL) = v_left
          M4 (FR) = v_right
          M1 (BR) = v_right

        Right turn rule: when angular.z < 0 (CW / right turn):
          M4, M1 → positive (forward)
          M3, M2 → negative (backward)
        This emerges naturally from the formula above.
        """
        v_left  = msg.linear.x - msg.angular.z * (self.track_width / 2.0)
        v_right = msg.linear.x + msg.angular.z * (self.track_width / 2.0)

        pwm_left  = velocity_to_pwm(v_left,  self.max_speed)
        pwm_right = velocity_to_pwm(v_right, self.max_speed)

        # Order: [M3, M4, M2, M1]
        with self._lock:
            self._target_pwm = [pwm_left, pwm_right, pwm_left, pwm_right]

    def pid_callback(self, msg: Float32MultiArray):
        """
        Receive PID-corrected output when use_pid=True.
        Expected order: [M3, M4, M2, M1]
        """
        if len(msg.data) == 4:
            with self._lock:
                self._pid_pwm = [int(v) for v in msg.data]

    # ────────────────────────────────────────────────────────────────────────
    def send_command(self):
        """Build final PWM list, send to Arduino, publish topics."""
        with self._lock:
            if self.use_pid:
                pwm = list(self._pid_pwm)
            else:
                pwm = list(self._target_pwm)

        # Clamp to [-255, 255]
        pwm = [max(-MAX_PWM, min(MAX_PWM, p)) for p in pwm]

        # Direction signs: [M3, M4, M2, M1]
        signs = [1 if p > 0 else (-1 if p < 0 else 0) for p in pwm]

        # ── Serial message: "PWM3,PWM4,PWM2,PWM1\n" ──────────────────────
        serial_line = f'{pwm[0]},{pwm[1]},{pwm[2]},{pwm[3]}\n'
        self._write_serial(serial_line)

        # ── Publish /motor_pwm ────────────────────────────────────────────
        pwm_msg = Int32MultiArray()
        pwm_msg.data = pwm
        self.pwm_pub.publish(pwm_msg)

        # ── Publish /mot_sign ─────────────────────────────────────────────
        sign_msg = Int32MultiArray()
        sign_msg.data = signs
        self.sign_pub.publish(sign_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop motors on shutdown
        if node._serial and node._serial.is_open:
            node._write_serial('0,0,0,0\n')
            node._serial.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
