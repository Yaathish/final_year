#!/usr/bin/env python3
"""
encoder_node.py
---------------
Wheel encoder node for 4-wheel skid steer robot.

Reads quadrature encoder pulses via GPIO interrupts on Raspberry Pi 5 and
publishes measured wheel velocities.

GPIO pin mapping (BCM numbering):
  GPIO 16 → M3 (Front Left)
  GPIO 23 → M4 (Front Right)
  GPIO 24 → M2 (Back Left)
  GPIO 25 → M1 (Back Right)

Subscriptions:
  /mot_sign   (std_msgs/Int32MultiArray)   – motor direction signs [M3,M4,M2,M1]

Publications:
  /enc_val    (std_msgs/Float32MultiArray) – wheel velocities m/s [M3,M4,M2,M1]

Velocity formula:
  velocity = sign × (π × diameter × pulses) / (PPR × dt)

Parameters:
  wheel_diameter  (float, default: 0.064 m)
  ppr             (int,   default: 20)      – pulses per revolution
  publish_period  (float, default: 0.03 s)  – 30 ms publish interval
  gpio_pins       (list,  default: [16,23,24,25]) – BCM pin numbers [M3,M4,M2,M1]
"""

import math
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32MultiArray

# ─── Try to import GPIO library (falls back gracefully on non-Pi hosts) ─────
try:
    import RPi.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False


# ─── Robot / encoder constants ───────────────────────────────────────────────
WHEEL_DIAMETER = 0.064   # metres
PPR            = 20      # pulses per revolution (single channel)
PUBLISH_PERIOD = 0.030   # seconds (30 ms)
GPIO_PINS      = [16, 23, 24, 25]   # BCM: [M3, M4, M2, M1]


class EncoderNode(Node):
    """Reads GPIO encoder pulses and publishes wheel velocities."""

    def __init__(self):
        super().__init__('encoder_node')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('wheel_diameter', WHEEL_DIAMETER)
        self.declare_parameter('ppr',            PPR)
        self.declare_parameter('publish_period', PUBLISH_PERIOD)
        self.declare_parameter('gpio_pins',      GPIO_PINS)

        self.diameter = self.get_parameter('wheel_diameter').value
        self.ppr      = self.get_parameter('ppr').value
        self.period   = self.get_parameter('publish_period').value
        self.pins     = self.get_parameter('gpio_pins').value

        # ── State (one entry per wheel, order: M3, M4, M2, M1) ─────────────
        self._pulse_count = [0, 0, 0, 0]
        self._signs       = [1, 1, 1, 1]   # updated from /mot_sign
        self._last_time   = time.monotonic()
        self._lock        = threading.Lock()

        # ── GPIO setup ────────────────────────────────────────────────────────
        if GPIO_AVAILABLE:
            GPIO.setmode(GPIO.BCM)
            for idx, pin in enumerate(self.pins):
                GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
                # Closure captures idx correctly via default argument
                GPIO.add_event_detect(
                    pin,
                    GPIO.RISING,
                    callback=self._make_callback(idx))
            self.get_logger().info(
                f'GPIO interrupts set up on pins {self.pins}')
        else:
            self.get_logger().warn(
                'RPi.GPIO not available – encoder counts will be zero. '
                'Install with: pip3 install RPi.GPIO')

        # ── Subscriber ───────────────────────────────────────────────────────
        self.sign_sub = self.create_subscription(
            Int32MultiArray, '/mot_sign', self.sign_callback, 10)

        # ── Publisher ────────────────────────────────────────────────────────
        self.vel_pub = self.create_publisher(Float32MultiArray, '/enc_val', 10)

        # ── Timer: publish every 30 ms ────────────────────────────────────────
        self.timer = self.create_timer(self.period, self.publish_velocities)

        self.get_logger().info(
            f'Encoder node started | wheel_d={self.diameter} m | '
            f'PPR={self.ppr} | period={self.period*1000:.0f} ms')

    # ────────────────────────────────────────────────────────────────────────
    def _make_callback(self, idx):
        """Return a GPIO callback closure for wheel index `idx`."""
        def _cb(channel):
            with self._lock:
                self._pulse_count[idx] += 1
        return _cb

    # ────────────────────────────────────────────────────────────────────────
    def sign_callback(self, msg: Int32MultiArray):
        """Update direction signs from /mot_sign. Order: [M3,M4,M2,M1]."""
        if len(msg.data) == 4:
            with self._lock:
                self._signs = list(msg.data)

    # ────────────────────────────────────────────────────────────────────────
    def publish_velocities(self):
        """
        Snapshot pulse counts, compute velocities, reset counters, publish.

        velocity[i] = sign[i] × (π × diameter × pulses[i]) / (PPR × dt)
        """
        now = time.monotonic()

        with self._lock:
            pulses = list(self._pulse_count)
            signs  = list(self._signs)
            self._pulse_count = [0, 0, 0, 0]   # reset accumulators

        dt = now - self._last_time
        self._last_time = now

        if dt <= 0.0:
            return

        velocities = []
        for i in range(4):
            vel = signs[i] * (math.pi * self.diameter * pulses[i]) / (self.ppr * dt)
            velocities.append(float(vel))

        msg = Float32MultiArray()
        msg.data = velocities
        self.vel_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if GPIO_AVAILABLE:
            GPIO.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
