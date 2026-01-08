#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import time

from dsr_msgs2.msg import SpeedlStream


class SineSpeedlPublisher(Node):
    def __init__(self):
        super().__init__('sine_speedl_publisher')

        # ---------------- Parameters ----------------
        self.declare_parameter('topic', '/dsr01/speedl_stream')
        self.declare_parameter('frequency_hz', 100.0)   # publish rate
        self.declare_parameter('sine_hz', 0.2)           # sine frequency
        self.declare_parameter('amplitude_mmps', 50.0)  # velocity amplitude

        self.pub_rate = float(self.get_parameter('frequency_hz').value)
        self.sine_freq = float(self.get_parameter('sine_hz').value)
        self.amp = float(self.get_parameter('amplitude_mmps').value)

        self.dt = 1.0 / self.pub_rate
        self.start_time = time.time()

        # ---------------- Publisher ----------------
        self.publisher = self.create_publisher(
            SpeedlStream,
            self.get_parameter('topic').value,
            10
        )

        # ---------------- Timer ----------------
        self.timer = self.create_timer(self.dt, self.timer_callback)

        self.get_logger().info(
            f"✅ Publishing sine velocity to speedl_stream | "
            f"A={self.amp} mm/s, f={self.sine_freq} Hz @ {self.pub_rate} Hz"
        )

    # ------------------------------------------------
    def timer_callback(self):
        t = time.time() - self.start_time

        # Sine wave velocity (X direction)
        vx = self.amp * math.sin(2.0 * math.pi * self.sine_freq * t)

        msg = SpeedlStream()

        # vel = [vx, vy, vz, wx, wy, wz]
        msg.vel = [# X (mm/s)
            0.0,         # Y
            0.0, 
            float(vx),        # Z
            0.0,         # Rx
            0.0,         # Ry
            0.0          # Rz
        ]

        # Acceleration limits
        msg.acc = [
            300.0,  # linear acc (mm/s^2)
            300.0   # angular acc (deg/s^2)
        ]

        msg.time = 0.0  # streaming mode

        self.publisher.publish(msg)

    # ------------------------------------------------
    def stop_robot(self):
        msg = SpeedlStream()
        msg.vel = [0.0] * 6
        msg.acc = [300.0, 300.0]
        msg.time = 0.0
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SineSpeedlPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
