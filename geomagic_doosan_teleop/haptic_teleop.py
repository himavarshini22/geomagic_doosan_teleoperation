#!/usr/bin/env python3
import rclpy
import numpy as np
import math
from rclpy.node import Node
from collections import deque

from dsr_msgs2.msg import SpeedlStream
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray
from omni_msgs.msg import OmniButtonEvent, OmniFeedback


class GeomagicDoosanHapticTeleop(Node):
    def __init__(self):
        super().__init__('geomagic_doosan_haptic_teleop')

        # ---------------- PARAMETERS ----------------
        self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
        self.declare_parameter('button_topic', '/phantom/button')
        self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')

        self.declare_parameter('tcp_force_topic', '/rt_topic/external_tcp_force')
        self.declare_parameter('phantom_force_topic', '/phantom/force_feedback')

        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('deadband_mps', 0.0005)

        self.declare_parameter('lp_cutoff_hz', 1.0)
        self.declare_parameter('ma_window', 8)

        self.declare_parameter('force_scale', 0.1)
        self.declare_parameter('max_force', 2.0)

        self.declare_parameter('acc_lin', 200.0)
        self.declare_parameter('acc_ang', 200.0)

        # ---------------- VALUES ----------------
        self.lin_scale = float(self.get_parameter('linear_scale').value)
        self.deadband = float(self.get_parameter('deadband_mps').value)
        self.force_scale = float(self.get_parameter('force_scale').value)
        self.max_force = float(self.get_parameter('max_force').value)
        self.acc_lin = float(self.get_parameter('acc_lin').value)
        self.acc_ang = float(self.get_parameter('acc_ang').value)

        # ---------------- TIMING ----------------
        self.dt = 0.01  # 100 Hz
        self.timer = self.create_timer(self.dt, self.timer_callback)

        # ---------------- FILTERS ----------------
        fc = float(self.get_parameter('lp_cutoff_hz').value)
        tau = 1.0 / (2.0 * math.pi * fc)
        self.alpha = self.dt / (tau + self.dt)

        self.ma_window = int(self.get_parameter('ma_window').value)
        self.ma_buffer = deque(maxlen=self.ma_window)

        # ---------------- STATE ----------------
        self.clutch_active = False
        self.latest_hand_pose = None
        self.prev_pose = None

        self.v_filt = np.zeros(3)
        self.latest_tcp_force = np.zeros(3)

        # ---------------- ROS INTERFACES ----------------
        self.speedl_pub = self.create_publisher(
            SpeedlStream,
            self.get_parameter('speedl_topic').value,
            10
        )

        self.force_pub = self.create_publisher(
            OmniFeedback,
            self.get_parameter('phantom_force_topic').value,
            10
        )

        self.create_subscription(
            PoseStamped,
            self.get_parameter('geomagic_pose_topic').value,
            self.pose_callback,
            10
        )

        self.create_subscription(
            OmniButtonEvent,
            self.get_parameter('button_topic').value,
            self.button_callback,
            10
        )

        self.create_subscription(
            Float32MultiArray,
            self.get_parameter('tcp_force_topic').value,
            self.tcp_force_callback,
            10
        )

        self.get_logger().info("✅ Doosan–Geomagic haptic teleop READY")

    # ------------------------------------------------
    def button_callback(self, msg):
        pressed = (msg.grey_button == 1)

        if pressed and not self.clutch_active:
            self.clutch_active = True
            self.prev_pose = self.latest_hand_pose
            self.v_filt[:] = 0.0
            self.ma_buffer.clear()
            self.get_logger().info("🟢 Clutch ENGAGED")

        elif not pressed and self.clutch_active:
            self.clutch_active = False
            self.publish_stop()
            self.publish_zero_force()
            self.get_logger().info("🔴 Clutch DISENGAGED")

    # ------------------------------------------------
    def pose_callback(self, msg):
        self.latest_hand_pose = msg

    # ------------------------------------------------
    def tcp_force_callback(self, msg):
        if len(msg.data) >= 3:
            self.latest_tcp_force = np.array(msg.data[:3])
        else:
            self.latest_tcp_force[:] = 0.0

    # ------------------------------------------------
    def timer_callback(self):
        if not self.clutch_active or self.latest_hand_pose is None or self.prev_pose is None:
            return

        cp = self.latest_hand_pose.pose.position
        pp = self.prev_pose.pose.position

        raw_v = np.array([
            -(cp.x - pp.x) / self.dt,
            -(cp.y - pp.y) / self.dt,
            (cp.z - pp.z) / self.dt
        ]) * self.lin_scale

        self.prev_pose = self.latest_hand_pose

        raw_v[np.abs(raw_v) < self.deadband] = 0.0
        self.v_filt += self.alpha * (raw_v - self.v_filt)

        self.ma_buffer.append(self.v_filt.copy())
        v_out = np.mean(self.ma_buffer, axis=0)

        # ---------- SPEEDL ----------
        cmd = SpeedlStream()
        cmd.vel = [
            float(v_out[0] * 1000.0),
            float(v_out[1] * 1000.0),
            float(v_out[2] * 1000.0),
            0.0, 0.0, 0.0
        ]
        cmd.acc = [self.acc_lin, self.acc_ang]
        cmd.time = 0.0
        self.speedl_pub.publish(cmd)

        # ---------- FORCE FEEDBACK ----------
        f = self.force_scale * self.latest_tcp_force
        f = np.clip(f, -self.max_force, self.max_force)

        fb = OmniFeedback()
        fb.force.x = float(f[0])
        fb.force.y = float(f[1])
        fb.force.z = float(f[2])

        # Position field must exist
        fb.position.x = 0.0
        fb.position.y = 0.0
        fb.position.z = 0.0

        self.force_pub.publish(fb)

    # ------------------------------------------------
    def publish_stop(self):
        msg = SpeedlStream()
        msg.vel = [0.0] * 6
        msg.acc = [self.acc_lin, self.acc_ang]
        msg.time = 0.0
        self.speedl_pub.publish(msg)

    # ------------------------------------------------
    def publish_zero_force(self):
        fb = OmniFeedback()
        fb.force.x = 0.0
        fb.force.y = 0.0
        fb.force.z = 0.0
        fb.position.x = 0.0
        fb.position.y = 0.0
        fb.position.z = 0.0
        self.force_pub.publish(fb)


# ===================================================
def main(args=None):
    rclpy.init(args=args)
    node = GeomagicDoosanHapticTeleop()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.publish_zero_force()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
