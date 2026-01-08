# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from omni_msgs.msg import OmniFeedback, OmniButtonEvent

# class ConstantForceToTouch(Node):
#     def __init__(self):
#         super().__init__("constant_force_to_touch")

#         # Topics (match your setup)
#         self.declare_parameter("feedback_topic", "/phantom/force_feedback")
#         self.declare_parameter("button_topic", "/phantom/button")

#         # Force settings (N-ish; depends on driver scaling)
#         self.declare_parameter("fx", 0.0)
#         self.declare_parameter("fy", 0.0)
#         self.declare_parameter("fz", 0.0)

#         # Publishing rate
#         self.declare_parameter("rate_hz", 200.0)

#         # Safety / behavior
#         self.declare_parameter("require_button", True)   # only output when grey button pressed
#         self.declare_parameter("invert_x", False)
#         self.declare_parameter("invert_y", False)
#         self.declare_parameter("invert_z", False)

#         self.feedback_topic = str(self.get_parameter("feedback_topic").value)
#         self.button_topic = str(self.get_parameter("button_topic").value)

#         self.fx = float(self.get_parameter("fx").value)
#         self.fy = float(self.get_parameter("fy").value)
#         self.fz = float(self.get_parameter("fz").value)

#         self.rate_hz = float(self.get_parameter("rate_hz").value)
#         self.require_button = bool(self.get_parameter("require_button").value)

#         self.invx = bool(self.get_parameter("invert_x").value)
#         self.invy = bool(self.get_parameter("invert_y").value)
#         self.invz = bool(self.get_parameter("invert_z").value)

#         self.movement_active = (not self.require_button)

#         self.pub = self.create_publisher(OmniFeedback, self.feedback_topic, 10)
#         self.sub_btn = self.create_subscription(OmniButtonEvent, self.button_topic, self.button_cb, 10)

#         period = 1.0 / max(1.0, self.rate_hz)
#         self.timer = self.create_timer(period, self.timer_cb)

#         self.get_logger().info(
#             f"Publishing constant force to {self.feedback_topic} at {self.rate_hz} Hz | "
#             f"require_button={self.require_button} | force=[{self.fx},{self.fy},{self.fz}]"
#         )

#     def button_cb(self, msg: OmniButtonEvent):
#         # your system uses grey_button
#         if self.require_button:
#             self.movement_active = (msg.grey_button == 1)

#     def timer_cb(self):
#         fb = OmniFeedback()

#         # default: zero
#         fx, fy, fz = 0.0, 0.0, 0.0

#         if self.movement_active:
#             fx, fy, fz = self.fx, self.fy, self.fz
#             if self.invx: fx *= -1.0
#             if self.invy: fy *= -1.0
#             if self.invz: fz *= -1.0

#         fb.force.x = float(fx)
#         fb.force.y = float(fy)
#         fb.force.z = float(fz)

#         # Some drivers ignore this; safe to keep at 0
#         fb.position.x = 0.0
#         fb.position.y = 0.0
#         fb.position.z = 0.0

#         self.pub.publish(fb)

# def main():
#     rclpy.init()
#     node = ConstantForceToTouch()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         # publish one last zero to stop force
#         fb = OmniFeedback()
#         fb.force.x = fb.force.y = fb.force.z = 0.0
#         fb.position.x = fb.position.y = fb.position.z = 0.0
#         node.pub.publish(fb)
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == "__main__":
#     main()

#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node

from omni_msgs.msg import OmniState, OmniFeedback, OmniButtonEvent


def clamp_norm(v, max_norm):
    n = np.linalg.norm(v)
    if n < 1e-9:
        return v
    return v if n <= max_norm else v * (max_norm / n)


class PhantomStiffnessController(Node):
    def __init__(self):
        super().__init__("phantom_stiffness_controller")

        # ---------------- PARAMETERS ----------------
        self.declare_parameter("state_topic", "/phantom/state")
        self.declare_parameter("button_topic", "/phantom/button")
        self.declare_parameter("feedback_topic", "/phantom/force_feedback")

        # Spring–damper gains
        self.declare_parameter("K", 120.0)      # stiffness [N/m]
        self.declare_parameter("B", 3.0)        # damping [N·s/m]
        self.declare_parameter("max_force", 6.0)  # safety clamp [N]

        # Behavior
        self.declare_parameter("require_button", True)  # grey button deadman
        self.declare_parameter("rate_hz", 1000.0)       # haptics rate

        # ---------------- LOAD ----------------
        self.K = float(self.get_parameter("K").value)
        self.B = float(self.get_parameter("B").value)
        self.max_force = float(self.get_parameter("max_force").value)

        self.require_button = bool(self.get_parameter("require_button").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)

        # ---------------- STATE ----------------
        self.anchor = None
        self.movement_active = not self.require_button
        self.latest_state = None

        # ---------------- ROS ----------------
        self.pub = self.create_publisher(
            OmniFeedback,
            self.get_parameter("feedback_topic").value,
            10
        )

        self.create_subscription(
            OmniState,
            self.get_parameter("state_topic").value,
            self.state_cb,
            10
        )

        self.create_subscription(
            OmniButtonEvent,
            self.get_parameter("button_topic").value,
            self.button_cb,
            10
        )

        period = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(period, self.control_loop)

        self.get_logger().info(
            f"🟢 Phantom stiffness ON | K={self.K} N/m | B={self.B} Ns/m | maxF={self.max_force}"
        )

    # ------------------------------------------------
    def button_cb(self, msg: OmniButtonEvent):
        pressed = (msg.grey_button == 1)

        if not self.require_button:
            return

        if pressed and not self.movement_active:
            # Engage stiffness, lock anchor
            if self.latest_state is not None:
                p = self.latest_state.pose.position
                self.anchor = np.array([p.x, p.y, p.z], dtype=float)
                self.movement_active = True
                self.get_logger().info("🟢 Stiffness ENGAGED (anchor locked)")

        if (not pressed) and self.movement_active:
            # Release stiffness
            self.movement_active = False
            self.anchor = None
            self.publish_zero_force()
            self.get_logger().info("🔴 Stiffness RELEASED")

    # ------------------------------------------------
    def state_cb(self, msg: OmniState):
        self.latest_state = msg

    # ------------------------------------------------
    def control_loop(self):
        if self.latest_state is None:
            return

        if self.require_button and not self.movement_active:
            return

        # Current position & velocity
        p = self.latest_state.pose.position
        v = self.latest_state.velocity

        x = np.array([p.x, p.y, p.z], dtype=float)
        xd = np.array([v.x, v.y, v.z], dtype=float)

        # Initialize anchor if needed
        if self.anchor is None:
            self.anchor = x.copy()

        # Spring–damper law
        F = self.K * (self.anchor - x) - self.B * xd

        # Safety clamp
        F = clamp_norm(F, self.max_force)

        # Publish feedback
        fb = OmniFeedback()
        fb.force.x = float(F[0])
        fb.force.y = float(F[1])
        fb.force.z = float(F[2])

        # Fill anchor (some drivers use this)
        fb.position.x = float(self.anchor[0])
        fb.position.y = float(self.anchor[1])
        fb.position.z = float(self.anchor[2])

        self.pub.publish(fb)

    # ------------------------------------------------
    def publish_zero_force(self):
        fb = OmniFeedback()
        fb.force.x = fb.force.y = fb.force.z = 0.0
        fb.position.x = fb.position.y = fb.position.z = 0.0
        self.pub.publish(fb)


def main():
    rclpy.init()
    node = PhantomStiffnessController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero_force()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
