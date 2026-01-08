# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import PoseStamped, TwistStamped
# from omni_msgs.msg import OmniButtonEvent # Ensure you have this msg compiled

# class GeomagicDoosanBridge(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_bridge')

#         # --- Parameters (Loaded from YAML) ---
#         self.declare_parameter('scale_linear', 1.5)
#         self.declare_parameter('scale_angular', 0.5)
#         self.declare_parameter('deadband', 0.005) # 5mm tremor filter
#         self.declare_parameter('geomagic_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('servo_topic', '/servo_node/delta_twist_cmds')
#         self.declare_parameter('robot_frame', 'base_link') # Check your Doosan frame name

#         # --- State Variables ---
#         self.clutch_active = False
#         self.anchor_pose = None
#         self.latest_pose = None

#         # --- Setup ROS Communications ---
#         self.scale_lin = self.get_parameter('scale_linear').value
#         self.scale_ang = self.get_parameter('scale_angular').value
        
#         # Publisher to MoveIt Servo
#         self.pub_twist = self.create_publisher(
#             TwistStamped, 
#             self.get_parameter('servo_topic').value, 
#             10
#         )

#         # Subscribers
#         self.create_subscription(
#             PoseStamped, 
#             self.get_parameter('geomagic_topic').value, 
#             self.pose_callback, 
#             10
#         )
#         self.create_subscription(
#             OmniButtonEvent, 
#             self.get_parameter('button_topic').value, 
#             self.button_callback, 
#             10
#         )

#         self.get_logger().info("✅ Teleop Ready: Hold GREY button to move Robot.")

#     def button_callback(self, msg):
#         # Grey button usually acts as the "Deadman Switch" (Clutch)
#         is_pressed = (msg.grey_button == 1)

#         if is_pressed and not self.clutch_active:
#             # First press: Set the "Zero Point" (Anchor)
#             self.clutch_active = True
#             self.anchor_pose = self.latest_pose
#             self.get_logger().info("🟢 Clutch ENGAGED")
        
#         elif not is_pressed and self.clutch_active:
#             # Release: Stop robot immediately
#             self.clutch_active = False
#             self.anchor_pose = None
#             self.stop_robot()
#             self.get_logger().info("🔴 Clutch DISENGAGED")

#     def pose_callback(self, msg):
#         self.latest_pose = msg
        
#         # If button not pressed, do nothing
#         if not self.clutch_active or self.anchor_pose is None:
#             return

#         # --- 1. Calculate Error (Distance from Anchor) ---
#         # "How far have I moved my hand since pressing the button?"
#         dx = msg.pose.position.x - self.anchor_pose.pose.position.x
#         dy = msg.pose.position.y - self.anchor_pose.pose.position.y
#         dz = msg.pose.position.z - self.anchor_pose.pose.position.z

#         # --- 2. Create Twist Command ---
#         twist = TwistStamped()
#         twist.header.stamp = self.get_clock().now().to_msg()
#         twist.header.frame_id = self.get_parameter('robot_frame').value

#         # --- 3. COORDINATE MAPPING (CRITICAL) ---
#         # Map Geomagic Axes to Robot Axes. 
#         # Geomagic (Inkwell): X=Right, Y=Up, Z=Out/In
#         # Robot (Base): X=Forward, Y=Left, Z=Up
        
#         # CONFIGURATION A: "Intuitive" (Push Forward -> Robot Forward)
#         # Geomagic -Z (Pushing in) maps to Robot +X (Forward)
#         twist.twist.linear.x = -dz * self.scale_lin
        
#         # Geomagic +X (Right) maps to Robot -Y (Right)
#         twist.twist.linear.y = -dx * self.scale_lin
        
#         # Geomagic +Y (Up) maps to Robot +Z (Up)
#         twist.twist.linear.z =  dy * self.scale_lin

#         # --- 4. Deadband Filter ---
#         # If movement is tiny (hand tremor), ignore it
#         db = self.get_parameter('deadband').value
#         if abs(twist.twist.linear.x) < db: twist.twist.linear.x = 0.0
#         if abs(twist.twist.linear.y) < db: twist.twist.linear.y = 0.0
#         if abs(twist.twist.linear.z) < db: twist.twist.linear.z = 0.0

#         # --- 5. Publish ---
#         self.pub_twist.publish(twist)

#     def stop_robot(self):
#         # Publish zero velocity
#         twist = TwistStamped()
#         twist.header.stamp = self.get_clock().now().to_msg()
#         twist.header.frame_id = self.get_parameter('robot_frame').value
#         self.pub_twist.publish(twist)

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanBridge()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.stop_robot()
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from omni_msgs.msg import OmniButtonEvent
import copy

class GeomagicDoosanPositionBridge(Node):
    def __init__(self):
        super().__init__('geomagic_doosan_position_bridge')

        # ---------------- Parameters ----------------
        self.declare_parameter('scale_linear', 0.6)
        self.declare_parameter('deadband', 0.002)
        self.declare_parameter('geomagic_topic', '/phantom/pose')
        self.declare_parameter('button_topic', '/phantom/button')
        self.declare_parameter('pose_target_topic', '/servo_node/pose_target')
        self.declare_parameter('robot_frame', 'base_link')

        self.scale = self.get_parameter('scale_linear').value
        self.deadband = self.get_parameter('deadband').value

        # ---------------- State ----------------
        self.clutch_active = False
        self.anchor_geomagic = None
        self.current_target_pose = None

        # ---------------- ROS Interfaces ----------------
        self.pose_pub = self.create_publisher(
            PoseStamped,
            self.get_parameter('pose_target_topic').value,
            10
        )

        self.create_subscription(
            PoseStamped,
            self.get_parameter('geomagic_topic').value,
            self.pose_callback,
            10
        )

        self.create_subscription(
            OmniButtonEvent,
            self.get_parameter('button_topic').value,
            self.button_callback,
            10
        )

        self.get_logger().info("✅ Position Teleop Ready (Hold GREY button)")

    # -------------------------------------------------
    def button_callback(self, msg):
        pressed = (msg.grey_button == 1)

        if pressed and not self.clutch_active:
            self.clutch_active = True
            self.anchor_geomagic = None
            self.get_logger().info("🟢 Clutch ENGAGED")

        elif not pressed and self.clutch_active:
            self.clutch_active = False
            self.anchor_geomagic = None
            self.get_logger().info("🔴 Clutch DISENGAGED")

    # -------------------------------------------------
    def pose_callback(self, msg):
        if not self.clutch_active:
            return

        # First pose after clutch → set anchor
        if self.anchor_geomagic is None:
            self.anchor_geomagic = msg
            self.current_target_pose = self.get_current_robot_pose_guess()
            return

        # ---------------- Compute Hand Delta ----------------
        dx = msg.pose.position.x - self.anchor_geomagic.pose.position.x
        dy = msg.pose.position.y - self.anchor_geomagic.pose.position.y
        dz = msg.pose.position.z - self.anchor_geomagic.pose.position.z

        if abs(dx) < self.deadband: dx = 0.0
        if abs(dy) < self.deadband: dy = 0.0
        if abs(dz) < self.deadband: dz = 0.0

        if dx == dy == dz == 0.0:
            return

        # ---------------- Apply Mapping ----------------
        # Geomagic → Robot
        self.current_target_pose.pose.position.x += -dz * self.scale
        self.current_target_pose.pose.position.y += -dx * self.scale
        self.current_target_pose.pose.position.z +=  dy * self.scale

        self.current_target_pose.header.stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(self.current_target_pose)

    # -------------------------------------------------
    def get_current_robot_pose_guess(self):
        """
        In practice you should subscribe to:
        /tf OR /robot_state OR /current_pose
        For now, we initialize a neutral pose.
        """
        pose = PoseStamped()
        pose.header.frame_id = self.get_parameter('robot_frame').value
        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.0
        pose.pose.position.z = 0.5
        pose.pose.orientation.w = 1.0
        return pose


def main(args=None):
    rclpy.init(args=args)
    node = GeomagicDoosanPositionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

