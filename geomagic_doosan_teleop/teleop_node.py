#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from omni_msgs.msg import OmniButtonEvent
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

class GeomagicDoosanPositionBridge(Node):
    def __init__(self):
        super().__init__('geomagic_doosan_position_bridge')

        # ---------------- Parameters ----------------
        self.declare_parameter('scale_linear', 0.6)
        self.declare_parameter('deadband', 0.002)
        self.declare_parameter('geomagic_topic', '/phantom/pose')
        self.declare_parameter('button_topic', '/phantom/button')
        self.declare_parameter('pose_target_topic', '/servo_node/pose_target')
        
        # Frames
        self.declare_parameter('robot_frame', 'base_link') # Fixed Frame (Base)
        self.declare_parameter('ee_frame', 'link_6')       # End Effector Frame (Tip)

        self.scale = self.get_parameter('scale_linear').value
        self.deadband = self.get_parameter('deadband').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value

        # ---------------- State ----------------
        self.clutch_active = False
        self.anchor_geomagic = None
        self.current_target_pose = None

        # ---------------- TF Setup (New) ----------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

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
            self.anchor_geomagic = None # Reset anchor so next pose callback initializes it
            self.get_logger().info("🟢 Clutch ENGAGED")

        elif not pressed and self.clutch_active:
            self.clutch_active = False
            self.anchor_geomagic = None
            self.get_logger().info("🔴 Clutch DISENGAGED")

    # -------------------------------------------------
    def pose_callback(self, msg):
        if not self.clutch_active:
            return

        # --- Initialization Phase ---
        # If this is the first frame after pressing the button, we need to:
        # 1. Lock the current Geomagic position (Anchor)
        # 2. Lock the current Robot position (Target Start)
        if self.anchor_geomagic is None:
            
            # Fetch the REAL robot pose from TF
            real_robot_pose = self.get_current_robot_pose()
            
            if real_robot_pose is None:
                # If we can't find the robot, cancel the clutch engagement for safety
                self.get_logger().warn("⚠️ Cannot engage: Robot transform unavailable.")
                self.clutch_active = False 
                return

            self.anchor_geomagic = msg
            self.current_target_pose = real_robot_pose
            self.get_logger().info(f"⚓ Anchor Set at Robot: [{real_robot_pose.pose.position.x:.2f}, {real_robot_pose.pose.position.y:.2f}, {real_robot_pose.pose.position.z:.2f}]")
            return

        # ---------------- Compute Hand Delta ----------------
        # How far has the haptic device moved from the anchor point?
        # In pose_callback in teleop_node.py

        # ... calculate dx, dy, dz as before ...
        dx = msg.pose.position.x - self.anchor_geomagic.pose.position.x
        dy = msg.pose.position.y - self.anchor_geomagic.pose.position.y
        dz = msg.pose.position.z - self.anchor_geomagic.pose.position.z

        # --- FIX: Convert MM to Meters ---
        # Geomagic sends mm, Robot needs meters. 
        # We also apply the user scale factor here.
        input_scale = 0.001 * self.scale  # <--- NEW SCALING

        # Apply Mapping (Geomagic -> Robot)
        self.current_target_pose.pose.position.x += -dz * input_scale *self.scale
        self.current_target_pose.pose.position.y += -dx * input_scale * self.scale
        self.current_target_pose.pose.position.z +=  dy * input_scale * self.scale

        # Apply deadband
        if abs(dx) < self.deadband: dx = 0.0
        if abs(dy) < self.deadband: dy = 0.0
        if abs(dz) < self.deadband: dz = 0.0

        if dx == 0.0 and dy == 0.0 and dz == 0.0:
            return

        # ---------------- Apply Mapping ----------------
        # Update the target pose relative to where we started
        # Mapping: Geomagic Z (depth) -> Robot X (forward)
        #          Geomagic X (right) -> Robot -Y (right)
        #          Geomagic Y (up)    -> Robot Z (up)
        
        # self.current_target_pose.pose.position.x += -dz * self.scale
        # self.current_target_pose.pose.position.y += -dx * self.scale
        # self.current_target_pose.pose.position.z +=  dy * self.scale

        # Update timestamp and publish
        self.current_target_pose.header.stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(self.current_target_pose)

    # -------------------------------------------------
    def get_current_robot_pose(self):
        """
        Queries TF2 to find where the robot's end-effector (ee_frame) 
        currently is relative to the base (robot_frame).
        """
        try:
            # Look up the transform at "Time(0)" which means "latest available"
            t = self.tf_buffer.lookup_transform(
                self.robot_frame,
                self.ee_frame,
                Time()
            )

            pose = PoseStamped()
            pose.header.frame_id = self.robot_frame
            pose.header.stamp = self.get_clock().now().to_msg()

            # Transfer translation
            pose.pose.position.x = t.transform.translation.x
            pose.pose.position.y = t.transform.translation.y
            pose.pose.position.z = t.transform.translation.z

            # Transfer rotation (Keep current orientation)
            pose.pose.orientation = t.transform.rotation

            return pose

        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().error(f"TF Lookup Error: {e}")
            return None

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