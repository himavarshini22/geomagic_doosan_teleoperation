# velocity control without orientation
# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from dsr_msgs2.msg import SpeedlStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent

# class GeomagicDoosanMimic(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_mimic')

#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')
        
#         # 1.0 = Exact mimic (Hand moves 10cm -> Robot moves 10cm)
#         # 2.0 = Robot moves 2x faster/further than hand
#         self.declare_parameter('scale', 1.0)   

#         self.scale = self.get_parameter('scale').value

#         # State
#         self.clutch_active = False
#         self.latest_hand_pose = None
#         self.prev_timer_pose = None # Position at the LAST timer tick

#         # Publisher
#         self.speedl_pub = self.create_publisher(
#             SpeedlStream,
#             self.get_parameter('speedl_topic').value,
#             10
#         )

#         # Subscribers
#         self.create_subscription(PoseStamped, self.get_parameter('geomagic_pose_topic').value, self.pose_callback, 10)
#         self.create_subscription(OmniButtonEvent, self.get_parameter('button_topic').value, self.button_callback, 10)

#         # Timer: Runs at 100Hz (0.01 seconds)
#         # This defines our "dt" for velocity calculation
#         self.dt = 0.01 
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         self.get_logger().info("✅ 1:1 Mimic Mode Ready")

#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)
#         if pressed and not self.clutch_active:
#             self.clutch_active = True
#             # Reset the "previous" pose so we don't jump
#             self.prev_timer_pose = self.latest_hand_pose 
#             self.get_logger().info("🟢 Connected")
#         elif not pressed and self.clutch_active:
#             self.clutch_active = False
#             self.publish_stop()
#             self.get_logger().info("🔴 Disconnected")

#     def pose_callback(self, msg):
#         # Just store the latest position. 
#         # We do math in the timer to ensure constant time intervals.
#         self.latest_hand_pose = msg

#     def timer_callback(self):
#         if not self.clutch_active or self.latest_hand_pose is None or self.prev_timer_pose is None:
#             # If unconnected, just send stop commands to keep safety happy
#             if self.clutch_active: 
#                 self.publish_stop()
#             return

#         # 1. Calculate Distance Moved (Meters)
#         # Note: Doosan Frame (X=Forward, Y=Left, Z=Up)
#         # Geomagic Frame (Z=Forward, X=Right, Y=Up)
        
#         dx_hand = self.latest_hand_pose.pose.position.x - self.prev_timer_pose.pose.position.x
#         dy_hand = self.latest_hand_pose.pose.position.y - self.prev_timer_pose.pose.position.y
#         dz_hand = self.latest_hand_pose.pose.position.z - self.prev_timer_pose.pose.position.z

#         # Update previous for next loop
#         self.prev_timer_pose = self.latest_hand_pose

#         # 2. Map Axes (Geomagic -> Robot)
#         # Hand Right (-X) -> Robot Right (-Y)
#         # Hand Up (+Y)    -> Robot Up (+Z)
#         # Hand Forward (-Z) -> Robot Forward (+X)
        
#         move_x =  dx_hand * self.scale
#         move_y =  dy_hand * self.scale
#         move_z =  dz_hand * self.scale

#         # 3. Calculate Velocity (Distance / Time)
#         # Units: Meters / Second
#         vx_mps = move_x / self.dt
#         vy_mps = move_y / self.dt
#         vz_mps = move_z / self.dt

#         # 4. Convert to Doosan Units (mm/s)
#         msg = SpeedlStream()
#         msg.vel = [
#             vx_mps * 1000.0,
#             vy_mps * 1000.0,
#             vz_mps * 1000.0,
#             0.0, 0.0, 0.0
#         ]
        
#         # High accel ensures robot reacts INSTANTLY to speed changes
#         msg.acc = [500.0, 500.0] 
#         msg.time = 0.0 

#         self.speedl_pub.publish(msg)

#     def publish_stop(self):
#         msg = SpeedlStream()
#         msg.vel = [0.0] * 6
#         msg.acc = [500.0, 500.0]
#         msg.time = 0.0
#         self.speedl_pub.publish(msg)

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanMimic()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.publish_stop()
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

# velocity control with orientation
# #!/usr/bin/env python3
# import rclpy
# import numpy as np
# import math
# from rclpy.node import Node
# from dsr_msgs2.msg import SpeedlStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent

# class GeomagicDoosanMimic6D(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_mimic_6d')

#         # ---------------- PARAMETERS ----------------
#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')
        
#         # SCALING
#         # 1.0 = 1:1 movement. 
#         # Increase linear_scale > 1.0 to make robot faster than hand.
#         self.declare_parameter('linear_scale', 1.0) 
#         self.declare_parameter('angular_scale', 1.0) 

#         self.lin_scale = self.get_parameter('linear_scale').value
#         self.ang_scale = self.get_parameter('angular_scale').value

#         # ---------------- STATE ----------------
#         self.clutch_active = False
#         self.latest_hand_pose = None
#         self.prev_timer_pose = None 
        
#         # Store previous quaternion for angular velocity calculation
#         # [x, y, z, w]
#         self.prev_quat = np.array([0.0, 0.0, 0.0, 1.0])

#         # ---------------- PUBLISHERS ----------------
#         self.speedl_pub = self.create_publisher(
#             SpeedlStream,
#             self.get_parameter('speedl_topic').value,
#             10
#         )

#         # ---------------- SUBSCRIBERS ----------------
#         self.create_subscription(PoseStamped, self.get_parameter('geomagic_pose_topic').value, self.pose_callback, 10)
#         self.create_subscription(OmniButtonEvent, self.get_parameter('button_topic').value, self.button_callback, 10)

#         # ---------------- TIMER (100Hz) ----------------
#         # 100Hz = 0.01s. This is fast enough for smooth control.
#         self.dt = 0.01 
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         self.get_logger().info("✅ 6-DOF Mimic Mode Ready")
#         self.get_logger().info("   Linear Scale: %.2f | Ang Scale: %.2f" % (self.lin_scale, self.ang_scale))

#     # ------------------------------------------------
#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)
#         if pressed and not self.clutch_active:
#             self.clutch_active = True
#             # Reset previous pose to avoid jumps on engage
#             self.prev_timer_pose = self.latest_hand_pose
#             if self.latest_hand_pose:
#                 self.prev_quat = np.array([
#                     self.latest_hand_pose.pose.orientation.x,
#                     self.latest_hand_pose.pose.orientation.y,
#                     self.latest_hand_pose.pose.orientation.z,
#                     self.latest_hand_pose.pose.orientation.w
#                 ])
#             self.get_logger().info("🟢 Connected (6D Control)")
            
#         elif not pressed and self.clutch_active:
#             self.clutch_active = False
#             self.publish_stop()
#             self.get_logger().info("🔴 Disconnected")

#     def pose_callback(self, msg):
#         self.latest_hand_pose = msg

#     # ------------------------------------------------
#     def timer_callback(self):
#         if not self.clutch_active or self.latest_hand_pose is None or self.prev_timer_pose is None:
#             if self.clutch_active: self.publish_stop()
#             return

#         # --- 1. LINEAR VELOCITY ---
#         # Get current pos
#         curr_p = self.latest_hand_pose.pose.position
#         prev_p = self.prev_timer_pose.pose.position
        
#         # Calculate Delta (Geomagic Frame)
#         dx = curr_p.x - prev_p.x
#         dy = curr_p.y - prev_p.y
#         dz = curr_p.z - prev_p.z

#         # Velocity = Delta / Time
#         v_x = dx / self.dt
#         v_y = dy / self.dt
#         v_z = dz / self.dt

#         # --- 2. ANGULAR VELOCITY (Quaternion Diff) ---
#         # Current Quaternion [x, y, z, w]
#         curr_q = np.array([
#             self.latest_hand_pose.pose.orientation.x,
#             self.latest_hand_pose.pose.orientation.y,
#             self.latest_hand_pose.pose.orientation.z,
#             self.latest_hand_pose.pose.orientation.w
#         ])

#         # Compute Relative Rotation: q_diff = q_curr * q_prev_inverse
#         # This tells us "how much we rotated" since the last tick
#         q_inv = np.array([-self.prev_quat[0], -self.prev_quat[1], -self.prev_quat[2], self.prev_quat[3]])
#         q_diff = self.quaternion_multiply(curr_q, q_inv)

#         # Convert to Axis-Angle velocity (rad/s)
#         # Angle = 2 * acos(w)
#         # Axis = [x, y, z] / sin(angle/2)
#         # For small angles (high speed loop), approximation: 
#         # omega = 2 * [x, y, z] / dt  (if w is close to 1)
        
#         # Safety check for w > 1.0 (numerical error)
#         if q_diff[3] > 1.0: q_diff[3] = 1.0
#         if q_diff[3] < -1.0: q_diff[3] = -1.0
        
#         theta = 2 * math.acos(q_diff[3])
#         if theta > 1e-6:
#             scale = theta / math.sin(theta/2)
#             axis = q_diff[:3] * scale
#             # Angular velocity vector
#             w_x = (axis[0] / self.dt) 
#             w_y = (axis[1] / self.dt)
#             w_z = (axis[2] / self.dt)
#         else:
#             w_x = w_y = w_z = 0.0

#         # Update History
#         self.prev_timer_pose = self.latest_hand_pose
#         self.prev_quat = curr_q

#         # --- 3. MAPPING (Geomagic -> Doosan) ---
#         # Linear Mapping (Verified):
#         # Geomagic Z (Out) -> Robot X (Fwd)   =>  vel_x = -v_z
#         # Geomagic X (Right)-> Robot -Y (Right)=>  vel_y = -v_x
#         # Geomagic Y (Up)   -> Robot Z (Up)    =>  vel_z =  v_y
        
#         cmd_vx = v_x * self.lin_scale
#         cmd_vy = v_y * self.lin_scale
#         cmd_vz =  v_z * self.lin_scale

#         # Angular Mapping:
#         # We assume the rotation frame follows the translation frame logic
#         cmd_wx = w_x * self.ang_scale
#         cmd_wy = w_y * self.ang_scale
#         cmd_wz = w_z * self.ang_scale

#         # --- 4. CONSTRUCT MESSAGE ---
#         msg = SpeedlStream()
        
#         # Doosan Units:
#         # Linear: mm/s
#         # Angular: deg/s (Usually! Check your specific model manual, but standard is deg/s)
        
#         # msg.vel = [
#         #     cmd_vx * 1000.0,          # m/s -> mm/s
#         #     cmd_vy * 1000.0, 
#         #     cmd_vz * 1000.0, 
#         #     math.degrees(cmd_wx),     # rad/s -> deg/s
#         #     math.degrees(cmd_wy), 
#         #     math.degrees(cmd_wz)
#         # ]
#         msg.vel = [
#             cmd_vx * 1000.0,          # m/s -> mm/s
#             cmd_vy * 1000.0, 
#             cmd_vz * 1000.0, 
#             0.0,
#             0.0,
#             0.0
#         ]

#         # ACCELERATION
#         # High value = Less Latency. 
#         # If it feels "draggy", increase this. If it vibrates, decrease.
#         msg.acc = [800.0, 800.0] 
#         msg.time = 0.0 

#         self.speedl_pub.publish(msg)

#     def publish_stop(self):
#         msg = SpeedlStream()
#         msg.vel = [0.0] * 6
#         msg.acc = [800.0, 800.0]
#         msg.time = 0.0
#         self.speedl_pub.publish(msg)

#     # Helper: Hamilton Product
#     def quaternion_multiply(self, q1, q2):
#         x1, y1, z1, w1 = q1
#         x2, y2, z2, w2 = q2
#         return np.array([
#             w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
#             w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
#             w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
#             w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
#         ])

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanMimic6D()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.publish_stop()
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

#position control
# #!/usr/bin/env python3
# import rclpy
# import numpy as np
# import collections
# import math
# from rclpy.node import Node
# from rclpy.time import Time
# from dsr_msgs2.msg import ServolStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent
# from tf2_ros import Buffer, TransformListener

# class GeomagicDirectSilent(Node):
#     def __init__(self):
#         super().__init__('geomagic_direct_silent')

#         # ---------------- PARAMETERS ----------------
#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('servol_topic', '/dsr01/servol_stream')
#         self.declare_parameter('base_frame', 'base_link')
#         self.declare_parameter('tool_frame', 'link_6') 
#         self.declare_parameter('linear_scale', 1.0)
        
#         # FILTER SETTINGS (The Silencer)
#         # 10 samples = Very smooth/silent. 
#         # Decrease to 5 if it feels too "heavy".
#         self.window_size = 1

#         self.lin_scale = self.get_parameter('linear_scale').value

#         # ---------------- STATE ----------------
#         self.clutch_active = False
#         self.hand_start_pose = None
#         self.robot_start_pos = None 
#         self.robot_start_rot = None 

#         self.curr_robot_pos = np.zeros(3)
#         self.curr_robot_rot = np.zeros(3)

#         # Filters (Queues to store history)
#         self.filter_x = collections.deque(maxlen=self.window_size)
#         self.filter_y = collections.deque(maxlen=self.window_size)
#         self.filter_z = collections.deque(maxlen=self.window_size)

#         # ---------------- TF ----------------
#         self.tf_buffer = Buffer()
#         self.tf_listener = TransformListener(self.tf_buffer, self)

#         # ---------------- PUBS/SUBS ----------------
#         self.servol_pub = self.create_publisher(ServolStream, self.get_parameter('servol_topic').value, 10)
#         self.create_subscription(PoseStamped, self.get_parameter('geomagic_pose_topic').value, self.pose_callback, 10)
#         self.create_subscription(OmniButtonEvent, self.get_parameter('button_topic').value, self.button_callback, 10)

#         # Timer (50Hz) - Optimal for Position Control smoothness
#         self.dt = 0.01 
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         self.get_logger().info("✅ Direct 1:1 Silent Mode Ready")

#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)
#         if pressed and not self.clutch_active:
#             if self.update_robot_state():
#                 self.clutch_active = True
#                 self.hand_start_pose = self.latest_hand_pose
#                 self.robot_start_pos = self.curr_robot_pos.copy()
#                 self.robot_start_rot = self.curr_robot_rot.copy()
                
#                 # Fill filter with current robot position (prevents startup jump)
#                 self.filter_x.clear()
#                 self.filter_y.clear()
#                 self.filter_z.clear()
#                 for _ in range(self.window_size):
#                     self.filter_x.append(self.robot_start_pos[0])
#                     self.filter_y.append(self.robot_start_pos[1])
#                     self.filter_z.append(self.robot_start_pos[2])

#                 self.get_logger().info("🟢 Clutch ENGAGED")
#         elif not pressed and self.clutch_active:
#             self.clutch_active = False
#             self.get_logger().info("🔴 Clutch DISENGAGED")

#     def pose_callback(self, msg):
#         self.latest_hand_pose = msg

#     def update_robot_state(self):
#         try:
#             t = self.tf_buffer.lookup_transform(
#                 self.get_parameter('base_frame').value,
#                 self.get_parameter('tool_frame').value,
#                 Time()
#             )
#             self.curr_robot_pos = np.array([
#                 t.transform.translation.x * 1000.0, 
#                 t.transform.translation.y * 1000.0, 
#                 t.transform.translation.z * 1000.0
#             ])
#             q = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
#             self.curr_robot_rot = self.quat_to_euler_zyz_deg(q)
#             return True
#         except Exception:
#             return False

#     def timer_callback(self):
#         if not self.clutch_active or self.hand_start_pose is None:
#             return

#         # 1. Calculate Raw Hand Delta (Meters)
#         curr_h = self.latest_hand_pose.pose.position
#         start_h = self.hand_start_pose.pose.position
        
#         # 2. DIRECT MAPPING (X->X, Y->Y, Z->Z)
#         # We multiply by 1000.0 to convert Meters -> MM
#         rob_dx = (curr_h.x - start_h.x) * self.lin_scale * 1000.0
#         rob_dy = (curr_h.y - start_h.y) * self.lin_scale * 1000.0
#         rob_dz = (curr_h.z - start_h.z) * self.lin_scale * 1000.0

#         # 3. Add to Start Position
#         raw_target_x = self.robot_start_pos[0] + rob_dx
#         raw_target_y = self.robot_start_pos[1] + rob_dy
#         raw_target_z = self.robot_start_pos[2] + rob_dz

#         # 4. MOVING AVERAGE FILTER (The Silencer)
#         self.filter_x.append(raw_target_x)
#         self.filter_y.append(raw_target_y)
#         self.filter_z.append(raw_target_z)

#         # Average the last 10 points
#         smooth_x = sum(self.filter_x) / len(self.filter_x)
#         smooth_y = sum(self.filter_y) / len(self.filter_y)
#         smooth_z = sum(self.filter_z) / len(self.filter_z)

#         # 5. Publish Smoothed Target
#         msg = ServolStream()
#         msg.pos = [
#             smooth_x, 
#             smooth_y, 
#             smooth_z, 
#             0.0,
#             0.0,
#             0.0
#         ]
        
#         # Low limits for silent operation
#         msg.vel = [400.0, 400.0] 
#         msg.acc = [150.0, 150.0]  # Low accel = quiet gears
#         msg.time = 0.0 

#         self.servol_pub.publish(msg)

#     def quat_to_euler_zyz_deg(self, q):
#         # Doosan ZYZ Conversion
#         x, y, z, w = q
#         R00 = 1 - 2*y*y - 2*z*z
#         R01 = 2*x*y - 2*z*w
#         R02 = 2*x*z + 2*y*w
#         R10 = 2*x*y + 2*z*w
#         R12 = 2*y*z - 2*x*w
#         R20 = 2*x*z - 2*y*w
#         R21 = 2*y*z + 2*x*w
#         R22 = 1 - 2*x*x - 2*y*y

#         if R22 < 0.99999 and R22 > -0.99999:
#             theta = math.acos(R22)
#             phi = math.atan2(R12, R02)
#             psi = math.atan2(R21, -R20)
#         else:
#             theta = 0
#             phi = math.atan2(R10, R00)
#             psi = 0
            
#         return np.array([math.degrees(phi), math.degrees(theta), math.degrees(psi)])

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDirectSilent()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

#velocity control with moving average filter
# #!/usr/bin/env python3
# import rclpy
# import numpy as np
# import math
# import matplotlib.pyplot as plt
# from collections import deque
# from rclpy.node import Node
# from dsr_msgs2.msg import SpeedlStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent

# class GeomagicDoosanFilteredPlot(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_filtered_plot')

#         # ---------------- PARAMETERS ----------------
#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')
#         self.declare_parameter('linear_scale', 1.0) 
#         self.declare_parameter('angular_scale', 1.0) 
        
#         # FILTER PARAMETER
#         # Window size 10 @ 100Hz = 0.1s latency (Very smooth)
#         # Window size 5  @ 100Hz = 0.05s latency (More responsive, more noise)
#         self.window_size = 50

#         self.lin_scale = self.get_parameter('linear_scale').value
#         self.ang_scale = self.get_parameter('angular_scale').value

#         # ---------------- STATE ----------------
#         self.clutch_active = False
#         self.latest_hand_pose = None
#         self.prev_timer_pose = None 
#         self.prev_quat = np.array([0.0, 0.0, 0.0, 1.0])

#         # ---------------- FILTERS (DEQUES) ----------------
#         self.q_vx = deque(maxlen=self.window_size)
#         self.q_vy = deque(maxlen=self.window_size)
#         self.q_vz = deque(maxlen=self.window_size)
        
#         # ---------------- PLOTTING DATA STORAGE ----------------
#         self.history_raw = []    # Stores [vx, vy, vz]
#         self.history_smooth = [] # Stores [vx, vy, vz]

#         # ---------------- ROS SETUP ----------------
#         self.speedl_pub = self.create_publisher(
#             SpeedlStream,
#             self.get_parameter('speedl_topic').value,
#             10
#         )

#         self.create_subscription(PoseStamped, self.get_parameter('geomagic_pose_topic').value, self.pose_callback, 10)
#         self.create_subscription(OmniButtonEvent, self.get_parameter('button_topic').value, self.button_callback, 10)

#         # 100Hz Timer
#         self.dt = 0.01 
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         self.get_logger().info("✅ Filtered SpeedL Ready (Window Size: %d)" % self.window_size)
#         self.get_logger().info("   Run the robot, then CTRL+C to see the plots!")
#         print(self.window_size)

#     # ------------------------------------------------
#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)
#         if pressed and not self.clutch_active:
#             self.clutch_active = True
#             self.prev_timer_pose = self.latest_hand_pose
#             if self.latest_hand_pose:
#                 self.prev_quat = np.array([
#                     self.latest_hand_pose.pose.orientation.x,
#                     self.latest_hand_pose.pose.orientation.y,
#                     self.latest_hand_pose.pose.orientation.z,
#                     self.latest_hand_pose.pose.orientation.w
#                 ])
            
#             # Reset Filters on engage to prevent jumps
#             self.q_vx.clear()
#             self.q_vy.clear()
#             self.q_vz.clear()
            
#             self.get_logger().info("🟢 Connected")
            
#         elif not pressed and self.clutch_active:
#             self.clutch_active = False
#             self.publish_stop()
#             self.get_logger().info("🔴 Disconnected")

#     def pose_callback(self, msg):
#         self.latest_hand_pose = msg

#     # ------------------------------------------------
#     def timer_callback(self):
#         if not self.clutch_active or self.latest_hand_pose is None or self.prev_timer_pose is None:
#             if self.clutch_active: self.publish_stop()
#             return

#         # --- 1. RAW VELOCITY CALCULATION ---
#         curr_p = self.latest_hand_pose.pose.position
#         prev_p = self.prev_timer_pose.pose.position
        
#         # Velocity = (Current - Prev) / dt
#         # Also applying scaling immediately here
#         raw_vx = ((curr_p.x - prev_p.x) / self.dt) * self.lin_scale
#         raw_vy = ((curr_p.y - prev_p.y) / self.dt) * self.lin_scale
#         raw_vz = ((curr_p.z - prev_p.z) / self.dt) * self.lin_scale

#         # Update History
#         self.prev_timer_pose = self.latest_hand_pose

#         # --- 2. MOVING AVERAGE FILTER ---
#         # Append raw values to sliding window
#         self.q_vx.append(raw_vx)
#         self.q_vy.append(raw_vy)
#         self.q_vz.append(raw_vz)

#         # Calculate Average (Smooth Velocity)
#         smooth_vx = sum(self.q_vx) / len(self.q_vx)
#         smooth_vy = sum(self.q_vy) / len(self.q_vy)
#         smooth_vz = sum(self.q_vz) / len(self.q_vz)

#         # --- 3. STORE DATA FOR PLOTTING ---
#         # (Converting to mm/s for easier reading on graph)
#         self.history_raw.append([raw_vx*1000, raw_vy*1000, raw_vz*1000])
#         self.history_smooth.append([smooth_vx*1000, smooth_vy*1000, smooth_vz*1000])

#         # --- 4. PUBLISH COMMAND ---
#         msg = SpeedlStream()
        
#         # Note: Sending SMOOTHED velocities to robot
#         msg.vel = [
#             smooth_vx * 1000.0,
#             smooth_vy * 1000.0, 
#             smooth_vz * 1000.0, 
#             0.0, 0.0, 0.0 # Angular ignored for this test
#         ]

#         # Use High Accel because the smoothing is now handled by our filter, 
#         # not the robot's inertia.
#         msg.acc = [800.0, 800.0] 
#         msg.time = 0.0 

#         self.speedl_pub.publish(msg)

#     def publish_stop(self):
#         msg = SpeedlStream()
#         msg.vel = [0.0] * 6
#         msg.acc = [800.0, 800.0]
#         msg.time = 0.0
#         self.speedl_pub.publish(msg)

#     # --- PLOTTING FUNCTION ---
#     def plot_results(self):
#         if not self.history_raw:
#             print("No data collected to plot.")
#             return

#         print("Generating Plot...")
#         raw = np.array(self.history_raw)
#         smooth = np.array(self.history_smooth)
        
#         # Create a figure with 3 subplots (X, Y, Z)
#         fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
#         fig.suptitle(f'Velocity Smoothing (Window Size: {self.window_size})')

#         axes = ['X', 'Y', 'Z']
#         colors = ['r', 'g', 'b']

#         for i in range(3):
#             axs[i].plot(raw[:, i], color='lightgray', label='Raw Input', linewidth=1)
#             axs[i].plot(smooth[:, i], color=colors[i], label=f'Filtered {axes[i]}', linewidth=2)
#             axs[i].set_ylabel(f'Vel {axes[i]} (mm/s)')
#             axs[i].legend(loc='upper right')
#             axs[i].grid(True)

#         axs[2].set_xlabel('Samples (10ms steps)')
#         plt.show()

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanFilteredPlot()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.publish_stop()
#         print("\n🛑 Stopped. Plotting data now...")
#         node.plot_results() # <--- Triggers plot on exit
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()


#velocity control with low pass filter no orientation
# #!/usr/bin/env python3
# import rclpy
# import numpy as np
# import math
# import matplotlib.pyplot as plt
# from rclpy.node import Node
# from dsr_msgs2.msg import SpeedlStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent

# class GeomagicDoosanFilteredPlot(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_filtered_plot')

#         # ---------------- PARAMETERS ----------------
#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')
#         self.declare_parameter('linear_scale', 1.0)
#         self.declare_parameter('angular_scale', 1.0)

#         # Low-pass filter settings (recommended)
#         # Try cutoff 4~8 Hz for 100 Hz loop
#         self.declare_parameter('lp_cutoff_hz', 1.0)

#         # Deadband (kills tiny jitter -> reduces gear whining)
#         self.declare_parameter('deadband_mps', 0.0005)

#         # Much lower accel is typically quieter than 800
#         self.declare_parameter('acc_lin', 200.0)
#         self.declare_parameter('acc_ang', 200.0)

#         self.lin_scale = float(self.get_parameter('linear_scale').value)
#         self.ang_scale = float(self.get_parameter('angular_scale').value)

#         # 100Hz Timer
#         self.dt = 0.01
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         # Low-pass coefficients
#         self.fc_lin = float(self.get_parameter('lp_cutoff_hz').value)
#         if self.fc_lin <= 0.0:
#             self.fc_lin = 6.0  # safe default

#         self.tau_lin = 1.0 / (2.0 * math.pi * self.fc_lin)
#         self.alpha_lin = self.dt / (self.tau_lin + self.dt)  # 0..1

#         self.deadband = float(self.get_parameter('deadband_mps').value)

#         self.acc_lin = float(self.get_parameter('acc_lin').value)
#         self.acc_ang = float(self.get_parameter('acc_ang').value)

#         # ---------------- STATE ----------------
#         self.clutch_active = False
#         self.latest_hand_pose = None
#         self.prev_timer_pose = None

#         # Filter state (filtered velocity)
#         self.v_filt = np.zeros(3, dtype=float)

#         # ---------------- PLOTTING DATA STORAGE ----------------
#         self.history_raw = []    # Stores [vx, vy, vz] in mm/s
#         self.history_smooth = [] # Stores filtered [vx, vy, vz] in mm/s

#         # ---------------- ROS SETUP ----------------
#         self.speedl_pub = self.create_publisher(
#             SpeedlStream,
#             self.get_parameter('speedl_topic').value,
#             10
#         )

#         self.create_subscription(PoseStamped,
#                                  self.get_parameter('geomagic_pose_topic').value,
#                                  self.pose_callback, 10)
#         self.create_subscription(OmniButtonEvent,
#                                  self.get_parameter('button_topic').value,
#                                  self.button_callback, 10)

#         self.get_lros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual host:=127.0.0.1 port:=12345 model:=m1013ogger().info(
#             f"✅ SpeedL Ready with 1st-order Low-pass | fc={self.fc_lin:.2f} Hz | alpha={self.alpha_lin:.3f}"
#         )
#         self.get_logger().info(
#             f"   deadband={self.deadband} m/s | acc=[{self.acc_lin}, {self.acc_ang}] | CTRL+C to plot."
#         )

#     # ------------------------------------------------
#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)

#         if pressed and not self.clutch_active:
#             self.clutch_active = True
#             self.prev_timer_pose = self.latest_hand_pose

#             # Reset filter state on engage to prevent jumps
#             self.v_filt[:] = 0.0

#             self.get_logger().info("🟢 Connected")

#         elif (not pressed) and self.clutch_active:
#             self.clutch_active = False
#             self.publish_stop()
#             self.get_logger().info("🔴 Disconnected")

#     def pose_callback(self, msg):
#         self.latest_hand_pose = msg

#     # ------------------------------------------------
#     def timer_callback(self):
#         if (not self.clutch_active) or (self.latest_hand_pose is None) or (self.prev_timer_pose is None):
#             if self.clutch_active:
#                 self.publish_stop()
#             return

#         # --- 1) RAW VELOCITY (m/s) ---
#         curr_p = self.latest_hand_pose.pose.position
#         prev_p = self.prev_timer_pose.pose.position

#         raw_v = np.array([
#             (curr_p.x - prev_p.x) / self.dt,
#             (curr_p.y - prev_p.y) / self.dt,
#             (curr_p.z - prev_p.z) / self.dt
#         ], dtype=float) * self.lin_scale

#         # Update previous pose
#         self.prev_timer_pose = self.latest_hand_pose

#         # --- 2) DEAD-BAND (m/s) ---
#         if self.deadband > 0.0:
#             raw_v[np.abs(raw_v) < self.deadband] = 0.0

#         # --- 3) 1st-ORDER LOW-PASS FILTER (Exponential smoothing) ---
#         # v_filt <- v_filt + alpha*(raw - v_filt)
#         self.v_filt = self.v_filt + self.alpha_lin * (raw_v - self.v_filt)

#         # --- 4) STORE DATA FOR PLOTTING (mm/s) ---
#         self.history_raw.append((raw_v * 1000.0).tolist())
#         self.history_smooth.append((self.v_filt * 1000.0).tolist())

#         # --- 5) PUBLISH SPEEDL (mm/s for linear axes, per your original code) ---
#         msg = SpeedlStream()
#         msg.vel = [
#             float(self.v_filt[0] * 1000.0),
#             float(self.v_filt[1] * 1000.0),
#             float(self.v_filt[2] * 1000.0),
#             0.0, 0.0, 0.0
#         ]
#         msg.acc = [float(self.acc_lin), float(self.acc_ang)]
#         msg.time = 0.0

#         self.speedl_pub.publish(msg)

#     def publish_stop(self):
#         msg = SpeedlStream()
#         msg.vel = [0.0] * 6
#         msg.acc = [float(self.acc_lin), float(self.acc_ang)]
#         msg.time = 0.0
#         self.speedl_pub.publish(msg)

#     # --- PLOTTING FUNCTION ---
#     def plot_results(self):
#         if not self.history_raw:
#             print("No data collected to plot.")
#             returnxk+1​=x^k+1​+K(z−p^​k+1​)



#         print("Generating Plot...")
#         raw = np.array(self.history_raw)
#         smooth = np.array(self.history_smooth)

#         fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
#         fig.suptitle(f'Velocity Low-pass Filtering (fc={self.fc_lin:.2f} Hz, alpha={self.alpha_lin:.3f})')

#         axes = ['X', 'Y', 'Z']
#         colors = ['r', 'g', 'b']

#         for i in range(3):
#             axs[i].plot(raw[:, i], color='lightgray', label='Raw Input', linewidth=1)
#             axs[i].plot(smooth[:, i], color=colors[i], label=f'LPF {axes[i]}', linewidth=2)
#             axs[i].set_ylabel(f'Vel {axes[i]} (mm/s)')
#             axs[i].legend(loc='upper right')
#             axs[i].grid(True)

#         axs[2].set_xlabel('Samples (10ms steps)')
#         plt.show()

# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanFilteredPlot()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.publish_stop()
#         print("\n🛑 Stopped. Plotting data now...")
#         node.plot_results()
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()


# #lpf ma filter no orientaion
#!/usr/bin/env python3
import rclpy
import numpy as np
import math
import matplotlib.pyplot as plt
from rclpy.node import Node
from collections import deque

from dsr_msgs2.msg import SpeedlStream
from geometry_msgs.msg import PoseStamped
from omni_msgs.msg import OmniButtonEvent


class GeomagicDoosanFilteredPlot(Node):
    def __init__(self):
        super().__init__('geomagic_doosan_filtered_plot')

        # ---------------- PARAMETERS ----------------
        self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
        self.declare_parameter('button_topic', '/phantom/button')
        self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')

        self.declare_parameter('linear_scale', 1.0)

        # Filters
        self.declare_parameter('lp_cutoff_hz', 1.0)   # LPF cutoff
        self.declare_parameter('ma_window', 8)        # Moving average window (3–5 recommended)
        self.declare_parameter('deadband_mps', 0.0005)

        # Acceleration
        self.declare_parameter('acc_lin', 300.0)
        self.declare_parameter('acc_ang', 300.0)

        # ---------------- VALUES ----------------
        self.lin_scale = float(self.get_parameter('linear_scale').value)
        self.deadband = float(self.get_parameter('deadband_mps').value)
        self.acc_lin = float(self.get_parameter('acc_lin').value)
        self.acc_ang = float(self.get_parameter('acc_ang').value)

        # ---------------- TIMER ----------------
        self.dt = 0.01  # 100 Hz
        self.timer = self.create_timer(self.dt, self.timer_callback)

        # ---------------- LOW-PASS FILTER ----------------
        self.fc = float(self.get_parameter('lp_cutoff_hz').value)
        if self.fc <= 0.0:
            self.fc = 1.0

        tau = 1.0 / (2.0 * math.pi * self.fc)
        self.alpha = self.dt / (tau + self.dt)

        # ---------------- MOVING AVERAGE ----------------
        self.ma_window = int(self.get_parameter('ma_window').value)
        self.ma_buffer = deque(maxlen=self.ma_window)

        # ---------------- STATE ----------------
        self.clutch_active = False
        self.latest_hand_pose = None
        self.prev_timer_pose = None

        self.v_filt = np.zeros(3)

        # ---------------- DATA LOGGING ----------------
        self.history_raw = []
        self.history_lpf = []
        self.history_ma = []

        # ---------------- ROS ----------------
        self.speedl_pub = self.create_publisher(
            SpeedlStream,
            self.get_parameter('speedl_topic').value,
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

        self.get_logger().info(
            f"✅ LPF + MA enabled | fc={self.fc:.2f} Hz | MA={self.ma_window} samples | alpha={self.alpha:.3f}"
        )

    # ------------------------------------------------
    def button_callback(self, msg):
        pressed = (msg.grey_button == 1)

        if pressed and not self.clutch_active:
            self.clutch_active = True
            self.prev_timer_pose = self.latest_hand_pose
            self.v_filt[:] = 0.0
            self.ma_buffer.clear()
            self.get_logger().info("🟢 Connected")

        elif (not pressed) and self.clutch_active:
            self.clutch_active = False
            self.publish_stop()
            self.get_logger().info("🔴 Disconnected")

    def pose_callback(self, msg):
        self.latest_hand_pose = msg

    # ------------------------------------------------
    def timer_callback(self):
        if (not self.clutch_active or
            self.latest_hand_pose is None or
            self.prev_timer_pose is None):
            if self.clutch_active:
                self.publish_stop()
            return

        # ---------- RAW VELOCITY ----------
        cp = self.latest_hand_pose.pose.position
        pp = self.prev_timer_pose.pose.position

        raw_v = np.array([
            -(cp.x - pp.x) / self.dt,
            -(cp.y - pp.y) / self.dt,
            (cp.z - pp.z) / self.dt
        ]) * self.lin_scale

        self.prev_timer_pose = self.latest_hand_pose

        # ---------- DEADBAND ----------
        raw_v[np.abs(raw_v) < self.deadband] = 0.0

        # ---------- LOW-PASS FILTER ----------
        self.v_filt += self.alpha * (raw_v - self.v_filt)

        # ---------- MOVING AVERAGE ----------
        self.ma_buffer.append(self.v_filt.copy())
        v_out = np.mean(self.ma_buffer, axis=0)

        # ---------- LOGGING (mm/s) ----------
        self.history_raw.append(raw_v * 1000.0)
        self.history_lpf.append(self.v_filt * 1000.0)
        self.history_ma.append(v_out * 1000.0)

        # ---------- PUBLISH ----------
        msg = SpeedlStream()
        msg.vel = [
            float(v_out[0] * 1000.0),
            float(v_out[1] * 1000.0),
            float(v_out[2] * 1000.0),
            0.0, 0.0, 0.0
        ]
        msg.acc = [float(self.acc_lin), float(self.acc_ang)]
        # msg.acc = [float(self.acc_lin),float(self.acc_lin), float(self.acc_lin), float(self.acc_ang), float(self.acc_ang), float(self.acc_ang)]
        msg.time = 0.0

        self.speedl_pub.publish(msg)

    # ------------------------------------------------
    def publish_stop(self):
        msg = SpeedlStream()
        msg.vel = [0.0] * 6
        msg.acc = [float(self.acc_lin), float(self.acc_ang)]
        # msg.acc = [float(self.acc_lin),float(self.acc_lin), float(self.acc_lin), float(self.acc_ang), float(self.acc_ang), float(self.acc_ang)]
        msg.time = 0.0
        self.speedl_pub.publish(msg)

    # ------------------------------------------------
    def plot_results(self):
        if not self.history_raw:
            print("No data to plot.")
            return

        raw = np.array(self.history_raw)
        lpf = np.array(self.history_lpf)
        ma = np.array(self.history_ma)

        fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        fig.suptitle(
            f'Filtering Comparison | LPF fc={self.fc:.2f} Hz | MA={self.ma_window}'
        )

        labels = ['X', 'Y', 'Z']
        for i in range(3):
            axs[i].plot(raw[:, i], color='lightgray', label='Raw', lw=1)
            axs[i].plot(lpf[:, i], label='LPF', lw=2)
            axs[i].plot(ma[:, i], label='LPF + MA', lw=2)
            axs[i].set_ylabel(f'{labels[i]} (mm/s)')
            axs[i].grid()
            axs[i].legend()

        axs[-1].set_xlabel('Samples (10 ms)')
        plt.show()


# ===================================================
def main(args=None):
    rclpy.init(args=args)
    node = GeomagicDoosanFilteredPlot()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        print("\n🛑 Stopped. Plotting results...")
        node.plot_results()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#lpf ma oriebtaion
# #!/usr/bin/env python3
# import rclpy
# import numpy as np
# import math
# import matplotlib.pyplot as plt
# from rclpy.node import Node
# from collections import deque

# from dsr_msgs2.msg import SpeedlStream
# from geometry_msgs.msg import PoseStamped
# from omni_msgs.msg import OmniButtonEvent


# class GeomagicDoosanFilteredPlot(Node):
#     def __init__(self):
#         super().__init__('geomagic_doosan_filtered_plot')

#         # ---------------- PARAMETERS ----------------
#         self.declare_parameter('geomagic_pose_topic', '/phantom/pose')
#         self.declare_parameter('button_topic', '/phantom/button')
#         self.declare_parameter('speedl_topic', '/dsr01/speedl_stream')

#         # Scaling
#         self.declare_parameter('linear_scale', 1.0)
#         self.declare_parameter('angular_scale', 1.0)  # NEW: scale angular velocity too

#         # Filters
#         self.declare_parameter('lp_cutoff_hz', 1.0)   # LPF cutoff
#         self.declare_parameter('ma_window', 8)        # Moving average window
#         self.declare_parameter('deadband_lin_mps', 0.0005)   # linear deadband (m/s)
#         self.declare_parameter('deadband_ang_rps', 0.0005)   # NEW: angular deadband (rad/s)

#         # Acceleration
#         self.declare_parameter('acc_lin', 200.0)
#         self.declare_parameter('acc_ang', 200.0)

#         # ---------------- VALUES ----------------
#         self.lin_scale = float(self.get_parameter('linear_scale').value)
#         self.ang_scale = float(self.get_parameter('angular_scale').value)

#         self.deadband_lin = float(self.get_parameter('deadband_lin_mps').value)
#         self.deadband_ang = float(self.get_parameter('deadband_ang_rps').value)

#         self.acc_lin = float(self.get_parameter('acc_lin').value)
#         self.acc_ang = float(self.get_parameter('acc_ang').value)

#         # ---------------- TIMER ----------------
#         self.dt = 0.01  # 100 Hz
#         self.timer = self.create_timer(self.dt, self.timer_callback)

#         # ---------------- LOW-PASS FILTER ----------------
#         self.fc = float(self.get_parameter('lp_cutoff_hz').value)
#         if self.fc <= 0.0:
#             self.fc = 1.0

#         tau = 1.0 / (2.0 * math.pi * self.fc)
#         self.alpha = self.dt / (tau + self.dt)

#         # ---------------- MOVING AVERAGE ----------------
#         self.ma_window = int(self.get_parameter('ma_window').value)
#         self.ma_buffer = deque(maxlen=self.ma_window)  # will store 6D [vx vy vz wx wy wz]

#         # ---------------- STATE ----------------
#         self.clutch_active = False
#         self.latest_hand_pose = None
#         self.prev_timer_pose = None  # previous PoseStamped (for position)
#         self.prev_q = None           # NEW: previous quaternion (w,x,y,z)

#         # Filter states (LPF)
#         self.v_filt = np.zeros(3)
#         self.w_filt = np.zeros(3)

#         # ---------------- DATA LOGGING ----------------
#         self.history_raw_lin = []
#         self.history_lpf_lin = []
#         self.history_ma_lin = []

#         self.history_raw_ang = []
#         self.history_lpf_ang = []
#         self.history_ma_ang = []

#         # ---------------- ROS ----------------
#         self.speedl_pub = self.create_publisher(
#             SpeedlStream,
#             self.get_parameter('speedl_topic').value,
#             10
#         )

#         self.create_subscription(
#             PoseStamped,
#             self.get_parameter('geomagic_pose_topic').value,
#             self.pose_callback,
#             10
#         )

#         self.create_subscription(
#             OmniButtonEvent,
#             self.get_parameter('button_topic').value,
#             self.button_callback,
#             10
#         )

#         self.get_logger().info(
#             f"✅ LPF + MA enabled | fc={self.fc:.2f} Hz | MA={self.ma_window} | alpha={self.alpha:.3f}"
#         )

#     # ------------------------------------------------
#     def button_callback(self, msg):
#         pressed = (msg.grey_button == 1)

#         if pressed and not self.clutch_active:
#             self.clutch_active = True
#             self.prev_timer_pose = self.latest_hand_pose

#             if self.latest_hand_pose is not None:
#                 self.prev_q = self._pose_to_quat_wxyz(self.latest_hand_pose)
#             else:
#                 self.prev_q = None

#             self.v_filt[:] = 0.0
#             self.w_filt[:] = 0.0
#             self.ma_buffer.clear()

#             self.get_logger().info("🟢 Connected (clutch active)")

#         elif (not pressed) and self.clutch_active:
#             self.clutch_active = False
#             self.publish_stop()
#             self.get_logger().info("🔴 Disconnected (clutch released)")

#     def pose_callback(self, msg):
#         self.latest_hand_pose = msg

#     # ------------------------------------------------
#     @staticmethod
#     def _pose_to_quat_wxyz(pose_stamped: PoseStamped) -> np.ndarray:
#         q = pose_stamped.pose.orientation
#         return np.array([q.w, q.x, q.y, q.z], dtype=float)

#     @staticmethod
#     def _quat_poses_to_angular_velocity_wxyz(q1: np.ndarray, q2: np.ndarray, dt: float) -> np.ndarray:
#         """
#         Matches your C++ formula:
#         q1 is at time t, q2 at time t+dt, dt in seconds.
#         Output is angular velocity in rad/s (x,y,z).
#         """
#         if dt <= 1e-9:
#             return np.zeros(3)

#         w1, x1, y1, z1 = q1
#         w2, x2, y2, z2 = q2

#         wx = (2.0 / dt) * (w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2)
#         wy = (2.0 / dt) * (w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2)
#         wz = (2.0 / dt) * (w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2)
#         return np.array([wx, wy, wz], dtype=float)

#     # ------------------------------------------------
#     def timer_callback(self):
#         if (not self.clutch_active or
#             self.latest_hand_pose is None or
#             self.prev_timer_pose is None or
#             self.prev_q is None):
#             if self.clutch_active:
#                 self.publish_stop()
#             return

#         # ---------- RAW LINEAR VELOCITY ----------
#         cp = self.latest_hand_pose.pose.position
#         pp = self.prev_timer_pose.pose.position

#         raw_v = np.array([
#             (cp.x - pp.x) / self.dt,
#             (cp.y - pp.y) / self.dt,
#             (cp.z - pp.z) / self.dt
#         ], dtype=float) * self.lin_scale

#         # ---------- RAW ANGULAR VELOCITY (from quaternions) ----------
#         q_curr = self._pose_to_quat_wxyz(self.latest_hand_pose)
#         raw_w = self._quat_poses_to_angular_velocity_wxyz(self.prev_q, q_curr, self.dt) * self.ang_scale

#         # update previous
#         self.prev_timer_pose = self.latest_hand_pose
#         self.prev_q = q_curr

#         # ---------- DEADBAND ----------
#         raw_v[np.abs(raw_v) < self.deadband_lin] = 0.0
#         raw_w[np.abs(raw_w) < self.deadband_ang] = 0.0

#         # ---------- LOW-PASS FILTER ----------
#         self.v_filt += self.alpha * (raw_v - self.v_filt)
#         self.w_filt += self.alpha * (raw_w - self.w_filt)

#         # ---------- MOVING AVERAGE (6D) ----------
#         vw_filt = np.hstack([self.v_filt, self.w_filt])  # [vx vy vz wx wy wz]
#         self.ma_buffer.append(vw_filt.copy())
#         vw_out = np.mean(self.ma_buffer, axis=0)

#         v_out = vw_out[0:3]
#         w_out = vw_out[3:6]

#         # ---------- LOGGING ----------
#         # linear: mm/s
#         self.history_raw_lin.append(raw_v * 1000.0)
#         self.history_lpf_lin.append(self.v_filt * 1000.0)
#         self.history_ma_lin.append(v_out * 1000.0)

#         # angular: deg/s (more intuitive to plot for robot)
#         raw_w_dps = np.rad2deg(raw_w)
#         w_filt_dps = np.rad2deg(self.w_filt)
#         w_out_dps = np.rad2deg(w_out)

#         self.history_raw_ang.append(raw_w_dps)
#         self.history_lpf_ang.append(w_filt_dps)
#         self.history_ma_ang.append(w_out_dps)

#         # ---------- PUBLISH ----------
#         msg = SpeedlStream()

#         # Doosan speedl commonly: [mm/s, mm/s, mm/s, deg/s, deg/s, deg/s]
#         msg.vel = [
#             float(v_out[0] * 1000.0),
#             float(v_out[1] * 1000.0),
#             float(v_out[2] * 1000.0),
#             float(np.rad2deg(w_out[0])),
#             float(np.rad2deg(w_out[1])),
#             float(np.rad2deg(w_out[2])),
#         ]
#         msg.acc = [float(self.acc_lin), float(self.acc_ang)]
#         msg.time = 0.0

#         self.speedl_pub.publish(msg)

#     # ------------------------------------------------
#     def publish_stop(self):
#         msg = SpeedlStream()
#         msg.vel = [0.0] * 6
#         msg.acc = [float(self.acc_lin), float(self.acc_ang)]
#         msg.time = 0.0
#         self.speedl_pub.publish(msg)

#     # ------------------------------------------------
#     def plot_results(self):
#         if not self.history_raw_lin:
#             print("No data to plot.")
#             return

#         raw_lin = np.array(self.history_raw_lin)
#         lpf_lin = np.array(self.history_lpf_lin)
#         ma_lin = np.array(self.history_ma_lin)

#         raw_ang = np.array(self.history_raw_ang)
#         lpf_ang = np.array(self.history_lpf_ang)
#         ma_ang = np.array(self.history_ma_ang)

#         fig, axs = plt.subplots(6, 1, figsize=(12, 12), sharex=True)
#         fig.suptitle(
#             f'Filtering Comparison | LPF fc={self.fc:.2f} Hz | MA={self.ma_window} | '
#             f'lin deadband={self.deadband_lin} m/s | ang deadband={self.deadband_ang} rad/s'
#         )

#         labels_lin = ['Vx', 'Vy', 'Vz']
#         for i in range(3):
#             axs[i].plot(raw_lin[:, i], color='lightgray', label='Raw', lw=1)
#             axs[i].plot(lpf_lin[:, i], label='LPF', lw=2)
#             axs[i].plot(ma_lin[:, i], label='LPF + MA', lw=2)
#             axs[i].set_ylabel(f'{labels_lin[i]} (mm/s)')
#             axs[i].grid()
#             axs[i].legend()

#         labels_ang = ['Wx', 'Wy', 'Wz']
#         for i in range(3):
#             ax = axs[i + 3]
#             ax.plot(raw_ang[:, i], color='lightgray', label='Raw', lw=1)
#             ax.plot(lpf_ang[:, i], label='LPF', lw=2)
#             ax.plot(ma_ang[:, i], label='LPF + MA', lw=2)
#             ax.set_ylabel(f'{labels_ang[i]} (deg/s)')
#             ax.grid()
#             ax.legend()

#         axs[-1].set_xlabel('Samples (10 ms)')
#         plt.show()


# # ===================================================
# def main(args=None):
#     rclpy.init(args=args)
#     node = GeomagicDoosanFilteredPlot()

#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.publish_stop()
#         print("\n🛑 Stopped. Plotting results...")
#         node.plot_results()
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()
