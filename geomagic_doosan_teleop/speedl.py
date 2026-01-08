#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from dsr_msgs2.msg import SpeedlStream

class ConstantVelocityPublisher(Node):
    def __init__(self):
        super().__init__('dsr_vel_test')
        self.pub = self.create_publisher(SpeedlStream, '/dsr01/speedl_stream', 10)
        
        # Publish at 100Hz (0.01s) to prevent timeout error 1215
        self.timer = self.create_timer(0.01, self.timer_callback)
        self.get_logger().info("✅ Streaming SpeedL commands at 100Hz...")

    def timer_callback(self):
        msg = SpeedlStream()
        
        # Move in +Z direction (Up) at 50 mm/s
        # Change this to [50.0, 0.0, ...] to move in X
        msg.vel = [0.0, 0.0, 20.0, 0.0, 0.0, 0.0]
        # High acceleration to react quickly
        msg.acc = [50.0, 50.0]
        
        # time = 0.0 tells the robot "keep moving, more data is coming"
        msg.time = 0.0 
        
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ConstantVelocityPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop safely on exit
        stop_msg = SpeedlStream()
        stop_msg.vel = [0.0] * 6
        stop_msg.acc = [500.0, 500.0]
        stop_msg.time = 0.0
        node.pub.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()