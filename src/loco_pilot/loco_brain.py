#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from loco_pilot.msg import Command  # <--- CUSTOM MSG IMPORT
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data

class LocoBrain(Node):
    def __init__(self):
        super().__init__('loco_brain')
        
        # 1. THE EYES (Camera Subscription)
        # We found this is the correct topic name from 'ros2 topic list'
        self.subscription = self.create_subscription(
            Image,
            '/front_camera/image_raw',
            self.camera_callback,
            qos_profile_sensor_data)
            
        # 2. THE MUSCLES (Publisher using Custom Command)
        self.publisher_ = self.create_publisher(Command, '/loco/command', 10)
        
        self.bridge = CvBridge()
        
        # PID CONSTANTS
        self.prev_error = 0.0
        self.Kp = 0.002  # Proportional (Strength)
        self.Kd = 0.005  # Derivative (Damping)

        self.get_logger().info("LOCO BRAIN ACTIVE: Tracking Red Line with Custom Msgs")

    def camera_callback(self, msg):
        try:
            # A. Convert Image
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            h, w, _ = frame.shape
            
            # B. Find Red Line
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            
            # Wide Red Filter (Dark Red + Orange-Red)
            lower1 = np.array([0, 50, 50]);   upper1 = np.array([20, 255, 255])
            lower2 = np.array([160, 50, 50]); upper2 = np.array([180, 255, 255])
            mask = cv2.inRange(hsv, lower1, upper1) + cv2.inRange(hsv, lower2, upper2)
            
            # Clean Noise
            kernel = np.ones((5,5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            
            # C. Calculate Error
            M = cv2.moments(mask)
            cx = w // 2  # Default to center
            
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                # Draw visual feedback
                cv2.circle(frame, (cx, h//2), 10, (0, 255, 0), -1)
            
            # Error: Distance from center
            error = w/2 - cx
            
            # D. PID Control
            P = self.Kp * error
            D = self.Kd * (error - self.prev_error)
            yaw_command = P + D
            self.prev_error = error
            
            # E. Publish Custom Command
            cmd = Command()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = "base_link"
            
            cmd.throttle = 0.5    # Constant forward speed
            cmd.yaw = yaw_command # Turn logic
            cmd.pitch = 0.0
            cmd.roll = 0.0
            cmd.heave = 0.0
            
            self.publisher_.publish(cmd)
            
            # F. Debug View
            cv2.imshow("Robot Brain", frame)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = LocoBrain()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
