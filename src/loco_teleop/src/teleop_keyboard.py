#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from loco_pilot.msg import Command

msg = """
LOCO TELEOP CONTROL
---------------------------
w/s : Forward / Backward
a/d : Turn Left / Right
i/k : Heave UP / DOWN (Vertical)

r/v : Increase/Decrease Speed
CTRL-C to quit
"""

# MAPPINGS: (Heave, Yaw, Throttle)
moveBindings = {
    'w': (0, 0, 1),   # Forward
    's': (0, 0, -1),  # Backward
    'a': (0, 1, 0),   # Turn Left
    'd': (0, -1, 0),  # Turn Right
    'i': (1, 0, 0),   # UP (Heave)
    'k': (-1, 0, 0),  # DOWN (Heave)
}

speedBindings = {
    'r': (0.1),
    'v': (-0.1),
}

def getKey(settings):
    tty.setraw(sys.stdin.fileno())
    select.select([sys.stdin], [], [], 0)
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('teleop_keyboard')
    # Publish to the /loco/command topic
    pub = node.create_publisher(Command, '/loco/command', 1)
    
    speed = 0.5
    heave = 0.0
    yaw = 0.0
    throttle = 0.0

    settings = termios.tcgetattr(sys.stdin)

    try:
        print(msg)
        while True:
            key = getKey(settings)
            
            if key in moveBindings.keys():
                heave = moveBindings[key][0]
                yaw = moveBindings[key][1]
                throttle = moveBindings[key][2]
            elif key in speedBindings.keys():
                speed += speedBindings[key]
                speed = max(0.0, min(1.0, speed))
                print(f"Speed: {int(speed*100)}%")
            else:
                heave = 0.0
                yaw = 0.0
                throttle = 0.0
                if (key == '\x03'): break

            # CREATE MESSAGE
            cmd = Command()
            cmd.heave = float(heave * speed)     # Vertical
            cmd.yaw = float(yaw * speed)         # Turn
            cmd.throttle = float(throttle * speed) # Forward
            cmd.pitch = 0.0                      # No tilting
            
            pub.publish(cmd)

    except Exception as e:
        print(e)

    finally:
        pub.publish(Command())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
