#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import sys, select, termios, tty

# --- Manual Control Settings ---
msg = """
---------------------------
   MANUAL CONTROL MODE
---------------------------
Moving around:
        w    
   a    s    d

w/s : +/- X axis (Forward/Backward)
a/d : +/- Y axis (Left/Right)
q/e : +/- Z axis (Up/Down)

Space : EMERGENCY STOP
r     : RESET HOME
x     : Quit
---------------------------
"""

moveBindings = {
    'w': (1, 0, 0),
    's': (-1, 0, 0),
    'a': (0, 1, 0),
    'd': (0, -1, 0),
    'q': (0, 0, 1),
    'e': (0, 0, -1),
}

class ManualControlNode(Node):
    def __init__(self):
        super().__init__('manual_control_node')
        
        # Publishers
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_cmd = self.create_publisher(String, '/control_ref_frame', 10) # reuse this topic for internal flags if needed

        # Settings
        self.speed = 0.1 # m/s
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        
        self.get_logger().info("Manual Control Node Started")

    def get_key(self):
        """Read single keypress"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key

    def publish_vel(self):
        twist = Twist()
        twist.linear.x = float(self.x * self.speed)
        twist.linear.y = float(self.y * self.speed)
        twist.linear.z = float(self.z * self.speed)
        self.pub_vel.publish(twist)

def main():
    # Initialize ROS
    rclpy.init()
    
    # Save Terminal Settings
    global settings
    settings = termios.tcgetattr(sys.stdin)
    
    node = ManualControlNode()
    print(msg)
    
    try:
        while True:
            key = node.get_key()
            
            if key in moveBindings.keys():
                node.x = moveBindings[key][0]
                node.y = moveBindings[key][1]
                node.z = moveBindings[key][2]
                print(f"\rVel: {node.x}, {node.y}, {node.z}   ", end="")
                node.publish_vel()
                
            elif key == ' ': # Stop
                node.x = 0.0
                node.y = 0.0
                node.z = 0.0
                node.publish_vel()
                print("\r[STOPPED]              ", end="")
                
            elif key == 'x': # Exit
                break
                
            else:
                if (key == '\x03'): break # Ctrl+C
                
            # Auto-decay or keep state? Let's keep state (Latching) like original
            # If no key pressed, do nothing (retain last velocity? No, safety first -> maybe stop if key release?
            # Lab requirement says "Teleoperation Mode", usually implies Hold-to-run or Toggle.
            # Let's stick to Toggle for simplicity as per original code.

    except Exception as e:
        print(e)

    finally:
        # Stop robot before dying
        twist = Twist()
        node.pub_vel.publish(twist)
        
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()