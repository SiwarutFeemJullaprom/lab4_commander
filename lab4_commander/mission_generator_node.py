#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Header
import numpy as np
import random

# Import Custom Service
from lab4_commander.srv import MissionTarget

class MissionGenerator(Node):
    def __init__(self):
        super().__init__('mission_generator_node')
        
        # --- CONFIGURATION ---
        # Robot Workspace (approximate)
        self.r_min = 0.15  # Closest reach
        self.r_max = 0.60  # Furthest reach (L1+L2+L3 approx)
        self.z_min = 0.0   # Table level
        self.z_max = 0.7
        
        # Publishers
        self.target_pub = self.create_publisher(PoseStamped, '/target', 10)
        
        # Service Server
        self.srv = self.create_service(MissionTarget, '/request_mission', self.handle_mission_request)
        
        self.get_logger().info("Mission Generator Ready (Waiting for Auto Mode calls...)")

    def handle_mission_request(self, request, response):
        """Generate a random valid target when requested"""
        
        if request.request_new_mission:
            # Attempt to find a valid point (Try 100 times)
            for _ in range(100):
                pt = self.generate_random_point()
                if self.is_valid(pt):
                    # Found one!
                    response.valid_mission = True
                    response.target = pt
                    response.message = "New Target Generated"
                    
                    # Visualize in RVIZ
                    self.publish_marker(pt)
                    
                    self.get_logger().info(f"Mission Generated: [{pt.x:.2f}, {pt.y:.2f}, {pt.z:.2f}]")
                    return response
            
            # If failed
            response.valid_mission = False
            response.message = "Could not generate valid point (Workspace constrained)"
            
        return response

    def generate_random_point(self):
        """Generate random point using Spherical Coordinates (Better distribution)"""
        # Random radius
        r = random.uniform(self.r_min, self.r_max)
        # Random angles
        theta = random.uniform(0, 2*np.pi)     # Azimuth
        phi = random.uniform(0, np.pi/2)       # Elevation (Upper hemisphere only)
        
        # Convert to Cartesian
        x = r * np.sin(phi) * np.cos(theta)
        y = r * np.sin(phi) * np.sin(theta)
        z = r * np.cos(phi) + 0.2 # Offset by base height
        
        # Clip Z
        z = max(self.z_min, min(z, self.z_max))
        
        pt = Point()
        pt.x = x
        pt.y = y
        pt.z = z
        return pt

    def is_valid(self, pt):
        """Check if point is within reach"""
        # Check distance from base (0,0,0)
        # Note: Base link starts at z=0, shoulder is at z=0.2
        # Simple distance check from shoulder pivot (0,0,0.2)
        
        dist_sq = pt.x**2 + pt.y**2 + (pt.z - 0.2)**2
        dist = np.sqrt(dist_sq)
        
        return (dist >= self.r_min) and (dist <= self.r_max)

    def publish_marker(self, pt):
        """Show target in RVIZ"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "link_0"
        
        msg.pose.position = pt
        # Orientation: Point down
        msg.pose.orientation.w = 0.707
        msg.pose.orientation.y = 0.707
        
        self.target_pub.publish(msg)

def main():
    rclpy.init()
    node = MissionGenerator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()