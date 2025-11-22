#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Header
import numpy as np
from math import pi, cos, sin, atan2, sqrt

# Import Custom Services
from lab4_commander.srv import ControllerCommand, MissionTarget

class ArmManager(Node):
    def __init__(self):
        super().__init__('arm_manager_node')
        
        # --- ROBOT CONFIGURATION (ลอกมาจาก Xacro น้อง) ---
        self.L1 = 0.20   # Base Height
        self.L2 = 0.25   # Upper Arm
        self.L3 = 0.28   # Forearm
        self.OY = -0.12  # Shoulder Offset Y
        self.OZ = 0.10   # Elbow Offset Z
        
        # Current State
        self.joint_angles = [0.0, 0.0, 0.0]  # [Base, Shoulder, Elbow]
        self.current_mode = "IDLE"           # IDLE, IPK, TELEOP, AUTO
        self.target_pose = None              # [x, y, z]
        
        # --- ROS2 COMMUNICATION ---
        
        # Publishers
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.ee_pub = self.create_publisher(PoseStamped, '/end_effector', 10)
        self.alert_pub = self.create_publisher(String, '/system_alert', 10)
        
        # Subscribers
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(String, '/control_ref_frame', self.frame_callback, 10)
        
        # Services (Server)
        self.srv = self.create_service(ControllerCommand, '/controller_command', self.handle_command)
        
        # Services (Client) - สำหรับโหมด Auto
        self.mission_client = self.create_client(MissionTarget, '/request_mission')
        
        # Timer (Main Loop 50Hz)
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        # Teleop Variables
        self.teleop_vel = [0.0, 0.0, 0.0] # vx, vy, vz
        self.ref_frame = "tool"
        
        self.get_logger().info("Arm Manager Initialized & Ready.")

    def handle_command(self, request, response):
        """Handle user commands to switch modes or set targets"""
        cmd = request.command_mode.upper()
        
        if cmd == "RESET":
            self.joint_angles = [0.0, 0.0, 0.0]
            self.current_mode = "IDLE"
            response.success = True
            response.message = "System Reset to Home Pose."
            
        elif cmd == "IPK":
            target = [request.target.x, request.target.y, request.target.z]
            self.get_logger().info(f"IPK Request received: {target}")
            
            # Try to solve IK immediately
            q_sol = self.solve_ik_numerical(target, self.joint_angles)
            if q_sol is not None:
                self.joint_angles = q_sol
                self.current_mode = "IPK"
                response.success = True
                response.message = "Target Reached (Teleport)."
            else:
                response.success = False
                response.message = "Target Unreachable (IK Failed)."
                
        elif cmd == "TELEOP":
            self.current_mode = "TELEOP"
            response.success = True
            response.message = "Switched to Manual Teleop Mode."
            
        elif cmd == "AUTO":
            self.current_mode = "AUTO"
            response.success = True
            response.message = "Switched to Auto Mission Mode."
            # Trigger first mission
            self.request_new_mission()
            
        else:
            response.success = False
            response.message = f"Unknown command: {cmd}"
            
        return response

    def cmd_vel_callback(self, msg):
        self.teleop_vel = [msg.linear.x, msg.linear.y, msg.linear.z]

    def frame_callback(self, msg):
        self.ref_frame = msg.data

    def control_loop(self):
        """Main Control Loop"""
        
        # 1. Handle Teleoperation
        if self.current_mode == "TELEOP":
            self.process_teleop()
            
        # 2. Handle Auto Mode (Simple Check)
        if self.current_mode == "AUTO":
             # Check if we need a new target (Logic ง่ายๆ: ถ้าว่างก็ขอใหม่)
             if self.target_pose is None:
                 self.request_new_mission()
        
        # 3. Publish Robot State (FK & Joints)
        self.publish_state()

    def process_teleop(self):
        """Calculate Joint Velocity from End-Effector Velocity (Jacobian)"""
        vx, vy, vz = self.teleop_vel
        
        if abs(vx) < 0.001 and abs(vy) < 0.001 and abs(vz) < 0.001:
            return # No move

        # Compute Jacobian
        J = self.compute_jacobian(self.joint_angles)
        
        # Velocity Vector
        V = np.array([[vx], [vy], [vz]])
        
        # Rotate V if in Tool Frame (Simple rotation approx)
        # (For this lab, we assume World Frame for simplicity unless rotation is fully implemented)
        # Note: Full rotation logic is complex, sticking to World Frame for robustness first.
        
        # Solve for Joint Velocity: q_dot = pinv(J) * V
        try:
            J_pinv = np.linalg.pinv(J)
            q_dot = J_pinv @ V
            
            # Update Joints (Euler Integration)
            self.joint_angles[0] += q_dot[0,0] * self.dt
            self.joint_angles[1] += q_dot[1,0] * self.dt
            self.joint_angles[2] += q_dot[2,0] * self.dt
            
            # Check Singularity (Condition Number)
            cond = np.linalg.cond(J)
            if cond > 50:
                msg = String()
                msg.data = "Singularity Risk!"
                self.alert_pub.publish(msg)
                
        except Exception as e:
            self.get_logger().error(f"Teleop Math Error: {e}")

    def request_new_mission(self):
        """Call the mission generator service"""
        if not self.mission_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("Waiting for Mission Generator...")
            return

        req = MissionTarget.Request()
        req.request_new_mission = True
        
        future = self.mission_client.call_async(req)
        future.add_done_callback(self.mission_callback)

    def mission_callback(self, future):
        try:
            resp = future.result()
            if resp.valid_mission:
                target = [resp.target.x, resp.target.y, resp.target.z]
                self.get_logger().info(f"Auto Mode: Moving to {target}")
                
                # Move Logic
                q_sol = self.solve_ik_numerical(target, self.joint_angles)
                if q_sol is not None:
                    self.joint_angles = q_sol
                    self.target_pose = None # Reset to ask for next
                else:
                    self.get_logger().warn("Auto Mode: Target Unreachable!")
                    self.target_pose = None # Skip
                    
        except Exception as e:
            self.get_logger().error(f"Mission Call Failed: {e}")

    def solve_ik_numerical(self, target, q_guess, max_iter=50, tol=0.01):
        """Simple Numerical Inverse Kinematics (Newton-Raphson)"""
        q = np.array(q_guess, dtype=float)
        target = np.array(target)
        
        for i in range(max_iter):
            curr_pos = self.forward_kinematics(q)
            error = target - curr_pos
            
            if np.linalg.norm(error) < tol:
                return q.tolist()
            
            J = self.compute_jacobian(q)
            dq = np.linalg.pinv(J) @ error
            q += dq
            
        return None # Failed to converge

    def forward_kinematics(self, q):
        """Compute End Effector Position (x,y,z)"""
        # Derived from DH Parameters or Geometric
        # Based on peeradon structure:
        # J1 (Z rot) -> L1 (Z) -> OffsetY -> J2 (X rot?? No, Y rot) ...
        # Let's use standard T matrix multiplication for 3R
        
        th1, th2, th3 = q
        
        # Simplified Geometric FK for this specific robot
        # Project to 2D plane defined by th1
        r = self.L2 * cos(th2) + self.L3 * cos(th2 + th3)
        z_height = self.L1 + self.L2 * sin(th2) + self.L3 * sin(th2 + th3) + self.OZ
        
        # Add shoulder offset Y
        x = r * cos(th1) - self.OY * sin(th1)
        y = r * sin(th1) + self.OY * cos(th1)
        z = z_height
        
        return np.array([x, y, z])

    def compute_jacobian(self, q):
        """Numerical Jacobian (Finite Difference)"""
        delta = 0.001
        J = np.zeros((3, 3))
        current_pos = self.forward_kinematics(q)
        
        for i in range(3):
            q_d = np.copy(q)
            q_d[i] += delta
            pos_d = self.forward_kinematics(q_d)
            J[:, i] = (pos_d - current_pos) / delta
            
        return J

    def publish_state(self):
        # 1. Publish Joint States
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['joint_1', 'joint_2', 'joint_3']
        js.position = [float(x) for x in self.joint_angles]
        self.joint_pub.publish(js)
        
        # 2. Publish End Effector Pose
        pos = self.forward_kinematics(self.joint_angles)
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = "link_0"
        ps.pose.position.x = pos[0]
        ps.pose.position.y = pos[1]
        ps.pose.position.z = pos[2]
        # Orientation (Fixed Identity for now)
        ps.pose.orientation.w = 1.0
        self.ee_pub.publish(ps)

def main(args=None):
    rclpy.init(args=args)
    node = ArmManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()