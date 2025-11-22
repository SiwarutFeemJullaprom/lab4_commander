# Lab 4: 3-DOF Robot Arm Commander

Package นี้เป็นการจำลองการควบคุมแขนกล 3 แกน (RRR Robot) โดยรองรับการทำงาน 3 โหมดหลัก: Teleoperation, Inverse Kinematics (IPK), และ Auto Mode ผ่านระบบ ROS2 Services

## 📦 Features
- **Custom URDF:** หุ่นยนต์แขนกล 3 แกน สร้างด้วย Primitive Shapes (Cylinder/Box)
- **Kinematics:** คำนวณ Forward & Inverse Kinematics ด้วย Numerical Method (Jacobian / Newton-Raphson) โดยไม่ใช้ External Library
- **Services:** ใช้ Custom Service `ControllerCommand` เพื่อรวมคำสั่งการควบคุมทั้งหมดไว้จุดเดียว
- **Architecture:** ออกแบบระบบแบบ Centralized Control โดยมี `arm_manager` เป็น Node หลักในการจัดการ State

## 🏗️ System Architecture

![System Architecture Diagram](images/image_6d52f2.png)
*(แผนภาพแสดงการเชื่อมต่อระหว่าง Node, Topic และ Service ภายในระบบ)*

## 🚀 How to Run

### 1. Build & Setup
```bash
cd ~/ros2_ws
colcon build --packages-select lab4_commander
source install/setup.bash
```

### 2. Launch System
คำสั่งนี้จะเปิด RVIZ, Robot State Publisher, และ Node คำนวณทั้งหมด
```bash
ros2 launch lab4_commander final_run.launch.xml
```
### 3. Control Interface (Manual)
เปิด Terminal ใหม่เพื่อรันตัวควบคุมคีย์บอร์ด
```bash
source install/setup.bash
ros2 run lab4_commander manual_control_node.py
```

## Modes of Operation

1. Manual Teleop Mode
ควบคุมความเร็วปลายมือ (End-Effector Velocity) ผ่านคีย์บอร์ด
- w / s : แกน X (+/-)
- a / d : แกน Y (+/-)
- q / e : แกน Z (+/-)
- Spacebar: Emergency Stop
- R: Reset Pose
- x: Quit
หรือสั่งเปลี่ยนโหมดผ่าน Service:
```bash
ros2 service call /controller_command lab4_commander/srv/ControllerCommand "{command_mode: 'TELEOP'}"
```

2. IPK Mode (Specific Target)
สั่งให้หุ่นยนต์เคลื่อนที่ไปยังพิกัด (x, y, z) ที่ระบุ
```bash
ros2 service call /controller_command lab4_commander/srv/ControllerCommand "{command_mode: 'IPK', target: {x: 0.25, y: 0.1, z: 0.3}}"
```

3. Auto Mode (Random Mission)
หุ่นยนต์จะสุ่มเป้าหมายใน Workspace และเคลื่อนที่ไปหาอย่างต่อเนื่อง
```bash
ros2 service call /controller_command lab4_commander/srv/ControllerCommand "{command_mode: 'AUTO'}"
```

4. Reset System
```bash
ros2 service call /controller_command lab4_commander/srv/ControllerCommand "{command_mode: 'RESET'}"
```