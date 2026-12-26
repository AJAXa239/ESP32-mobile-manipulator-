# Wojtek

A mobile base and 3-DOF arm controlled by an ESP32 over WiFi using micro-ROS,
with joystick teleoperation from a ROS 2 Jazzy laptop.

## Architecture

Arduino Joystick Shield --USB--> Python ROS 2 node --> micro-ROS agent (UDP 8888)
--WiFi--> ESP32 --> L298N (drive motors) + PCA9685 (arm servos)

## Status

- Working: ESP32 firmware, micro-ROS connection, base teleop with joystick buttons
- In progress: arm servo output and joystick-to-arm mapping

## Topics

| Topic | Type | Purpose |
|---|---|---|
| /cmd_vel | geometry_msgs/Twist | Mobile base |
| /arm/base/command | std_msgs/Float32 | Waist |
| /arm/shoulder/command | std_msgs/Float32 | Shoulder |
| /arm/elbow/command | std_msgs/Float32 | Elbow |
| /arm/gripper/command | std_msgs/Float32 | Gripper |

## Controls

- Arm mode: Y axis = waist, X axis = shoulder/elbow, F/E = gripper open/close
- Mobile mode: A/B/C/D = forward/right/backward/left
- K = switch between modes

## Setup

1. Flash the ESP32 firmware. Set your WiFi credentials and your laptop's IP in the sketch.
2. Flash the joystick shield sketch to the Arduino.
3. Run the agent: `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888`
4. Run the joystick node: `python3 joystick_teleop.py --ros-args -p serial_port:=/dev/ttyACM0`
