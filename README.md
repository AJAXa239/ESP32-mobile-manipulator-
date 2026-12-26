### Wojtek

A wireless mobile manipulator: an ESP32-driven differential-drive base with a 3-DOF arm and gripper, controlled over WiFi through micro-ROS and ROS 2 Jazzy, with a physical joystick for teleoperation.

## Mobile manipulator
Developed a Python ROS 2 teleoperation node that reads an Arduino joystick shield over USB serial at 20 Hz, with centre calibration, deadzone filtering, input validation, arm/mobile mode switching, and automatic stops on stale input (0.5 s) or a lost command stream (2 s).
<p align="left">
  <img src="20261208_102944.jpg" width="600" alt="Wojtek robot"/>
</p>

## Demo 1
Diagnosed and fixed micro-ROS connectivity failures, including a DDS domain and discovery-port mismatch in the agent, an RMW mismatch between the agent and host, and ESP32 WiFi power-saving delaying packets, which restored reliable command delivery.
<p align="left">
  <img src="63ae1add-f360-495a-8e3a-26dbac2dcfb7.gif" width="600" alt="Wojtek robot"/>
</p>

## FreeCAD Design
The mobile base was designed from scratch in FreeCAD to serve as the platform for the manipulator arm. It is a differential-drive chassis that carries the drive motors, 
the electronics and the 3-DOF arm. Modelling it in CAD made it possible to plan the layout around the actual components, 
with a low centre of gravity so the base stays stable when the arm extends.
<p align="left">
  <img src="IMG-20261212-WA0000.jpg" width="600" alt="Wojtek robot"/>
</p>

## Internal Connection
The ESP32 is the central controller and connects to two drivers. It drives the two DC motors through an L298N motor driver, using GPIO 14, 27 and 26 for the left motor and GPIO 32, 25 and 33 for the right, with PWM on the enable pins for speed control. The four arm servos are driven through a PCA9685 PWM servo driver over I2C (SDA on GPIO 21, SCL on GPIO 22), with the waist, shoulder, elbow and gripper on channels 9, 11, 12 and 15. The motors and servos run from their own external supplies instead of the ESP32, and all grounds are shared so the control signals work reliably.
<p align="left">
  <img src="20261125_202455.jpg" lenght="300" width="600" alt="Wojtek robot"/>
</p>

## Status

| Component | State |
|---|---|
| ESP32 firmware (compiles, flashes, connects to WiFi and the micro-ROS agent) | Working |
| Mobile base teleop with joystick buttons (mobile mode) | Working |
| USB joystick reader and ROS 2 publishing node | Working |
| Arm servo output through the PCA9685 | In progress (hardware bring-up) |
| Joystick-to-arm control | In progress |
| Cartesian inverse kinematics | Not integrated |

## Overview

Wojtek runs micro-ROS on an ESP32, so the robot is a node in a normal ROS 2 graph even though the microcontroller can't run ROS 2 itself. A small bridge process, the micro-ROS agent, translates between the ESP32 and the laptop.

The robot is controlled from an Arduino Joystick Shield connected to the laptop by USB. A Python ROS 2 node reads the joystick, then publishes velocity commands for the base and angle commands for the arm. Because everything uses standard ROS 2 topics, any other publisher (a keyboard teleop, a planner, a script) can drive the robot without changes to the firmware.

## System architecture

```
Arduino Joystick Shield
        |
        | USB serial (115200 baud)
        v
Laptop (Linux, ROS 2 Jazzy)
  joystick_teleop.py  (ROS 2 node)
        |
        v
micro-ROS agent (UDP, port 8888)
        |
        | WiFi
        v
ESP32 (micro-ROS client)
        |
        +--> L298N  --> left and right drive motors
        |
        +--> PCA9685 --> waist, shoulder, elbow, gripper servos
```

## Demo2
<p align="left">
  <img src="converted.gif" width="600" alt="Wojtek robot"/>
</p>

### Controller board
- ESP32 Dev Module (Arduino IDE, ESP32 Arduino core 3.x)

### Mobile base: L298N

| Function | ESP32 GPIO |
|---|---:|
| Left motor enable (ENA) | 14 |
| Left motor IN1 | 27 |
| Left motor IN2 | 26 |
| Right motor enable (ENB) | 32 |
| Right motor IN3 | 25 |
| Right motor IN4 | 33 |

Motor PWM runs at 1 kHz with 8-bit resolution. Speed comes from the PWM duty on the enable pins and direction from the IN pins.

### Arm: PCA9685 servo driver
- I2C address `0x40`, SDA on GPIO 21, SCL on GPIO 22
- 50 Hz servo frequency
- The servos need their own external supply on the PCA9685 V+ terminal, with the ground shared with the ESP32. The ESP32's 3.3 V only powers the driver's logic.

| Joint | PCA9685 channel | Reference angle |
|---|---:|---:|
| Waist | 9 | 110 deg |
| Shoulder | 11 | 110 deg |
| Elbow | 12 | 110 deg |
| Gripper | 15 | 110 deg |

Link lengths: shoulder to elbow 120.3 mm, elbow to end effector 143 mm, so the maximum straight reach is 263.3 mm.

### Joystick controller
Arduino Joystick Shield V1.0: two analog axes (X, Y) and seven buttons (A, B, C, D, E, F, K).

## ROS 2 interface

The ESP32 subscribes to these topics:

| Topic | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Mobile base |
| `/arm/base/command` | `std_msgs/msg/Float32` | Waist angle (deg) |
| `/arm/shoulder/command` | `std_msgs/msg/Float32` | Shoulder angle (deg) |
| `/arm/elbow/command` | `std_msgs/msg/Float32` | Elbow angle (deg) |
| `/arm/gripper/command` | `std_msgs/msg/Float32` | Gripper angle (deg) |

`/cmd_vel` is treated as a normalized value from -1 to 1 on `linear.x` and `angular.z`, not as metres per second. The firmware mixes it into wheel speeds with `left = linear - angular` and `right = linear + angular`, clamped to the valid range.

## Controls

The **K** button switches between two modes. Only the active mode publishes commands.

**Arm mode** (default)

| Input | Action |
|---|---|
| Joystick Y axis | Waist rotation |
| Joystick X axis | Coordinated shoulder and elbow movement |
| F | Open gripper |
| E | Close gripper |

The X axis maps to angles as: negative X = 160 deg, centre = 110 deg, positive X = 10 deg, with the joint range limited to 10 to 160 deg.

**Mobile mode**

| Button | Action |
|---|---|
| A | Forward |
| B | Right |
| C | Backward |
| D | Left |

By default the arm follows the stick position directly, so releasing the stick returns it to the reference pose. To make the stick change the angle gradually and hold the pose when released, start the node with `-p arm_style:=incremental`.

## Safety behavior

- **Command timeout:** if no `/cmd_vel` message arrives for 2 seconds, the firmware stops the drive motors.
- **Stale joystick data:** if the joystick node receives no serial data for 0.5 seconds, it publishes zero velocity.
- **Mode switch:** switching modes publishes one zero velocity command, so a held button can't leave the base running.
- **Input validation:** the node discards any serial line that isn't exactly nine numeric fields in range. The firmware rejects non-finite values and clamps servo angles to 0 to 180 deg.
- **Startup:** the node calibrates the stick centre from the first second of data and ignores a K button that is already held, so keep the stick untouched while it starts.

None of these replace a physical power switch. Keep the robot off the ground or ready to cut power when testing.

## Repository structure

```
wojtek/
├── firmware/
│   ├── mobile_robot/
│   │   └── mobile_robot.ino        # ESP32 micro-ROS firmware
│   └── joystick_shield/
│       └── joystick_shield.ino     # Arduino shield sketch
├── ros2/
│   └── joystick_controller/
│       └── joystick_teleop.py      # USB reader and ROS 2 publisher
├── docs/
│   ├── images/
│   └── gifs/
└── README.md
```

## Requirements

- Linux with ROS 2 Jazzy
- A micro-ROS agent built or installed for your ROS 2 setup (for example in `~/microros_ws`)
- Arduino IDE with the ESP32 core 3.x, plus the `micro_ros_arduino` and `Adafruit PWM Servo Driver` libraries
- Python 3 with `pyserial` (`pip install pyserial`)

## Setup

### 1. Configure and flash the ESP32

Open `firmware/mobile_robot/mobile_robot.ino` and set:

```cpp
char WIFI_SSID[]     = "YOUR_SSID";
char WIFI_PASSWORD[] = "YOUR_PASSWORD";
char agent_ip[]      = "YOUR_LAPTOP_IP";   // from `hostname -I`
```

Your laptop's IP can change between sessions, so check it each time (or reserve a fixed address in your router). Flash the board with the Arduino IDE.

### 2. Flash the joystick shield

Upload `firmware/joystick_shield/joystick_shield.ino` to the Arduino. Close the Serial Monitor afterward, because only one program can open the port.

### 3. Run the system

```bash
# Terminal 1: the micro-ROS agent
source /opt/ros/jazzy/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

Reset the ESP32 after the agent is running, and wait for `micro-ROS ready` in its Serial Monitor.

```bash
# Terminal 2: the joystick node (keep the stick centred for the first second)
source /opt/ros/jazzy/setup.bash
python3 ros2/joystick_controller/joystick_teleop.py --ros-args -p serial_port:=/dev/ttyACM0
```

Find your joystick port with `ls /dev/ttyACM* /dev/ttyUSB*`. If you get a permission error, add yourself to the `dialout` group (`sudo usermod -aG dialout $USER`) and log in again.

### Node parameters

| Parameter | Default | Meaning |
|---|---|---|
| `serial_port` | `/dev/ttyACM0` | Joystick shield port |
| `arm_style` | `absolute` | `absolute` or `incremental` |
| `deadzone` | `0.08` | Stick deadzone (0 to 1) |
| `mobile_speed` / `mobile_turn` | `0.6` | Normalized speed in mobile mode |
| `invert_x` / `invert_waist` | `false` | Flip an axis direction |
| `joint_min` / `joint_max` | `10` / `160` | Arm angle limits (deg) |

## Verifying it works

Check the ROS side first, then the hardware. Topic output proves messages are flowing, not that anything moved.

```bash
ros2 topic echo /arm/shoulder/command         # values move between 10 and 160 in arm mode
ros2 topic echo /cmd_vel                      # linear.x and angular.z change in mobile mode
ros2 topic info /arm/shoulder/command -v      # one publisher and one subscriber (the ESP32)
```

The ESP32 Serial Monitor (115200 baud) prints `ARM shoulder = ...` lines when arm commands arrive, which separates "commands aren't arriving" from "servos aren't moving".

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| ESP32 stops at `micro-ROS error at line N` and reboots | The agent isn't running, the IP in the sketch is wrong, or a stale session remains. Restart the agent, then reset the ESP32. |
| Topics don't appear in `ros2 topic list` | Domain or middleware mismatch. The agent's discovery port defaults to 7400 (domain 0) regardless of `ROS_DOMAIN_ID`, so use domain 0 or pass the agent's `-d` option. Set the same `RMW_IMPLEMENTATION` everywhere. |
| Commands arrive in bursts with 10 to 20 second silences | WiFi power-saving. The firmware calls `WiFi.setSleep(false)`, so confirm that line is present. |
| Base moves but the arm doesn't | Check that the node is in arm mode, the PCA9685 reports ready at boot, the servo supply is connected to V+ with a shared ground, and the channel numbers match your wiring. |
| Joystick node shows no data | The wrong port, or the Arduino Serial Monitor still has it open. |
| Joystick node says nothing after calibration and the arm never moves | A stuck K button toggled the mode. Check that K reads 0 at rest. |
| Car veers instead of driving straight | Tune `LEFT_MOTOR_TRIM` and `RIGHT_MOTOR_TRIM` in the firmware. A trim above 1.0 clips to full power at lower commands, which can make turning worse. |
| Compile fails with `undefined reference to setup/loop` | The sketch file is incomplete or the wrong sketch is being built. Confirm it contains both functions and the folder name matches the `.ino` name. |

## Known limitations

- The arm uses a direct angle mapping. The geometry for inverse kinematics is defined, but it isn't integrated, validated, or used for control.
- The servo pulse range in the firmware is wide and uncalibrated. Calibrate each joint before relying on the full 10 to 160 deg range.
- The agent IP is compiled into the firmware, so a changed laptop IP means reflashing.
- There is no encoder or position feedback, so the commanded arm angle is assumed, not measured.

## Roadmap

- Confirm and calibrate arm motion on all four joints
- Inverse kinematics for end-effector control
- Independent shoulder and elbow control instead of the coupled mapping
- A launch file that starts the agent and joystick node together
- Wheel encoders for measured motion

## License

Choose a license (for example MIT) and add a `LICENSE` file.
