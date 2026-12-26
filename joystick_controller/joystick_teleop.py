#!/usr/bin/env python3
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import serial

BUTTON_NAMES = 'ABCDEFK'


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class JoystickTeleop(Node):
    def __init__(self):
        super().__init__('joystick_teleop')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('deadzone', 0.08)
        self.declare_parameter('mobile_speed', 0.6)
        self.declare_parameter('mobile_turn', 0.6)
        self.declare_parameter('arm_rate_deg_s', 45.0)
        self.declare_parameter('gripper_rate_deg_s', 90.0)
        self.declare_parameter('joint_min', 10.0)
        self.declare_parameter('joint_max', 160.0)
        self.declare_parameter('invert_linear', False)
        self.declare_parameter('invert_angular', False)
        self.declare_parameter('invert_waist', False)
        self.declare_parameter('stale_timeout_s', 0.5)

        p = self.get_parameter
        self.port = p('serial_port').value
        self.baud = p('baud_rate').value
        self.deadzone = p('deadzone').value
        self.mobile_speed = p('mobile_speed').value
        self.mobile_turn = p('mobile_turn').value
        self.arm_rate = p('arm_rate_deg_s').value
        self.grip_rate = p('gripper_rate_deg_s').value
        self.jmin = p('joint_min').value
        self.jmax = p('joint_max').value
        self.invert_linear = p('invert_linear').value
        self.invert_angular = p('invert_angular').value
        self.invert_waist = p('invert_waist').value
        self.stale_timeout = p('stale_timeout_s').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.waist_pub = self.create_publisher(Float32, '/arm/base/command', 10)
        self.shoulder_pub = self.create_publisher(Float32, '/arm/shoulder/command', 10)
        self.elbow_pub = self.create_publisher(Float32, '/arm/elbow/command', 10)
        self.gripper_pub = self.create_publisher(Float32, '/arm/gripper/command', 10)

        self.waist = self.shoulder = self.elbow = self.gripper = 110.0

        self.arm_mode = True
        self.prev_k = False
        self.stale_warned = False

        self.last_arm_sent = None
        self.last_arm_time = 0.0

        self.cal_samples = []
        self.calibrated = False
        self.cx = 512.0
        self.cy = 512.0

        self.lock = threading.Lock()
        self.latest = None
        self.last_rx = 0.0
        self.ser = None
        self.running = True
        self.thread = threading.Thread(target=self.reader_loop, daemon=True)
        self.thread.start()

        self.rate_hz = 20.0
        self.timer = self.create_timer(1.0 / self.rate_hz, self.tick)
        self.get_logger().info(
            f'joystick_teleop started (port={self.port}). '
            'Keep the stick centred for ~1s to calibrate.'
        )

    @staticmethod
    def parse(line):
        parts = line.split(',')
        if len(parts) != 9:
            return None
        try:
            vals = [int(v) for v in parts]
        except ValueError:
            return None
        x, y = vals[0], vals[1]
        if not (0 <= x <= 1023 and 0 <= y <= 1023):
            return None
        btn_vals = vals[2:]
        if any(v not in (0, 1) for v in btn_vals):
            return None
        return x, y, dict(zip(BUTTON_NAMES, (bool(v) for v in btn_vals)))

    def reader_loop(self):
        ser = None
        while self.running:
            try:
                if ser is None:
                    ser = serial.Serial(self.port, self.baud, timeout=1)
                    time.sleep(2.0)
                    ser.reset_input_buffer()
                    with self.lock:
                        self.ser = ser
                    self.get_logger().info(f'Opened {self.port}')
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                parsed = self.parse(line)
                if parsed is not None:
                    with self.lock:
                        self.latest = parsed
                        self.last_rx = time.monotonic()
            except (serial.SerialException, OSError) as e:
                if not self.running:
                    break
                self.get_logger().warn(f'Serial problem ({e}); retrying in 1s')
                try:
                    if ser:
                        ser.close()
                except Exception:
                    pass
                ser = None
                with self.lock:
                    self.ser = None
                time.sleep(1.0)

        try:
            if ser:
                ser.close()
        except Exception:
            pass

    def norm(self, raw, center):
        if raw >= center:
            n = (raw - center) / max(1.0, 1023.0 - center)
        else:
            n = (raw - center) / max(1.0, center)
        n = clamp(n, -1.0, 1.0)
        if abs(n) < self.deadzone:
            return 0.0
        sign = 1.0 if n > 0 else -1.0
        return sign * (abs(n) - self.deadzone) / (1.0 - self.deadzone)

    def publish_twist(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def publish_arm(self):
        vals = (
            round(self.waist, 1),
            round(self.shoulder, 1),
            round(self.elbow, 1),
            round(self.gripper, 1),
        )
        now = time.monotonic()
        if vals == self.last_arm_sent and now - self.last_arm_time < 1.0:
            return
        self.last_arm_sent = vals
        self.last_arm_time = now
        for pub, val in (
            (self.waist_pub, self.waist),
            (self.shoulder_pub, self.shoulder),
            (self.elbow_pub, self.elbow),
            (self.gripper_pub, self.gripper),
        ):
            m = Float32()
            m.data = float(clamp(val, self.jmin, self.jmax))
            pub.publish(m)

    def tick(self):
        with self.lock:
            state = self.latest
            last_rx = self.last_rx
        if state is None:
            return

        if time.monotonic() - last_rx > self.stale_timeout:
            if not self.stale_warned:
                self.get_logger().warn('No joystick data - sending zero velocity')
                self.stale_warned = True
            self.publish_twist(0.0, 0.0)
            return
        self.stale_warned = False

        x, y, btn = state

        if not self.calibrated:
            self.cal_samples.append((x, y))
            if len(self.cal_samples) >= int(self.rate_hz):
                self.cx = sum(s[0] for s in self.cal_samples) / len(self.cal_samples)
                self.cy = sum(s[1] for s in self.cal_samples) / len(self.cal_samples)
                self.calibrated = True
                self.prev_k = btn['K']
                self.get_logger().info(
                    f'Calibrated centre: x={self.cx:.0f}, y={self.cy:.0f}'
                )
            return

        if btn['K'] and not self.prev_k:
            self.arm_mode = not self.arm_mode
            self.publish_twist(0.0, 0.0)
            self.get_logger().info('ARM MODE' if self.arm_mode else 'MOBILE MODE')
        self.prev_k = btn['K']

        dt = 1.0 / self.rate_hz

        # Joystick drives mobile base: Y -> forward/back, X -> left/right
        linear_norm = self.norm(y, self.cy)
        angular_norm = self.norm(x, self.cx)
        if self.invert_linear:
            linear_norm = -linear_norm
        if self.invert_angular:
            angular_norm = -angular_norm
        self.publish_twist(linear_norm * self.mobile_speed, angular_norm * self.mobile_turn)

        # Buttons move arm: A = forward, C = backward, D = left, B = right
        waist_dir = 1.0 if btn['D'] else (-1.0 if btn['B'] else 0.0)
        if self.invert_waist:
            waist_dir = -waist_dir
        self.waist += waist_dir * self.arm_rate * dt

        if btn['A']:
            self.shoulder -= self.arm_rate * dt
            self.elbow -= self.arm_rate * dt
        if btn['C']:
            self.shoulder += self.arm_rate * dt
            self.elbow += self.arm_rate * dt

        if btn['F']:
            self.gripper += self.grip_rate * dt
        if btn['E']:
            self.gripper -= self.grip_rate * dt

        self.waist = clamp(self.waist, self.jmin, self.jmax)
        self.shoulder = clamp(self.shoulder, self.jmin, self.jmax)
        self.elbow = clamp(self.elbow, self.jmin, self.jmax)
        self.gripper = clamp(self.gripper, self.jmin, self.jmax)
        self.publish_arm()

    def destroy_node(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        with self.lock:
            ser = self.ser
            self.ser = None
        try:
            if ser:
                ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JoystickTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_twist(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
