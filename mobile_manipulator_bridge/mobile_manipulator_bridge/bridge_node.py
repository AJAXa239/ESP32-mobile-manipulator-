
from rclpy.task import Future
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32


class MobileManipulatorBridge(Node):

    def __init__(self):
        super().__init__('mobile_manipulator_bridge')

        # DRY RUN ONLY:
        # ESP32 publishers exist, but hardware output remains blocked.
        self.dry_run = True
        # Hardware output requires BOTH conditions to be enabled.
        # Keep these settings disabled during integration testing.
        self.declare_parameter(
            'enable_hardware_output',
            False
        )

        self.hardware_output_enabled = (
            self.get_parameter('enable_hardware_output').value
        )

        # Two independent safety conditions.
        self.get_logger().info(
            f"DRY RUN: {self.dry_run}"
        )

        self.get_logger().info(
            f"HARDWARE OUTPUT: {self.hardware_output_enabled}"
        )

        # Servo conversion configuration (DRY RUN ONLY).
        # Joint 1-3 directions are provisional pending physical calibration.
        self.servo_mapping = {
            'joint_1': {
                'channel': 9,
                'offset': 110.0,
                'direction': 1.0,
            },
            'joint_2': {
                'channel': 11,
                'offset': 110.0,
                'direction': 1.0,
            },
            'joint_3': {
                'channel': 12,
                'offset': 10.0,
                'direction': 1.0,
            },
            'joint_6': {
                'channel': 15,
                'offset': 110.0,
                'direction': 1.0,
            },
        }

        self.servo_angle_limits = (0.0, 180.0)

        # Publish commanded/simulated joint states for RViz and MoveIt.
        # These are NOT measured servo positions and do NOT send commands
        # to the ESP32.
        self.commanded_state_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )
        
        # ESP32 command publishers.
        # Creating publishers does not send commands.
        self.servo_publishers = {
            'joint_1': self.create_publisher(
                Float32, '/arm/base/command', 10
            ),
            'joint_2': self.create_publisher(
                Float32, '/arm/shoulder/command', 10
            ),
            'joint_3': self.create_publisher(
                Float32, '/arm/elbow/command', 10
            ),
            'joint_6': self.create_publisher(
                Float32, '/arm/gripper/command', 10
            ),
        }

        self.joint_state_names = [
            'left_front_wheel_joint',
            'left_rear_wheel_joint',
            'right_front_wheel_joint',
            'right_rear_wheel_joint',
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_6',
        ]

        self.joint_state_positions = {
            name: 0.0 for name in self.joint_state_names
        }

        self.joint_state_timer = self.create_timer(
            0.02,
            self.publish_commanded_joint_states
        )

        self.controllers = {
            'arm': {
                'action_name': '/arm_controller/follow_joint_trajectory',
                'joints': ['joint_1', 'joint_2', 'joint_3'],
                'limits': {
                    'joint_1': (-1.9199, 1.2217),
                    'joint_2': (-1.9199, 1.2217),
                    'joint_3': (-0.1745, 2.9671),
                },
            },
            'gripper': {
                'action_name': '/gripper_controller/follow_joint_trajectory',
                'joints': ['joint_6'],
                'limits': {
                    'joint_6': (-0.6981, 1.3963),
                },
            },
        }

        self.action_servers = []

        for controller_name, config in self.controllers.items():

            async def execute_callback(
                goal,
                name=controller_name
            ):
                return await self.execute_trajectory(goal, name)

            server = ActionServer(
                self,
                FollowJointTrajectory,
                config['action_name'],
                execute_callback=execute_callback,
                goal_callback=lambda goal, name=controller_name:
                    self.validate_goal(goal, name),
                cancel_callback=self.cancel_callback,
            )

            self.action_servers.append(server)

            self.get_logger().info(
                f"Action server ready: {config['action_name']}"
            )

        self.get_logger().info("----------------------------------")
        self.get_logger().info("Mobile Manipulator Bridge Started")
        self.get_logger().info("MODE: DRY RUN")
        self.get_logger().info("ESP32 publishing: DISABLED")
        self.get_logger().info("----------------------------------")
        
    def convert_joint_to_servo(self, joint_name, position_rad):

        mapping = self.servo_mapping[joint_name]

        position_deg = math.degrees(position_rad)

        servo_angle = (
            mapping['offset']
            + mapping['direction'] * position_deg
        )

        lower, upper = self.servo_angle_limits

        if not math.isfinite(servo_angle):
            raise ValueError(
                f"Invalid servo angle for {joint_name}"
            )

        if not lower <= servo_angle <= upper:
            raise ValueError(
                f"{joint_name}: calculated servo angle "
                f"{servo_angle:.2f} degrees is outside "
                f"{lower:.1f}-{upper:.1f} degrees"
            )

        return mapping['channel'], servo_angle
        
    def publish_servo_commands(self, servo_commands):

        if self.dry_run or not self.hardware_output_enabled:
            self.get_logger().debug(
                "HARDWARE OUTPUT BLOCKED: safety gate is active."
            )
            return

        for joint_name, (channel, angle) in servo_commands.items():
            msg = Float32()
            msg.data = float(angle)
            self.servo_publishers[joint_name].publish(msg)

            self.get_logger().info(
                f"Published {joint_name}: "
                f"channel {channel}, angle {angle:.2f} degrees"
            )

    def publish_commanded_joint_states(self):
        msg = JointState()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_state_names)

        msg.position = [
            self.joint_state_positions[name]
            for name in self.joint_state_names
        ]

        self.commanded_state_pub.publish(msg)

    def validate_goal(self, goal, controller_name):

        config = self.controllers[controller_name]
        trajectory = goal.trajectory
        expected_joints = config['joints']

        if goal.multi_dof_trajectory.joint_names:
            self.get_logger().error(
                "Rejected: Multi-DOF trajectories are not supported."
            )
            return GoalResponse.REJECT

        if trajectory.joint_names is None:
            return GoalResponse.REJECT

        if len(trajectory.joint_names) != len(expected_joints):
            self.get_logger().error(
                f"Rejected {controller_name}: incorrect joint count."
            )
            return GoalResponse.REJECT

        if set(trajectory.joint_names) != set(expected_joints):
            self.get_logger().error(
                f"Rejected {controller_name}: joint names do not match."
            )
            return GoalResponse.REJECT

        if not trajectory.points:
            self.get_logger().error(
                f"Rejected {controller_name}: trajectory has no points."
            )
            return GoalResponse.REJECT

        previous_time = -1.0

        for index, point in enumerate(trajectory.points):

            if len(point.positions) != len(trajectory.joint_names):
                self.get_logger().error(
                    f"Rejected: point {index} has an invalid position count."
                )
                return GoalResponse.REJECT

            if not all(math.isfinite(value) for value in point.positions):
                self.get_logger().error(
                    f"Rejected: point {index} contains non-finite positions."
                )
                return GoalResponse.REJECT

            if point.velocities and (
                len(point.velocities) != len(trajectory.joint_names)
            ):
                return GoalResponse.REJECT

            if point.accelerations and (
                len(point.accelerations) != len(trajectory.joint_names)
            ):
                return GoalResponse.REJECT

            if point.effort and (
                len(point.effort) != len(trajectory.joint_names)
            ):
                return GoalResponse.REJECT

            optional_arrays = (
                point.velocities,
                point.accelerations,
                point.effort,
            )

            for values in optional_arrays:
                if not all(math.isfinite(value) for value in values):
                    return GoalResponse.REJECT

            point_time = (
                point.time_from_start.sec
                + point.time_from_start.nanosec / 1_000_000_000.0
            )

            if point_time < 0 or point_time <= previous_time:
                self.get_logger().error(
                    f"Rejected: invalid timing at point {index}."
                )
                return GoalResponse.REJECT

            previous_time = point_time

            for joint_name, position in zip(
                trajectory.joint_names, point.positions
            ):
                lower, upper = config['limits'][joint_name]

                if position < lower or position > upper:
                    self.get_logger().error(
                        f"Rejected: {joint_name} position "
                        f"{position:.4f} rad is outside its limits."
                    )
                    return GoalResponse.REJECT

        self.get_logger().info(
            f"Accepted trajectory structure for {controller_name}."
        )

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):

        self.get_logger().warning("Trajectory cancellation requested.")

        return CancelResponse.ACCEPT

    async def wait_until_or_cancel(self, target_time, goal_handle):
        # Dry-run scheduler: check cancellation at least every 50 ms.
        while True:
            if goal_handle.is_cancel_requested:
                return False

            remaining = target_time - time.monotonic()
            if remaining <= 0.0:
                return True

            wait_duration = min(0.05, remaining)
            wait_future = Future()

            def timer_callback():
                if not wait_future.done():
                    wait_future.set_result(None)

            wait_timer = self.create_timer(
                wait_duration,
                timer_callback
            )

            try:
                await wait_future
            finally:
                self.destroy_timer(wait_timer)

    async def execute_trajectory(self, goal_handle, controller_name):

        trajectory = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()

        joint_names = trajectory.joint_names
        points = trajectory.points

        self.get_logger().info(
            f"DRY-RUN START: {controller_name.upper()}, "
            f"{len(points)} points"
        )

        # FollowJointTrajectory.header.stamp is the requested start time.
        # A zero stamp means start as soon as possible. A future stamp delays
        # dry-run processing until that time; a past stamp starts immediately.
        stamp = trajectory.header.stamp
        requested_start_ns = (
            int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        )
        now_ns = self.get_clock().now().nanoseconds

        start_delay = 0.0
        if requested_start_ns != 0:
            start_delay = max(
                0.0,
                (requested_start_ns - now_ns) / 1_000_000_000.0
            )

        execution_start = time.monotonic() + start_delay

        if start_delay > 0.0:
            self.get_logger().info(
                f"Trajectory scheduled to start in {start_delay:.3f} seconds."
            )

        for index, point in enumerate(points):

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = -1
                result.error_string = "Trajectory cancelled."
                self.get_logger().warning("Trajectory cancelled.")
                return result

            point_time = (
                point.time_from_start.sec
                + point.time_from_start.nanosec / 1_000_000_000.0
            )

            target_time = execution_start + point_time
            completed_wait = await self.wait_until_or_cancel(
                target_time,
                goal_handle
            )

            if not completed_wait or goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = -1
                result.error_string = "Trajectory cancelled."
                self.get_logger().warning("Trajectory cancelled.")
                return result

            servo_commands = {}
            ordered_positions = {}

            for joint_name, position in zip(
                joint_names, point.positions
            ):
                try:
                    channel, angle = self.convert_joint_to_servo(
                        joint_name, position
                    )
                    servo_commands[joint_name] = (channel, angle)

                except ValueError as error:
                    self.get_logger().error(str(error))
                    goal_handle.abort()
                    result.error_code = -1
                    result.error_string = str(error)
                    return result

                ordered_positions[joint_name] = position

                self.get_logger().debug(
                    f"DRY-RUN CONVERSION: {joint_name}="
                    f"{position:.5f} rad -> {angle:.2f} deg "
                    f"(PCA9685 channel {channel})"
                )

            self.publish_servo_commands(servo_commands)

            for joint_name, position in ordered_positions.items():
                self.joint_state_positions[joint_name] = position

            self.publish_commanded_joint_states()

            feedback = FollowJointTrajectory.Feedback()
            feedback.joint_names = joint_names

            desired = JointTrajectoryPoint()
            desired.positions = list(point.positions)
            desired.velocities = list(point.velocities)
            desired.accelerations = list(point.accelerations)
            desired.effort = list(point.effort)
            desired.time_from_start = point.time_from_start

            feedback.desired = desired
            goal_handle.publish_feedback(feedback)

            if (
                index == 0
                or index == len(points) - 1
                or (index + 1) % 25 == 0
            ):
                self.get_logger().info(
                    f"DRY-RUN POINT {index + 1}/{len(points)} "
                    f"at {point_time:.3f} seconds"
                )

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.error_code = -1
            result.error_string = "Trajectory cancelled."
            return result

        result.error_code = 0
        result.error_string = (
            "Dry-run trajectory processed successfully. "
            "No ESP32 or servo commands were sent."
        )

        goal_handle.succeed()

        self.get_logger().info(
            f"DRY-RUN COMPLETE: {controller_name.upper()}"
        )
        self.get_logger().info(
            "No commands were sent to the ESP32."
        )

        return result


def main(args=None):

    rclpy.init(args=args)

    node = MobileManipulatorBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
