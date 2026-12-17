"""
PID Balancing Controller Node for Self-Balancing Robot.

Subscribes to:
  - /imu (sensor_msgs/msg/Imu): Chassis orientation & angular velocity.
  - /joint_states (sensor_msgs/msg/JointState): Wheel positions & velocities from encoders.
  - /cmd_vel (geometry_msgs/msg/Twist, optional): Target velocity and steering commands.

Publishes to:
  - /diff_drive_controller/cmd_vel (geometry_msgs/msg/TwistStamped): Motor velocity commands.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult

from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import Twist, TwistStamped


def euler_from_quaternion(x: float, y: float, z: float, w: float):
    """
    Convert a quaternion into Euler angles (roll, pitch, yaw) in radians.
    """
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class BalancingPIDController(Node):

    def __init__(self):
        super().__init__('pid_controller')

        # Declare parameters with default values
        self.declare_parameter('kp_pitch', 25.0)
        self.declare_parameter('ki_pitch', 0.5)
        self.declare_parameter('kd_pitch', 1.8)

        self.declare_parameter('kp_speed', 0.4)
        self.declare_parameter('ki_speed', 0.005)

        self.declare_parameter('target_pitch_offset', 0.0)  # Radians (adjusts for CoG offset)
        self.declare_parameter('tilt_axis', 'roll')         # 'roll' because wheel axle is X-axis
        self.declare_parameter('invert_tilt', False)        # Flip tilt sign if needed
        self.declare_parameter('invert_motor', False)       # Flip output direction if needed

        self.declare_parameter('kd_yaw', 0.5)              # Yaw rate damping to prevent turning

        self.declare_parameter('wheel_radius', 0.0325)      # Meters
        self.declare_parameter('wheel_separation', 0.2110)  # Meters

        self.declare_parameter('left_wheel_joint', 'l_Left_Motor001__to__l_Left_Wheel001')
        self.declare_parameter('right_wheel_joint', 'l_Right_Motor001__to__l_Right_Wheel001')

        self.declare_parameter('max_tilt_angle', 1.4)       # ~80 degrees cutoff
        self.declare_parameter('max_integral', 2.0)         # Anti-windup limit
        self.declare_parameter('max_cmd_vel', 2.5)          # Maximum linear.x command (m/s)
        self.declare_parameter('control_rate', 100.0)       # Loop frequency in Hz

        # Load parameter values
        self._load_parameters()
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # Internal sensor states
        self.has_imu_data = False
        self.current_tilt = 0.0
        self.current_tilt_rate = 0.0
        self.current_yaw_rate = 0.0

        self.has_joint_data = False
        self.left_wheel_pos = 0.0
        self.right_wheel_pos = 0.0
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.measured_linear_vel = 0.0
        self.measured_linear_pos = 0.0

        # Command targets (teleop / setpoints)
        self.target_linear_vel = 0.0
        self.target_yaw_rate = 0.0

        # Controller integrator states
        self.pitch_integral = 0.0
        self.speed_integral = 0.0
        self.last_time = None
        self.last_log_time = self.get_clock().now()

        # Subscriptions
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu',
            self._imu_callback,
            10
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            10
        )

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self._cmd_vel_callback,
            10
        )

        # Publisher for actuation to diff_drive_controller
        self.motor_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        # Control loop timer
        timer_period = 1.0 / self.control_rate
        self.timer = self.create_timer(timer_period, self._control_loop)

        self.get_logger().info(
            'Balancing PID Controller initialized.\n'
            '  Subscribing to: /imu, /joint_states, /cmd_vel\n'
            '  Publishing TwistStamped to: /diff_drive_controller/cmd_vel\n'
            f'  Tilt axis: {self.tilt_axis}'
        )

    def _load_parameters(self):
        self.kp_pitch = self.get_parameter('kp_pitch').value
        self.ki_pitch = self.get_parameter('ki_pitch').value
        self.kd_pitch = self.get_parameter('kd_pitch').value

        self.kp_speed = self.get_parameter('kp_speed').value
        self.ki_speed = self.get_parameter('ki_speed').value

        self.target_pitch_offset = self.get_parameter('target_pitch_offset').value
        self.tilt_axis = self.get_parameter('tilt_axis').value
        self.invert_tilt = self.get_parameter('invert_tilt').value
        self.invert_motor = self.get_parameter('invert_motor').value
        self.kd_yaw = self.get_parameter('kd_yaw').value

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value

        self.left_wheel_joint = self.get_parameter('left_wheel_joint').value
        self.right_wheel_joint = self.get_parameter('right_wheel_joint').value

        self.max_tilt_angle = self.get_parameter('max_tilt_angle').value
        self.max_integral = self.get_parameter('max_integral').value
        self.max_cmd_vel = self.get_parameter('max_cmd_vel').value
        self.control_rate = self.get_parameter('control_rate').value

    def _on_parameter_change(self, params):
        for param in params:
            if param.name == 'kp_pitch':
                self.kp_pitch = param.value
            elif param.name == 'ki_pitch':
                self.ki_pitch = param.value
            elif param.name == 'kd_pitch':
                self.kd_pitch = param.value
            elif param.name == 'kp_speed':
                self.kp_speed = param.value
            elif param.name == 'ki_speed':
                self.ki_speed = param.value
            elif param.name == 'kd_yaw':
                self.kd_yaw = param.value
            elif param.name == 'target_pitch_offset':
                self.target_pitch_offset = param.value
            elif param.name == 'invert_tilt':
                self.invert_tilt = param.value
            elif param.name == 'invert_motor':
                self.invert_motor = param.value
            elif param.name == 'max_cmd_vel':
                self.max_cmd_vel = param.value
            elif param.name == 'max_tilt_angle':
                self.max_tilt_angle = param.value
            elif param.name == 'tilt_axis':
                self.tilt_axis = param.value
        return SetParametersResult(successful=True)

    def _imu_callback(self, msg: Imu):
        roll, pitch, yaw = euler_from_quaternion(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        )

        if self.tilt_axis == 'roll':
            tilt = -roll
            tilt_rate = -msg.angular_velocity.x
        else:
            tilt = pitch
            tilt_rate = msg.angular_velocity.y

        if self.invert_tilt:
            tilt = -tilt
            tilt_rate = -tilt_rate

        self.current_tilt = tilt
        self.current_tilt_rate = tilt_rate
        self.current_yaw_rate = msg.angular_velocity.z
        self.has_imu_data = True

    def _joint_state_callback(self, msg: JointState):
        try:
            l_idx = msg.name.index(self.left_wheel_joint)
            r_idx = msg.name.index(self.right_wheel_joint)
        except ValueError:
            return

        self.left_wheel_pos = msg.position[l_idx]
        self.right_wheel_pos = msg.position[r_idx]

        if len(msg.velocity) > max(l_idx, r_idx):
            self.left_wheel_vel = msg.velocity[l_idx]
            self.right_wheel_vel = msg.velocity[r_idx]
        else:
            self.left_wheel_vel = 0.0
            self.right_wheel_vel = 0.0

        avg_wheel_vel = (self.left_wheel_vel - self.right_wheel_vel) / 2.0
        self.measured_linear_vel = avg_wheel_vel * self.wheel_radius

        avg_wheel_pos = (self.left_wheel_pos - self.right_wheel_pos) / 2.0
        self.measured_linear_pos = avg_wheel_pos * self.wheel_radius

        self.has_joint_data = True

    def _cmd_vel_callback(self, msg: Twist):
        self.target_linear_vel = msg.linear.x
        self.target_yaw_rate = msg.angular.z

    def _control_loop(self):
        current_time = self.get_clock().now()

        if self.last_time is None:
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        if dt <= 0.0 or dt > 0.5:
            return

        # Wait until sensor feedback is available
        if not self.has_imu_data:
            return

        is_fallen = abs(self.current_tilt) > self.max_tilt_angle

        # 1. Fall detection / Safety cut-off
        if is_fallen:
            self.pitch_integral = 0.0
            self.speed_integral = 0.0
            stop_msg = TwistStamped()
            stop_msg.header.stamp = current_time.to_msg()
            stop_msg.header.frame_id = 'l_Chassis001'
            self.motor_pub.publish(stop_msg)
            cmd_linear_x = 0.0
        else:
            # 2. Outer Loop: Encoder / Speed control
            speed_error = self.target_linear_vel - self.measured_linear_vel
            self.speed_integral += speed_error * dt
            self.speed_integral = max(min(self.speed_integral, self.max_integral), -self.max_integral)

            speed_tilt_adjustment = (
                self.kp_speed * speed_error +
                self.ki_speed * self.speed_integral
            )
            # Limit maximum tilt adjustment from speed loop to ±0.1 rad (~5.7 deg) to protect balance
            speed_tilt_adjustment = max(min(speed_tilt_adjustment, 0.1), -0.1)

            # 3. Inner Loop: Balance / Tilt control
            # '+' sign ensures forward velocity drift tilts robot backward to brake
            target_tilt = self.target_pitch_offset + speed_tilt_adjustment
            pitch_error = self.current_tilt - target_tilt

            self.pitch_integral += pitch_error * dt
            self.pitch_integral = max(min(self.pitch_integral, self.max_integral), -self.max_integral)

            pitch_derivative = self.current_tilt_rate

            balance_output = (
                self.kp_pitch * pitch_error +
                self.ki_pitch * self.pitch_integral +
                self.kd_pitch * pitch_derivative
            )

            if self.invert_motor:
                balance_output = -balance_output

            cmd_linear_x = max(min(balance_output, self.max_cmd_vel), -self.max_cmd_vel)

            # Active yaw stabilization: prevents turning and keeps robot straight
            yaw_rate_error = self.target_yaw_rate - self.current_yaw_rate
            cmd_yaw = max(min(self.kd_yaw * yaw_rate_error, 2.0), -2.0)

            # Guard against NaNs before publishing to hardware controllers
            if math.isnan(cmd_linear_x):
                cmd_linear_x = 0.0
            if math.isnan(cmd_yaw):
                cmd_yaw = 0.0

            # 4. Publish actuation command to wheels as TwistStamped
            cmd_msg = TwistStamped()
            cmd_msg.header.stamp = current_time.to_msg()
            cmd_msg.header.frame_id = 'l_Chassis001'
            cmd_msg.twist.linear.x = cmd_linear_x
            cmd_msg.twist.angular.z = cmd_yaw
            self.motor_pub.publish(cmd_msg)

        # Log status every 0.5 seconds
        if (current_time - self.last_log_time).nanoseconds > 5e8:
            self.last_log_time = current_time
            deg = math.degrees(self.current_tilt)
            status = '[FALLEN]' if is_fallen else '[BALANCING]'
            self.get_logger().info(
                f'{status} Tilt: {deg:+.2f}° | Gyro: {self.current_tilt_rate:+.2f} rad/s | '
                f'Spd: {self.measured_linear_vel:+.2f} m/s | Cmd: {cmd_linear_x:+.2f} m/s'
            )


def main(args=None):
    rclpy.init(args=args)
    node = BalancingPIDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

