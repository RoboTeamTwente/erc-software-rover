#!/usr/bin/env python3
"""Four-wheel counter-steering and measured wheel odometry for Gazebo."""
import math

import rclpy
from actuator_msgs.msg import Actuators
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState


class Steering:
    def __init__(self, wheel_x, wheel_y, wheel_radius):
        self.wheels = {'fl': (wheel_x, wheel_y), 'fr': (wheel_x, -wheel_y),
                       'rl': (-wheel_x, wheel_y), 'rr': (-wheel_x, -wheel_y)}
        self.radius = wheel_radius
        self.angles = dict.fromkeys(self.wheels, 0.0)

    def command(self, speed, yaw_rate):
        speed = max(-1.5, min(1.5, speed))
        rate = max(-2.0, min(2.0, yaw_rate))
        msg = Actuators()
        # A common turn centre gives each wheel a different tangent and path speed.
        for name, (x, y) in self.wheels.items():
            forward, lateral = speed - rate * y, rate * x
            current = self.angles[name]
            # Equivalent headings differ by pi when wheel drive is reversed.
            delta = math.atan2(lateral, forward) - current
            target = current + math.remainder(delta, math.pi) if speed or rate else current
            msg.position.append(target)
            msg.velocity.append((forward * math.cos(target) + lateral * math.sin(target)) / self.radius)
        return msg

    def measured_twist(self, state):
        indices = {name: i for i, name in enumerate(state.name)}
        speed = moment = inertia = 0.0
        for name, (x, y) in self.wheels.items():
            angle = state.position[indices[name + '_steer_joint']]
            self.angles[name] = angle
            v = self.radius * state.velocity[indices[name + '_wheel_joint']]
            vx, vy = v * math.cos(angle), v * math.sin(angle)
            speed += vx
            # Least-squares fit of (vx, vy) = (speed - yaw_rate*y, yaw_rate*x).
            moment += x * vy - y * vx
            inertia += x*x + y*y
        return speed / len(self.wheels), moment / inertia


class Ackermann(Node):
    def __init__(self):
        super().__init__('ackermann')
        keys = ('wheel_x', 'wheel_y', 'wheel_radius')
        self.steering = Steering(**{
            key: self.declare_parameter(key, rclpy.Parameter.Type.DOUBLE).value for key in keys
        })
        self.actuators = self.create_publisher(Actuators, '/actuators', 10)
        self.odom = self.create_publisher(Odometry, '/wheel/odom_raw', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(JointState, '/joint_states', self.on_state, qos_profile_sensor_data)
        self.last_command = self.last_state = self.last_publish = None
        self.x = self.y = self.yaw = 0.0
        self.create_timer(0.02, self.update_drive)

    def on_command(self, msg):
        speed, rate = msg.linear.x, msg.angular.z
        if not math.isfinite(speed) or not math.isfinite(rate):
            self.get_logger().error('Non-finite /cmd_vel; stopping')
            speed = rate = 0.0
        self.speed, self.rate = speed, rate
        self.last_command = self.get_clock().now()
        self.update_drive()

    def update_drive(self):
        if self.last_command is None:
            return
        now = self.get_clock().now().nanoseconds
        elapsed = now - self.last_command.nanoseconds
        if elapsed < 0 or elapsed > 500_000_000 or not (self.speed or self.rate):
            self.actuators.publish(self.steering.command(0.0, 0.0))
            self.last_command = None
            return
        cmd = self.steering.command(self.speed, self.rate)
        # Wait for all four knuckles before applying drive torque.
        if (self.last_state is None or now - self.last_state > 200_000_000 or
                any(abs(a - b) > 0.05 for a, b in zip(cmd.position, self.steering.angles.values()))):
            cmd.velocity = [0.0] * 4
        self.actuators.publish(cmd)

    def on_state(self, state):
        now = Time.from_msg(state.header.stamp).nanoseconds
        if self.last_state is None or now < self.last_state:
            self.last_state = self.last_publish = now
            self.x = self.y = self.yaw = 0.0
            return
        dt = (now - self.last_state) * 1e-9
        self.last_state = now
        try:
            speed, rate = self.steering.measured_twist(state)
        except (KeyError, IndexError) as exc:
            self.get_logger().error(f'Incomplete steering joint state: {exc}', throttle_duration_sec=5.0)
            return
        heading = self.yaw + rate * dt / 2
        self.x += speed * dt * math.cos(heading)
        self.y += speed * dt * math.sin(heading)
        self.yaw += rate * dt
        if now - self.last_publish < 33_333_333:
            return
        self.last_publish = now
        msg = Odometry()
        msg.header.stamp = state.header.stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        msg.twist.twist.linear.x = speed
        msg.twist.twist.angular.z = rate
        self.odom.publish(msg)


def main():
    rclpy.init()
    node = Ackermann()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
