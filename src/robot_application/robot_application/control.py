#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
import math
import time
from pid import PID

def quaternion_to_euler(x, y, z, w):
    # returns (roll, pitch, yaw)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

class MyNode(Node):
    def __init__(self):
        node_name="control"
        super().__init__(node_name)
        # PID controller for pitch (setpoint = 0.0)
        self.pid = PID(kp=100.0, ki=0.0, kd=0.2,
                       output_limits=(-150.0, 150.0),
                       integral_limits=(-1.0, 1.0))
        self.get_logger().info(f"{node_name} node has been started.")
        self.imu_subscriber = self.create_subscription(
            Imu,
            'imu',
            self.imu_callback,
            10
        )
        # Publisher for velocity commands (only linear.x used)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # timing state for PID updates
        self._last_time = time.time()

    def imu_callback(self, msg: Imu):
        # Prefer orientation quaternion when available
        q = msg.orientation
        # normalize quaternion
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm == 0:
            # fallback to accelerometer-based estimate when orientation not provided
            ax = msg.linear_acceleration.x
            ay = msg.linear_acceleration.y
            az = msg.linear_acceleration.z
            pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        else:
            x = q.x / norm
            y = q.y / norm
            z = q.z / norm
            w = q.w / norm
            roll, pitch, yaw = quaternion_to_euler(x, y, z, w)

        

        # PID control: measurement is pitch (radians), setpoint defaults to 0.0
        now = time.time()
        dt = now - self._last_time if (now - self._last_time) > 0.0 else 1e-6
        u = self.pid.update(pitch, dt)
        # publish only linear.x
        cmd = Twist()
        cmd.linear.x = float(-u)
        self.get_logger().info(f"twist x: {u:.6f}, pitch (deg): {math.degrees(pitch):.2f}")
        self.cmd_pub.publish(cmd)
        self._last_time = now

    

def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()