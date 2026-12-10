"""
Part 3 PD position controller for joint 4.
  - reads joint 4 position/velocity from /joint4_state (published by joint4_bridge)
  - takes the desired position through the /set_joint4_position service
  - every 10 ms computes  current = Kp * error - Kd * velocity  and publishes it on /joint4_current
  - publishes [time, reference, position, current] on /pd_log for plotting

Gains are ROS parameters so they can be tuned without rebuilding:
  ros2 run rbe500_example_py pd_controller --ros-args -p kp:=300.0 -p kd:=0.0
cmds: see README (Part 3)
"""

import rclpy
from rclpy.node import Node

from rbe500_interfaces.srv import SetJoint4Position
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

SAMPLING_TIME = 0.01  # control loop period (s) -> 100 Hz


class PDController(Node):
    def __init__(self):
        super().__init__('pd_controller')

        # PD gains: kp in mA per rad, kd in mA per rad/s
        self.declare_parameter('kp', 300.0)
        self.declare_parameter('kd', 0.0)
        self.kp = self.get_parameter('kp').value
        self.kd = self.get_parameter('kd').value

        self.position = None  # joint 4 position (rad), None until the first reading
        self.velocity = 0.0   # joint 4 velocity (rad/s)
        self.desired = None   # desired position (rad)

        self.create_subscription(JointState, 'joint4_state', self.state_callback, 10)
        self.create_service(SetJoint4Position, 'set_joint4_position', self.set_position_callback)
        self.current_pub = self.create_publisher(Float64, 'joint4_current', 10)
        self.log_pub = self.create_publisher(Float64MultiArray, 'pd_log', 10)
        self.create_timer(SAMPLING_TIME, self.control_loop)
        self.get_logger().info(f'PD controller running with kp={self.kp}, kd={self.kd}')

    # store the latest joint 4 position and velocity
    def state_callback(self, msg):
        self.position = msg.position[0]
        self.velocity = msg.velocity[0]

    # service: set a new desired position
    def set_position_callback(self, request, response):
        self.desired = request.position
        self.get_logger().info(f'New desired position: {self.desired:.3f} rad')
        return response

    # PD control law, runs every SAMPLING_TIME
    def control_loop(self):
        if self.position is None:
            return  # no reading from the motor yet

        # until a target is given, hold the position the joint started at
        if self.desired is None:
            self.desired = self.position

        error = self.desired - self.position
        # D term: the reference is constant between service calls, so the error's
        # derivative is just -velocity (this also avoids a kick when the reference jumps)
        current = self.kp * error - self.kd * self.velocity

        self.current_pub.publish(Float64(data=current))

        # log for plotting: time (s), reference (rad), position (rad), current command (mA)
        now = self.get_clock().now().nanoseconds / 1e9
        self.log_pub.publish(Float64MultiArray(data=[now, self.desired, self.position, current]))


# main
def main(args=None):
    rclpy.init(args=args)
    node = PDController()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
