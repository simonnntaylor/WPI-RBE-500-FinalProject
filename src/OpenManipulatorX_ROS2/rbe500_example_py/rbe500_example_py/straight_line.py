"""
cmds (see README for the full list)
ros2 run rbe500_example_py straight_line
"""

import rclpy
from rclpy.node import Node

from rbe500_interfaces.srv import EEToJointVelocity
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


# Line goes from (100, -150, 224.3) mm to (100, +150, 224.3) mm.
# Before starting, move the arm to the start pose (IK of the start point, pitch 0.5 rad down):
#   q_start = [-0.9828, -0.5007, -0.0812, 1.0819] rad
EE_VELOCITY = [0.0, 20.0, 0.0]  # constant end effector velocity [vx, vy, vz] (mm/s), +y only
SAMPLING_TIME = 0.1             # same update interval as incremental_position.py (s)
DURATION = 15.0                 # how long to move (s) -> 20 mm/s * 15 s = 300 mm line

# Turn a constant +y end effector velocity into joint velocities
# and send them to the incremental position node
class StraightLine(Node):
    def __init__(self):
        super().__init__('straight_line')
        self.q = None  # current joint angles, filled in by joint_states

        # read the robot's current joint angles (the Jacobian depends on them)
        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)

        # velocity kinematics service: end effector velocity -> joint velocities
        self.ik_vel_client = self.create_client(EEToJointVelocity, 'ee_to_joint_velocity')

        # delta_q goes to the incremental position node
        self.publisher = self.create_publisher(Float64MultiArray, 'joint_velocity_reference', 10)

        self.start_time = None  # set when the first velocity request is sent
        self.timer = self.create_timer(SAMPLING_TIME, self.update)

    # store the latest joint angles (first 4 entries are joint1..joint4)
    def joint_state_callback(self, msg):
        self.q = list(msg.position[0:4])

    # every sample: ask the velocity kinematics service for q_dot at the current pose
    def update(self):
        if self.q is None:
            self.get_logger().warn('Waiting for joint_states', throttle_duration_sec=2.0)
            return  # no joint angles yet

        if not self.ik_vel_client.service_is_ready():
            self.get_logger().warn('Waiting for ee_to_joint_velocity service (is velocity_kinematics running?)', throttle_duration_sec=2.0)
            return

        if self.start_time is None:
            self.start_time = self.get_clock().now()
            self.get_logger().info('Starting straight line')
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if elapsed > DURATION:
            # done: send zero velocity so the incremental node holds the last position
            self.publisher.publish(Float64MultiArray(data=[0.0, 0.0, 0.0, 0.0]))
            self.timer.cancel()
            self.get_logger().info('Straight line finished')
            return

        request = EEToJointVelocity.Request()
        request.q = self.q
        request.ee_vel = EE_VELOCITY
        future = self.ik_vel_client.call_async(request)
        future.add_done_callback(self.publish_delta_q)

    # forward the service's q_dot to the incremental position node as delta_q
    def publish_delta_q(self, future):
        self.publisher.publish(Float64MultiArray(data=future.result().q_dot))

# main
def main(args=None):
    rclpy.init(args=args)
    node = StraightLine()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
