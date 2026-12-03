"""
Part 3 motor bridge: talks straight to the Dynamixel motors over USB.
  - joints 1-3 (IDs 11-13): position mode, hold where they are
  - joint 4 (ID 14): current mode, driven by the PD controller
Publishes joint 4 position/velocity on /joint4_state and
applies the current (mA) it receives on /joint4_current.

Do NOT run open_manipulator_x_controller at the same time (both need the USB port).
cmds: see README (Part 3)
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

BAUDRATE = 1000000
HOLD_IDS = [11, 12, 13]  # joints 1-3
JOINT4_ID = 14
SAMPLING_TIME = 0.01     # read joint 4 at 100 Hz

# control table addresses (XM430-W350 e-manual)
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132
CURRENT_MODE = 0
POSITION_MODE = 3

# unit conversions
RAD_PER_TICK = 2 * math.pi / 4096         # 4096 ticks per turn, tick 2048 = 0 rad
RAD_S_PER_UNIT = 0.229 * 2 * math.pi / 60  # velocity unit is 0.229 rev/min
MA_PER_UNIT = 2.69                         # current unit is 2.69 mA
MAX_CURRENT = 500.0                        # safety limit on joint 4 current (mA)


# motor registers are unsigned, turn them back into signed numbers
def to_signed(value, bits):
    if value >= 2 ** (bits - 1):
        value -= 2 ** bits
    return value


class Joint4Bridge(Node):
    def __init__(self):
        super().__init__('joint4_bridge')
        self.declare_parameter('usb_port', '/dev/ttyUSB0')
        usb_port = self.get_parameter('usb_port').value

        # open the USB port to the motors
        self.port = PortHandler(usb_port)
        self.packet = PacketHandler(2.0)  # Dynamixel protocol 2.0
        if not self.port.openPort() or not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError(f'Could not open {usb_port}')

        # joints 1-3: position mode, goal = where they are now, so they hold still
        # (operating mode can only be changed with torque off)
        for dxl_id in HOLD_IDS:
            self.packet.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 0)
            self.packet.write1ByteTxRx(self.port, dxl_id, ADDR_OPERATING_MODE, POSITION_MODE)
            present, result, _ = self.packet.read4ByteTxRx(self.port, dxl_id, ADDR_PRESENT_POSITION)
            if result != COMM_SUCCESS:
                raise RuntimeError(f'Could not read motor {dxl_id} (is the robot powered?)')
            self.packet.write4ByteTxRx(self.port, dxl_id, ADDR_GOAL_POSITION, present)
            self.packet.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 1)

        # joint 4: current mode, start with 0 current
        self.packet.write1ByteTxRx(self.port, JOINT4_ID, ADDR_TORQUE_ENABLE, 0)
        self.packet.write1ByteTxRx(self.port, JOINT4_ID, ADDR_OPERATING_MODE, CURRENT_MODE)
        self.set_current(0.0)
        self.packet.write1ByteTxRx(self.port, JOINT4_ID, ADDR_TORQUE_ENABLE, 1)

        self.state_pub = self.create_publisher(JointState, 'joint4_state', 10)
        self.create_subscription(Float64, 'joint4_current', self.current_callback, 10)
        self.create_timer(SAMPLING_TIME, self.publish_state)
        self.get_logger().info('Joints 1-3 holding, joint 4 in current mode')

    # write a current command (mA) to joint 4, clipped to the safety limit
    def set_current(self, current_ma):
        current_ma = max(-MAX_CURRENT, min(MAX_CURRENT, current_ma))
        units = int(current_ma / MA_PER_UNIT)
        # 2 byte register, & 0xFFFF stores negative numbers the way the motor expects
        self.packet.write2ByteTxRx(self.port, JOINT4_ID, ADDR_GOAL_CURRENT, units & 0xFFFF)

    # new current command from the PD controller
    def current_callback(self, msg):
        self.set_current(msg.data)

    # read joint 4 position and velocity and publish them
    def publish_state(self):
        pos, pos_result, _ = self.packet.read4ByteTxRx(self.port, JOINT4_ID, ADDR_PRESENT_POSITION)
        vel, vel_result, _ = self.packet.read4ByteTxRx(self.port, JOINT4_ID, ADDR_PRESENT_VELOCITY)
        if pos_result != COMM_SUCCESS or vel_result != COMM_SUCCESS:
            return  # bad read, skip this sample rather than publish garbage

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint4']
        msg.position = [(to_signed(pos, 32) - 2048) * RAD_PER_TICK]
        msg.velocity = [to_signed(vel, 32) * RAD_S_PER_UNIT]
        self.state_pub.publish(msg)


# main
def main(args=None):
    rclpy.init(args=args)
    node = Joint4Bridge()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # on Ctrl+C: stop pushing joint 4 (joints 1-3 keep holding)
        node.set_current(0.0)
        node.port.closePort()


if __name__ == '__main__':
    main()
