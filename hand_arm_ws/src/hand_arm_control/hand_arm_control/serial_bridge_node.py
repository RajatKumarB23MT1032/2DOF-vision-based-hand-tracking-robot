import math
import threading
import time

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameter('port', '/dev/arduino_mega')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('joint_names', ['joint1', 'joint2'])
        self.declare_parameter('send_rate_hz', 10.0)
        self.declare_parameter('joint_sign', [1.0, 1.0])
        self.declare_parameter('joint_offset_deg', [0.0, 0.0])
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.names = list(self.get_parameter('joint_names').value)
        rate = self.get_parameter('send_rate_hz').value
        self.sign = list(self.get_parameter('joint_sign').value)
        self.offset = list(self.get_parameter('joint_offset_deg').value)

        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.get_logger().info(f'Opened {port} at {baud} baud, waiting for Arduino reset')
        time.sleep(2.0)
        self.ser.reset_input_buffer()

        self.write_lock = threading.Lock()
        self.pending = None
        self.hold = False
        self.running = True

        self.state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.raw_pub = self.create_publisher(String, 'arduino/raw', 10)
        self.create_subscription(JointState, 'arm/joint_command', self.command_cb, 10)
        self.create_service(SetBool, 'arm/hold', self.hold_cb)
        self.create_service(Trigger, 'arm/home', self.home_cb)
        self.create_timer(1.0 / rate, self.flush)

        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.write_line('P')

    def command_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self.names):
            self.get_logger().warn('Joint command is missing joint names', throttle_duration_sec=2.0)
            return
        self.pending = [s * math.degrees(pos[n]) + o
                        for n, s, o in zip(self.names, self.sign, self.offset)]

    def flush(self):
        if self.pending is None or self.hold:
            return
        d1, d2 = self.pending
        self.pending = None
        self.write_line(f'J,{d1:.2f},{d2:.2f}')

    def write_line(self, line):
        with self.write_lock:
            try:
                self.ser.write((line + '\n').encode('ascii'))
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Serial write failed: {e}', throttle_duration_sec=2.0)

    def hold_cb(self, request, response):
        self.hold = request.data
        if self.hold:
            self.pending = None
            self.write_line('S')
        response.success = True
        response.message = 'holding position' if self.hold else 'accepting commands'
        return response

    def home_cb(self, request, response):
        self.pending = None
        self.write_line('H')
        response.success = True
        response.message = 'moving to zero'
        return response

    def read_loop(self):
        while self.running:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Serial read failed: {e}', throttle_duration_sec=2.0)
                time.sleep(0.5)
                continue
            line = raw.decode('ascii', errors='ignore').strip()
            if not line:
                continue
            self.raw_pub.publish(String(data=line))
            fields = line.split(',')
            if fields[0] == 'F' and len(fields) == 3:
                self.publish_state(fields[1:])
            elif fields[0] == 'E':
                self.get_logger().warn(f'Arduino: {line}')
            elif fields[0] == 'READY':
                self.get_logger().info('Arduino ready')

    def publish_state(self, fields):
        try:
            degs = [float(v) for v in fields]
        except ValueError:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [math.radians((d - o) / s) for d, s, o in zip(degs, self.sign, self.offset)]
        self.state_pub.publish(msg)

    def close(self):
        self.running = False
        self.reader.join(timeout=1.0)
        self.ser.close()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SerialBridge()
    except serial.SerialException as e:
        print(f'Could not open serial port: {e}')
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
