import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from hand_arm_control.kinematics import (camera_to_base, forward, inverse, look_at, look_at_pan,
                                         rpy_matrix)


class ArmController(Node):
    def __init__(self):
        super().__init__('arm_controller')
        defaults = {
            'link1': 0.12,
            'link2': 0.10,
            'joint_names': ['joint1', 'joint2'],
            'joint_min_deg': [-90.0, -90.0],
            'joint_max_deg': [90.0, 90.0],
            'max_joint_speed_deg': 30.0,
            'filter_alpha': 0.3,
            'deadband_deg': 0.5,
            'rate_hz': 20.0,
            'camera_mount_xyz': [0.08, 0.02, 0.0],
            'tracking_mode': 'look_at',
            'camera_mount_rpy_deg': [-90.0, 0.0, -90.0],
            'height_gain': 0.5,
            'sphere_tolerance': 0.05,
            'max_feedback_gap': 0.3,
            'min_hand_depth': 0.35,
            'max_hand_depth': 1.2,
            'start_enabled': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.l1 = self._p('link1')
        self.l2 = self._p('link2')
        self.names = list(self._p('joint_names'))
        self.q_min = np.radians(self._p('joint_min_deg'))
        self.q_max = np.radians(self._p('joint_max_deg'))
        rate = self._p('rate_hz')
        self.max_step = math.radians(self._p('max_joint_speed_deg')) / rate
        self.alpha = self._p('filter_alpha')
        self.deadband = math.radians(self._p('deadband_deg'))
        self.mount_xyz = np.array(self._p('camera_mount_xyz'), dtype=float)
        self.mount_rot = rpy_matrix(*np.radians(self._p('camera_mount_rpy_deg')))
        self.mode = self._p('tracking_mode')
        self.k_z = self._p('height_gain')
        self.tol = self._p('sphere_tolerance')
        self.max_gap = self._p('max_feedback_gap')
        self.depth_min = self._p('min_hand_depth')
        self.depth_max = self._p('max_hand_depth')

        self.enabled = False
        self.history = deque(maxlen=60)
        self.desired = None
        self.filtered = None
        self.command = None
        self.last_sent = None
        self.neutral_hand_z = None
        self.start_tip_z = None

        self.cmd_pub = self.create_publisher(JointState, 'arm/joint_command', 10)
        self.tip_pub = self.create_publisher(PointStamped, 'arm/tip', 10)
        self.base_pub = self.create_publisher(PointStamped, 'hand/position_base', 10)
        self.create_subscription(PointStamped, 'hand/position', self.hand_cb, 10)
        self.create_subscription(Point, 'arm/target', self.target_cb, 10)
        self.create_subscription(JointState, 'joint_states', self.feedback_cb, 10)
        self.create_service(SetBool, 'arm/enable', self.enable_cb)
        self.create_timer(1.0 / rate, self.step)
        if self._p('start_enabled'):
            self.set_enabled(True)
        self.get_logger().info(f'Arm controller ready, eye-in-hand camera on link 2, mode={self.mode}, enabled={self.enabled}')

    def _p(self, name):
        return self.get_parameter(name).value

    def latest_joints(self):
        return self.history[-1][1] if self.history else None

    def joints_at(self, t):
        if not self.history:
            return None
        times = [h[0] for h in self.history]
        if t < times[0] - self.max_gap or t > times[-1] + self.max_gap:
            return None
        if t <= times[0]:
            return self.history[0][1]
        if t >= times[-1]:
            return self.history[-1][1]
        for (t0, q0), (t1, q1) in zip(self.history, list(self.history)[1:]):
            if t0 <= t <= t1:
                w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                return q0 + w * (q1 - q0)
        return None

    def feedback_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self.names):
            return
        q = np.array([pos[n] for n in self.names])
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.history.append((stamp, q))
        x, y, z = forward(q[0], q[1], self.l1, self.l2)
        tip = PointStamped()
        tip.header.stamp = msg.header.stamp
        tip.header.frame_id = 'base_link'
        tip.point.x, tip.point.y, tip.point.z = x, y, z
        self.tip_pub.publish(tip)

    def enable_cb(self, request, response):
        self.set_enabled(request.data)
        response.success = True
        response.message = 'tracking enabled' if request.data else 'tracking disabled'
        return response

    def set_enabled(self, on):
        if on and not self.enabled:
            q = self.latest_joints()
            if q is None:
                self.get_logger().warn('No joint feedback yet, assuming arm is at home (0, 0)')
                q = np.zeros(2)
            self.command = q.copy()
            self.filtered = q.copy()
            self.last_sent = q.copy()
            self.desired = q.copy()
            self.neutral_hand_z = None
            self.start_tip_z = forward(q[0], q[1], self.l1, self.l2)[2]
        self.enabled = on

    def hand_cb(self, msg):
        pc = np.array([msg.point.x, msg.point.y, msg.point.z])
        if not self.depth_min <= pc[2] <= self.depth_max:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        q = self.joints_at(stamp)
        if q is None:
            self.get_logger().warn('No joint feedback close to the image time, skipping frame',
                                   throttle_duration_sec=2.0)
            return
        pb = camera_to_base(pc, q[0], q[1], self.l1, self.mount_xyz, self.mount_rot)
        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.point.x, out.point.y, out.point.z = float(pb[0]), float(pb[1]), float(pb[2])
        self.base_pub.publish(out)
        if not self.enabled:
            return
        if self.mode == 'look_at':
            q_new = look_at(pb, q, self.l1, self.mount_xyz, self.mount_rot)
            if q_new is None:
                return
            self.desired = np.clip(q_new, self.q_min, self.q_max)
            return
        if self.neutral_hand_z is None:
            self.neutral_hand_z = pb[2]
        height = self.start_tip_z + self.k_z * (pb[2] - self.neutral_hand_z)
        height = min(max(height, -self.l2), self.l2)
        q2 = math.asin(-height / self.l2)
        q1 = look_at_pan(pb, q[0], q2, self.l1, self.mount_xyz, self.mount_rot)
        if q1 is None:
            return
        self.desired = np.clip(np.array([q1, q2]), self.q_min, self.q_max)

    def target_cb(self, msg):
        q1, q2, on_sphere = inverse(msg.x, msg.y, msg.z, self.l1, self.l2, self.tol)
        if not on_sphere:
            self.get_logger().warn(
                'Target is off the reachable sphere, using the point with the same height and direction',
                throttle_duration_sec=2.0)
        self.desired = np.clip(np.array([q1, q2]), self.q_min, self.q_max)

    def step(self):
        if not self.enabled or self.desired is None:
            return
        self.filtered += self.alpha * (self.desired - self.filtered)
        self.command += np.clip(self.filtered - self.command, -self.max_step, self.max_step)
        if np.max(np.abs(self.command - self.last_sent)) < self.deadband:
            return
        self.last_sent = self.command.copy()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [float(q) for q in self.command]
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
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
