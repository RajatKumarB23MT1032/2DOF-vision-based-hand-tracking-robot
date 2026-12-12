import time

import cv2
import mediapipe as mp
import numpy as np
import pyrealsense2 as rs
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

PALM_IDS = [0, 5, 9, 13, 17]


class HandTracker(Node):
    def __init__(self):
        super().__init__('hand_tracker')
        defaults = {
            'serial_no': '',
            'width': 640,
            'height': 480,
            'fps': 30,
            'show_image': False,
            'use_palm_center': True,
            'depth_filters': True,
            'high_density_preset': True,
            'model_complexity': 0,
            'detection_confidence': 0.6,
            'tracking_confidence': 0.5,
            'frame_id': 'camera_color_optical_frame',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        w, h, fps = self._p('width'), self._p('height'), self._p('fps')
        self.show = self._p('show_image')
        self.use_palm = self._p('use_palm_center')
        self.frame_id = self._p('frame_id')

        self.pipeline = rs.pipeline()
        config = rs.config()
        if self._p('serial_no'):
            config.enable_device(self._p('serial_no'))
        config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        profile = self.pipeline.start(config)

        device = profile.get_device()
        self.log_device(device)
        depth_sensor = device.first_depth_sensor()
        if self._p('high_density_preset') and depth_sensor.supports(rs.option.visual_preset):
            try:
                depth_sensor.set_option(rs.option.visual_preset, int(rs.rs400_visual_preset.high_density))
            except RuntimeError as e:
                self.get_logger().warn(f'Could not set visual preset: {e}')
        self.depth_scale = depth_sensor.get_depth_scale()
        self.intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.align = rs.align(rs.stream.color)
        self.filters = []
        if self._p('depth_filters'):
            self.filters = [rs.spatial_filter(), rs.temporal_filter(), rs.hole_filling_filter()]

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            model_complexity=self._p('model_complexity'),
            min_detection_confidence=self._p('detection_confidence'),
            min_tracking_confidence=self._p('tracking_confidence'),
        )
        self.drawer = mp.solutions.drawing_utils

        self.point_pub = self.create_publisher(PointStamped, 'hand/position', 10)
        self.pixel_pub = self.create_publisher(Float32MultiArray, 'hand/pixel', 10)
        self.frame_count = 0
        self.stamp = time.monotonic()
        self.create_timer(0.005, self.step)
        self.get_logger().info('RealSense and MediaPipe started')

    def _p(self, name):
        return self.get_parameter(name).value

    def log_device(self, device):
        info = {k: device.get_info(v) if device.supports(v) else 'n/a' for k, v in {
            'name': rs.camera_info.name,
            'serial': rs.camera_info.serial_number,
            'firmware': rs.camera_info.firmware_version,
            'usb': rs.camera_info.usb_type_descriptor,
        }.items()}
        self.get_logger().info(
            f"{info['name']} serial {info['serial']} firmware {info['firmware']} USB {info['usb']}")
        if info['usb'].startswith('2'):
            self.get_logger().warn('Camera is on USB 2. Use a blue USB 3 port and a USB 3 cable.')

    def step(self):
        frames = self.pipeline.poll_for_frames()
        if not frames:
            return
        capture_time = self.get_clock().now().to_msg()
        frames = self.align.process(frames)
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if not color_frame or not depth_frame:
            return
        for f in self.filters:
            depth_frame = f.process(depth_frame)
        color = np.array(color_frame.get_data())
        depth = np.asanyarray(depth_frame.get_data())
        result = self.hands.process(cv2.cvtColor(color, cv2.COLOR_BGR2RGB))
        if result.multi_hand_landmarks:
            landmarks = result.multi_hand_landmarks[0]
            self.handle_hand(landmarks, depth, capture_time)
            if self.show:
                self.drawer.draw_landmarks(color, landmarks, self.mp_hands.HAND_CONNECTIONS)
        if self.show:
            cv2.imshow('hand_tracker', color)
            cv2.waitKey(1)
        self.report_fps()

    def handle_hand(self, landmarks, depth, capture_time):
        h, w = depth.shape
        ids = PALM_IDS if self.use_palm else range(21)
        pts = np.array([[landmarks.landmark[i].x * w, landmarks.landmark[i].y * h] for i in ids])
        u, v = np.clip(pts.mean(axis=0), [0, 0], [w - 1, h - 1])
        z = self.depth_at(depth, int(u), int(v))
        self.pixel_pub.publish(Float32MultiArray(data=[float(u), float(v), float(z)]))
        if z <= 0.0:
            return
        x, y, z = rs.rs2_deproject_pixel_to_point(self.intrinsics, [float(u), float(v)], z)
        msg = PointStamped()
        msg.header.stamp = capture_time
        msg.header.frame_id = self.frame_id
        msg.point.x, msg.point.y, msg.point.z = float(x), float(y), float(z)
        self.point_pub.publish(msg)

    def depth_at(self, depth, u, v, r=4):
        patch = depth[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1]
        valid = patch[patch > 0]
        return float(np.median(valid)) * self.depth_scale if valid.size else 0.0

    def report_fps(self):
        self.frame_count += 1
        elapsed = time.monotonic() - self.stamp
        if elapsed >= 5.0:
            self.get_logger().info(f'{self.frame_count / elapsed:.1f} FPS')
            self.frame_count = 0
            self.stamp = time.monotonic()

    def destroy_node(self):
        self.pipeline.stop()
        self.hands.close()
        if self.show:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = HandTracker()
    except RuntimeError as e:
        print(f'RealSense start failed: {e}. Run "ros2 run hand_arm_control camera_check".')
        rclpy.shutdown()
        return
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
