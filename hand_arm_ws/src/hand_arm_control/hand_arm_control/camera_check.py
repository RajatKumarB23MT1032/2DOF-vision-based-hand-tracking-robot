import sys
import time

import numpy as np
import pyrealsense2 as rs


def main():
    ctx = rs.context()
    devices = list(ctx.query_devices())
    if not devices:
        print('No RealSense camera found. Check the USB 3 cable/port and the udev rules.')
        sys.exit(1)
    for d in devices:
        usb = d.get_info(rs.camera_info.usb_type_descriptor)
        print(f'{d.get_info(rs.camera_info.name)}  serial {d.get_info(rs.camera_info.serial_number)}  '
              f'firmware {d.get_info(rs.camera_info.firmware_version)}  USB {usb}')
        if usb.startswith('2'):
            print('  WARNING: running on USB 2, expect dropped frames. Use a blue USB 3 port.')

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipeline.start(config)
    scale = profile.get_device().first_depth_sensor().get_depth_scale()
    align = rs.align(rs.stream.color)
    try:
        for _ in range(30):
            pipeline.wait_for_frames()
        start = time.monotonic()
        n = 0
        while time.monotonic() - start < 5.0:
            frames = align.process(pipeline.wait_for_frames())
            depth = np.asanyarray(frames.get_depth_frame().get_data())
            n += 1
            if n % 30 == 0:
                centre = depth[230:250, 310:330]
                valid = centre[centre > 0]
                d = float(np.median(valid)) * scale if valid.size else 0.0
                fill = 100.0 * np.count_nonzero(depth) / depth.size
                print(f'centre depth {d:.3f} m   valid depth pixels {fill:.0f} %')
        print(f'{n / (time.monotonic() - start):.1f} FPS aligned colour + depth')
    finally:
        pipeline.stop()


if __name__ == '__main__':
    main()
