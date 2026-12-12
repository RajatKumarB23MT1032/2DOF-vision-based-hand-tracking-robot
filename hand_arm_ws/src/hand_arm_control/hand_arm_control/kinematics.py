import math
import sys

import numpy as np

DEFAULT_MOUNT_XYZ = (0.08, 0.02, 0.0)
DEFAULT_MOUNT_RPY_DEG = (-90.0, 0.0, -90.0)

APPENDIX5_TARGETS_CM = [
    (-12.0, 10.0, 0.0), (0.0, 12.0, -10.0), (-3.49, 13.49, -7.07), (13.49, 3.49, 7.07),
    (-1.41, 15.56, 0.0), (-7.89, 10.33, -8.66), (12.89, 1.67, 8.66), (-0.43, 13.61, -7.66),
    (-3.63, 14.35, -5.00), (10.0, 12.0, 0.0),
]


def forward(q1, q2, l1, l2):
    x = l2 * math.cos(q1) * math.cos(q2) - l1 * math.sin(q1)
    y = l1 * math.cos(q1) + l2 * math.cos(q2) * math.sin(q1)
    z = -l2 * math.sin(q2)
    return x, y, z


def inverse(x, y, z, l1, l2, rel_tol=0.05):
    radius = math.hypot(l1, l2)
    distance = math.sqrt(x * x + y * y + z * z)
    on_sphere = abs(z) <= l2 and abs(distance - radius) <= rel_tol * radius
    q2 = math.asin(min(max(-z / l2, -1.0), 1.0))
    q1 = math.atan2(y, x) - math.atan2(l1, l2 * math.cos(q2))
    q1 = math.atan2(math.sin(q1), math.cos(q1))
    return q1, q2, on_sphere


def point_on_sphere(azimuth, z, l1, l2):
    z = min(max(z, -l2), l2)
    horizontal = math.sqrt(l1 * l1 + l2 * l2 - z * z)
    return horizontal * math.cos(azimuth), horizontal * math.sin(azimuth), z


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_matrix(roll, pitch, yaw):
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def link2_pose(q1, q2, l1):
    rotation = rot_z(q1) @ rot_y(q2)
    position = rot_z(q1) @ np.array([0.0, l1, 0.0])
    return rotation, position


def camera_pose(q1, q2, l1, mount_xyz, mount_rotation):
    r2, p2 = link2_pose(q1, q2, l1)
    return r2 @ mount_rotation, p2 + r2 @ np.asarray(mount_xyz, dtype=float)


def camera_to_base(point_c, q1, q2, l1, mount_xyz, mount_rotation):
    rotation, position = camera_pose(q1, q2, l1, mount_xyz, mount_rotation)
    return rotation @ np.asarray(point_c, dtype=float) + position


def base_to_camera(point_b, q1, q2, l1, mount_xyz, mount_rotation):
    rotation, position = camera_pose(q1, q2, l1, mount_xyz, mount_rotation)
    return rotation.T @ (np.asarray(point_b, dtype=float) - position)


def look_at_pan(target, q1_start, q2, l1, mount_xyz, mount_rotation, iterations=10):
    q1 = q1_start
    for _ in range(iterations):
        rotation, position = camera_pose(q1, q2, l1, mount_xyz, mount_rotation)
        axis = rotation[:, 2]
        to_target = np.asarray(target, dtype=float) - position
        if math.hypot(axis[0], axis[1]) < 1e-3 or math.hypot(to_target[0], to_target[1]) < 1e-3:
            return None
        error = wrap(math.atan2(to_target[1], to_target[0]) - math.atan2(axis[1], axis[0]))
        q1 = wrap(q1 + error)
        if abs(error) < 1e-4:
            break
    return q1


def _axis_angles(q, l1, mount_xyz, mount_rotation):
    rotation, position = camera_pose(q[0], q[1], l1, mount_xyz, mount_rotation)
    axis = rotation[:, 2]
    return np.array([math.atan2(axis[1], axis[0]), math.asin(min(max(axis[2], -1.0), 1.0))]), position


def look_at(target, q_start, l1, mount_xyz, mount_rotation, iterations=20):
    q = np.array(q_start, dtype=float)
    target = np.asarray(target, dtype=float)
    for _ in range(iterations):
        axis_ang, position = _axis_angles(q, l1, mount_xyz, mount_rotation)
        to_target = target - position
        dist = np.linalg.norm(to_target)
        if dist < 1e-3:
            return None
        want = np.array([math.atan2(to_target[1], to_target[0]), math.asin(to_target[2] / dist)])
        error = np.array([wrap(want[0] - axis_ang[0]), want[1] - axis_ang[1]])
        if np.linalg.norm(error) < 1e-4:
            break
        jac = np.zeros((2, 2))
        for i in range(2):
            dq = np.zeros(2)
            dq[i] = 1e-4
            shifted, _ = _axis_angles(q + dq, l1, mount_xyz, mount_rotation)
            jac[:, i] = [wrap(shifted[0] - axis_ang[0]) / 1e-4, (shifted[1] - axis_ang[1]) / 1e-4]
        step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-3 * np.eye(2), error)
        q = q + np.clip(step, -0.5, 0.5)
    return np.array([wrap(q[0]), q[1]])


def _print_ik(x, y, z, l1, l2):
    q1, q2, ok = inverse(x, y, z, l1, l2)
    fx, fy, fz = forward(q1, q2, l1, l2)
    err = math.sqrt((fx - x) ** 2 + (fy - y) ** 2 + (fz - z) ** 2)
    print(f'target ({x:7.2f}, {y:7.2f}, {z:7.2f})  ->  q1 = {math.degrees(q1):8.2f} deg  '
          f'q2 = {math.degrees(q2):8.2f} deg  on_sphere = {ok}  fk error = {err:.4f}')


def main():
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    mode = argv[0] if argv else 'demo'
    vals = [float(a) for a in argv[1:]]
    if mode == 'fk' and len(vals) >= 2:
        l1, l2 = vals[2:4] if len(vals) >= 4 else (0.12, 0.10)
        x, y, z = forward(math.radians(vals[0]), math.radians(vals[1]), l1, l2)
        print(f'q1 = {vals[0]:.2f} deg  q2 = {vals[1]:.2f} deg  ->  tip ({x:.4f}, {y:.4f}, {z:.4f})')
    elif mode == 'ik' and len(vals) >= 3:
        l1, l2 = vals[3:5] if len(vals) >= 5 else (0.12, 0.10)
        _print_ik(vals[0], vals[1], vals[2], l1, l2)
    elif mode == 'cam' and len(vals) >= 5:
        q1, q2 = math.radians(vals[0]), math.radians(vals[1])
        mount = rpy_matrix(*[math.radians(a) for a in DEFAULT_MOUNT_RPY_DEG])
        base = camera_to_base(vals[2:5], q1, q2, 0.12, DEFAULT_MOUNT_XYZ, mount)
        cam_r, cam_p = camera_pose(q1, q2, 0.12, DEFAULT_MOUNT_XYZ, mount)
        print(f'camera at ({cam_p[0]:.4f}, {cam_p[1]:.4f}, {cam_p[2]:.4f}) looking along '
              f'({cam_r[0, 2]:.3f}, {cam_r[1, 2]:.3f}, {cam_r[2, 2]:.3f})')
        print(f'hand in camera frame {vals[2:5]} -> base frame ({base[0]:.4f}, {base[1]:.4f}, {base[2]:.4f})')
    else:
        print('Appendix 5 targets in cm, L1 = 12, L2 = 10, sphere radius = '
              f'{math.hypot(12.0, 10.0):.2f}')
        for x, y, z in APPENDIX5_TARGETS_CM:
            _print_ik(x, y, z, 12.0, 10.0)
        print('usage: kinematics_check fk q1 q2 [l1 l2] | ik x y z [l1 l2] | cam q1 q2 xc yc zc (angles in deg, metres)')


if __name__ == '__main__':
    main()
