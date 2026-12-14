#!/usr/bin/env python3
"""Helpers for scripts/calib_lidar_cam.sh (pure Python, no numpy, runs anywhere).

  calib_tools.py nominal                      T_lidar_camera implied by the URDF
  calib_tools.py init-guess CALIB_JSON [--pitch 10 --yaw -4 --roll 0 | --nominal] [--force]
        write results.init_T_lidar_camera (dvlc's manual-guess key) into calib.json:
        the URDF extrinsic, rotated in the camera's optical frame by the given angles.
        The defaults are the correction estimated from rover_20261203_184208_hq
        (GLIM map vs OAK-D stereo depth). Keeps an existing guess unless --force.
  calib_tools.py result CALIB_JSON [--out YAML]
        print dvlc's results.T_lidar_camera, how far it is from the URDF, and the
        oakd_joint <origin> that puts it into robot.urdf.xacro.

dvlc convention: T_lidar_camera = [x, y, z, qx, qy, qz, qw], p_lidar = T * p_camera,
camera = optical frame (x right, y down, z forward). Same as the run package's
T_lidar_cam. Optical-frame angles here: yaw about y (down), pitch about x (right;
positive tilts the view up), roll about z (forward); R = Rz(roll) Rx(pitch) Ry(yaw).
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
URDF = REPO / 'ros2_ws/src/robot_slam/urdf/robot.urdf.xacro'


# ── small 4x4 / 3x3 algebra ──────────────────────────────────────────────────
def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))]
            for i in range(len(A))]


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def make_T(R, t):
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0, 0, 0, 1]]


def split_T(T):
    return [row[:3] for row in T[:3]], [T[0][3], T[1][3], T[2][3]]


def inv_T(T):
    R, t = split_T(T)
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    return make_T(Rt, [-sum(Rt[i][k] * t[k] for k in range(3)) for i in range(3)])


def urdf_rpy_to_R(r, p, y):            # URDF: fixed-axis roll, pitch, yaw = Rz Ry Rx
    return matmul(rot_z(y), matmul(rot_y(p), rot_x(r)))


def R_to_urdf_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2][0])))
    return math.atan2(R[2][1], R[2][2]), p, math.atan2(R[1][0], R[0][0])


def R_to_quat(R):                       # -> (qx, qy, qz, qw)
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s, 0.25 * s)
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        q = (0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s, (R[2][1] - R[1][2]) / s)
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        q = ((R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s, (R[0][2] - R[2][0]) / s)
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        q = ((R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s, (R[1][0] - R[0][1]) / s)
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


def quat_to_R(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def T_to_vec(T):
    R, t = split_T(T)
    return list(t) + list(R_to_quat(R))


def vec_to_T(v):
    return make_T(quat_to_R(*v[3:7]), v[:3])


def rot_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2))))


def optical_angles(R):
    """Inverse of R = Rz(roll) Rx(pitch) Ry(yaw) -> (yaw, pitch, roll) in degrees."""
    pitch = math.asin(max(-1.0, min(1.0, R[2][1])))
    yaw = math.atan2(-R[2][0], R[2][2])
    roll = math.atan2(-R[0][1], R[1][1])
    return tuple(math.degrees(a) for a in (yaw, pitch, roll))


def optical_delta(yaw, pitch, roll):
    return matmul(rot_z(math.radians(roll)), matmul(rot_x(math.radians(pitch)), rot_y(math.radians(yaw))))


# ── URDF ─────────────────────────────────────────────────────────────────────
def urdf_joint(name, text):
    m = re.search(r'<joint\s+name="%s".*?<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"' % re.escape(name),
                  text, re.S)
    if not m:
        sys.exit(f'joint {name} (with <origin xyz=.. rpy=..>) not found in {URDF}')
    xyz = [float(v) for v in m.group(1).split()]
    rpy = [float(v) for v in m.group(2).split()]
    return make_T(urdf_rpy_to_R(*rpy), xyz)


def urdf_frames():
    text = URDF.read_text()
    return (urdf_joint('lidar_joint', text), urdf_joint('oakd_joint', text),
            urdf_joint('oakd_optical_joint', text))


def nominal_T_lidar_cam():
    T_base_lidar, T_base_oakd, T_oakd_opt = urdf_frames()
    return matmul(inv_T(T_base_lidar), matmul(T_base_oakd, T_oakd_opt))


def fmt_T(T):
    return '\n'.join('    [' + ', '.join(f'{v: .6f}' for v in row) + ']' for row in T)


# ── commands ─────────────────────────────────────────────────────────────────
def cmd_nominal(_a):
    T = nominal_T_lidar_cam()
    print('URDF T_lidar_camera (optical):\n' + fmt_T(T))
    print('dvlc vector [x y z qx qy qz qw]:', [round(v, 6) for v in T_to_vec(T)])


def cmd_init_guess(a):
    path = Path(a.calib_json)
    cfg = json.loads(path.read_text())
    res = cfg.setdefault('results', {})
    if 'init_T_lidar_camera' in res and not a.force:
        print(f'{path}: keeping the existing results.init_T_lidar_camera (--force replaces it)')
        return
    T = nominal_T_lidar_cam()
    if not a.nominal:
        R, t = split_T(T)
        T = make_T(matmul(R, optical_delta(a.yaw, a.pitch, a.roll)), t)
    res['init_T_lidar_camera'] = T_to_vec(T)
    path.write_text(json.dumps(cfg, indent=2))
    what = 'URDF extrinsic' if a.nominal else \
        f'URDF extrinsic rotated yaw {a.yaw:+g}°, pitch {a.pitch:+g}°, roll {a.roll:+g}° (optical frame)'
    print(f'{path}: init_T_lidar_camera = {what}')


def cmd_result(a):
    cfg = json.loads(Path(a.calib_json).read_text())
    vec = cfg.get('results', {}).get('T_lidar_camera')
    if vec is None:
        sys.exit(f'{a.calib_json}: no results.T_lidar_camera (calibrate has not finished)')
    T = vec_to_T(vec)
    T_nom = nominal_T_lidar_cam()
    R, t = split_T(T)
    R0, t0 = split_T(T_nom)
    R0t = [[R0[j][i] for j in range(3)] for i in range(3)]
    dR = matmul(R0t, R)                  # correction in the nominal optical frame
    yaw, pitch, roll = optical_angles(dR)
    dt = [t[i] - t0[i] for i in range(3)]
    dt_norm = math.sqrt(sum(v * v for v in dt))

    T_base_lidar, _, T_oakd_opt = urdf_frames()
    T_base_oakd = matmul(T_base_lidar, matmul(T, inv_T(T_oakd_opt)))
    Rb, tb = split_T(T_base_oakd)
    rpy = R_to_urdf_rpy(Rb)

    init = cfg['results'].get('init_T_lidar_camera') or cfg['results'].get('init_T_lidar_camera_auto')
    print('dvlc T_lidar_camera (optical):\n' + fmt_T(T))
    print(f'vs URDF: rotation {rot_angle_deg(dR):.2f}° '
          f'(optical yaw {yaw:+.2f}°, pitch {pitch:+.2f}° [+ = view tilted up], roll {roll:+.2f}°)')
    print(f'         translation {dt_norm * 100:.1f} cm  (lidar frame dx {dt[0]:+.3f}, dy {dt[1]:+.3f}, dz {dt[2]:+.3f} m)')
    if init:
        Ri, _ = split_T(vec_to_T(init))
        moved = rot_angle_deg(matmul([[Ri[j][i] for j in range(3)] for i in range(3)], R))
        print(f'         moved {moved:.2f}° from the initial guess')
    origin = (f'<origin xyz="{tb[0]:.4f} {tb[1]:.4f} {tb[2]:.4f}" '
              f'rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>')
    print('\nrobot.urdf.xacro, joint oakd_joint (base_link -> oakd_link), keeping lidar_joint as is:')
    print('    ' + origin)
    warn = []
    if dt_norm > 0.10:
        warn.append(f'translation moved {dt_norm * 100:.0f} cm from the URDF: check against a tape '
                    'measure; translation is the weakly constrained part of this calibration')
    if rot_angle_deg(dR) > 20:
        warn.append('rotation differs by more than 20° from the URDF: check the result in the viewer')
    for w in warn:
        print('WARNING: ' + w)
    if a.out:
        Path(a.out).write_text(
            f'# from {a.calib_json}\n'
            f'T_lidar_camera: {[round(v, 6) for v in vec]}  # x y z qx qy qz qw\n'
            f'delta_vs_urdf: {{rotation_deg: {rot_angle_deg(dR):.3f}, optical_yaw_deg: {yaw:.3f}, '
            f'optical_pitch_deg: {pitch:.3f}, optical_roll_deg: {roll:.3f}, translation_m: {dt_norm:.4f}}}\n'
            f'urdf_oakd_joint_origin: \'{origin}\'\n')
        print(f'\nwritten: {a.out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('nominal').set_defaults(func=cmd_nominal)
    g = sub.add_parser('init-guess')
    g.add_argument('calib_json')
    g.add_argument('--yaw', type=float, default=-4.0)
    g.add_argument('--pitch', type=float, default=10.0)
    g.add_argument('--roll', type=float, default=0.0)
    g.add_argument('--nominal', action='store_true', help='plain URDF extrinsic, no correction')
    g.add_argument('--force', action='store_true')
    g.set_defaults(func=cmd_init_guess)
    r = sub.add_parser('result')
    r.add_argument('calib_json')
    r.add_argument('--out')
    r.set_defaults(func=cmd_result)
    a = ap.parse_args()
    a.func(a)


if __name__ == '__main__':
    main()
