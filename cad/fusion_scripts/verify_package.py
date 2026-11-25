#!/usr/bin/env python3
"""Offline checks for robotic_arm_description (no ROS needed).

- resolves the xacro includes ($(find pkg) -> local folder)
- URDF is one tree rooted at 'world', meshes exist, limits/inertias are sane
- ros2_control + controllers.yaml joints match the URDF, launch files compile
- renders the arm at a few joint configurations to C:/airost/fusion_export/renders
"""
import os
import py_compile
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_ros2_package import read_stl  # noqa: E402

PKG = 'robotic_arm_description'
PKG_DIR = os.path.join(r'C:\airost\ros2_ws\src', PKG)
RENDER_DIR = r'C:\airost\fusion_export\renders'
problems = []


def check(cond, msg):
    if not cond:
        problems.append(msg)
    return cond


def load_xacro(path):
    txt = open(path, encoding='utf-8').read().replace('$(find %s)' % PKG, PKG_DIR.replace('\\', '/'))
    root = ET.fromstring(txt)
    out = ET.Element('robot', root.attrib)
    for el in list(root):
        if el.tag.endswith('include'):
            out.extend(list(load_xacro(el.get('filename'))))
        else:
            out.append(el)
    return out


def vec(s):
    return np.array([float(x) for x in s.split()])


def rot(axis, q):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def main():
    robot = load_xacro(os.path.join(PKG_DIR, 'urdf', 'robotic_arm.xacro'))
    links = {l.get('name'): l for l in robot.findall('link')}
    joints = {j.get('name'): j for j in robot.findall('joint')}

    # ---- tree
    parent_of = {}
    for jn, j in joints.items():
        p, c = j.find('parent').get('link'), j.find('child').get('link')
        check(p in links and c in links, '%s references unknown link' % jn)
        check(c not in parent_of, 'link %s has two parents' % c)
        parent_of[c] = (p, jn)
    roots = [l for l in links if l not in parent_of]
    check(roots == ['world'], 'roots should be [world], got %s' % roots)

    # ---- links
    meshes = {}
    for ln, l in links.items():
        if ln == 'world':
            continue
        inert = l.find('inertial')
        m = float(inert.find('mass').get('value'))
        ia = inert.find('inertia').attrib
        I = np.array([[float(ia['ixx']), float(ia['ixy']), float(ia['ixz'])],
                      [float(ia['ixy']), float(ia['iyy']), float(ia['iyz'])],
                      [float(ia['ixz']), float(ia['iyz']), float(ia['izz'])]])
        ev = np.linalg.eigvalsh(I)
        check(m > 0, '%s mass <= 0' % ln)
        check(ev.min() > 0, '%s inertia not positive definite' % ln)
        check(ev[0] + ev[1] >= ev[2] * 0.999, '%s inertia violates triangle inequality' % ln)
        for tag in ('visual', 'collision'):
            fn = l.find(tag).find('geometry').find('mesh').get('filename')
            path = fn.replace('file://', '')
            if check(os.path.exists(path), '%s %s mesh missing: %s' % (ln, tag, path)) and tag == 'visual':
                meshes[ln] = read_stl(path)
        print('%-18s mass=%.4f kg  tris=%6d  inertia eig=%s' % (ln, m, len(meshes.get(ln, [])), np.array2string(ev, precision=7)))

    # ---- joints
    movable = []
    for jn, j in joints.items():
        if j.get('type') == 'fixed':
            continue
        movable.append(jn)
        ax = vec(j.find('axis').get('xyz'))
        lim = j.find('limit')
        check(abs(np.linalg.norm(ax) - 1) < 1e-3, '%s axis not unit' % jn)
        check(lim is not None and float(lim.get('lower')) < float(lim.get('upper')), '%s bad limits' % jn)
        check(float(lim.get('effort')) > 0 and float(lim.get('velocity')) > 0, '%s effort/velocity' % jn)

    # ---- ros2_control / controllers
    rc = robot.find('ros2_control')
    rc_joints = [j.get('name') for j in rc.findall('joint')]
    check(sorted(rc_joints) == sorted(movable), 'ros2_control joints %s != movable %s' % (rc_joints, movable))
    plugin = [p for g in robot.findall('gazebo') for p in g.findall('plugin')]
    check(any(p.get('filename') == 'gz_ros2_control-system' for p in plugin), 'gz_ros2_control plugin missing')
    params = [p.find('parameters').text for p in plugin if p.find('parameters') is not None]
    check(params and os.path.exists(params[0]), 'controllers.yaml path does not resolve: %s' % params)
    ctl = open(os.path.join(PKG_DIR, 'config', 'controllers.yaml'), encoding='utf-8').read()
    ctl_joints = sum((re.findall(r'\w+', m) for m in re.findall(r'joints: \[(.*?)\]', ctl)), [])
    check(sorted(ctl_joints) == sorted(movable), 'controllers.yaml joints %s != %s' % (ctl_joints, movable))

    # ---- python files
    for f in ('launch/display.launch.py', 'launch/gazebo.launch.py', 'setup.py'):
        try:
            py_compile.compile(os.path.join(PKG_DIR, f), cfile=os.path.join(RENDER_DIR, 'compile_check.pyc'), doraise=True)
        except py_compile.PyCompileError as e:
            problems.append('%s: %s' % (f, e))
    pkgxml = ET.parse(os.path.join(PKG_DIR, 'package.xml')).getroot()
    check(pkgxml.find('name').text == PKG, 'package.xml name')

    # ---- forward kinematics
    order = []

    def depth(l):
        return 0 if l not in parent_of else 1 + depth(parent_of[l][0])
    order = sorted(links, key=depth)

    def fk(q):
        T = {'world': (np.eye(3), np.zeros(3))}
        for ln in order:
            if ln == 'world':
                continue
            p, jn = parent_of[ln]
            j = joints[jn]
            Rp, tp = T[p]
            o = vec(j.find('origin').get('xyz'))
            R = Rp
            if j.get('type') != 'fixed':
                R = Rp @ rot(vec(j.find('axis').get('xyz')), q.get(jn, 0.0))
            T[ln] = (R, tp + Rp @ o)
        return T

    T0 = fk({})
    print('\nzero pose link origins (m):')
    for ln in order[1:]:
        print('  %-18s %s' % (ln, np.round(T0[ln][1], 4)))
    allv = np.concatenate([(meshes[l].reshape(-1, 3) @ T0[l][0].T + T0[l][1]) for l in meshes])
    print('robot extent at zero pose: min %s max %s' % (np.round(allv.min(0), 3), np.round(allv.max(0), 3)))
    check(abs(allv[:, 2].min()) < 2e-3, 'base bottom not at z=0 (min z %.4f)' % allv[:, 2].min())

    # gripper direction: does +q open or close?
    def finger_gap(qf):
        T = fk({'finger_left_joint': qf, 'finger_right_joint': qf})
        a = meshes['finger_left_link'].reshape(-1, 3) @ T['finger_left_link'][0].T + T['finger_left_link'][1]
        b = meshes['finger_right_link'].reshape(-1, 3) @ T['finger_right_link'][0].T + T['finger_right_link'][1]
        return np.linalg.norm(a.mean(0) - b.mean(0))
    gaps = {qf: finger_gap(qf) for qf in (-0.4, 0.0, 0.4)}
    print('finger centroid gap: ' + ', '.join('q=%+.1f -> %.1f mm' % (k, v * 1000) for k, v in gaps.items()))

    render(meshes, fk, order)

    print('\n' + ('ALL CHECKS PASSED' if not problems else 'PROBLEMS:\n  ' + '\n  '.join(problems)))
    return 1 if problems else 0


COL = {'base_link': '#404040', 'waist_link': '#1f5bbf', 'upper_arm_link': '#d9d9d9', 'forearm_link': '#1f5bbf',
       'wrist_link': '#d9d9d9', 'gripper_base_link': '#1f5bbf', 'finger_left_link': '#e05a2b',
       'finger_right_link': '#2bb35a'}


def render(meshes, fk, order):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    os.makedirs(RENDER_DIR, exist_ok=True)
    rng = np.random.default_rng(0)
    sub = {}
    for ln, t in meshes.items():
        k = min(len(t), 60000)
        sub[ln] = t[rng.choice(len(t), k, replace=False)]
    poses = [
        ('zero pose (CAD pose)', {}),
        ('waist 0.6, shoulder -0.4, elbow 0.5, wrist 0.3', {'waist_joint': 0.6, 'shoulder_joint': -0.4,
                                                         'elbow_joint': 0.5, 'wrist_pitch_joint': 0.3}),
        ('waist -0.8, shoulder 0.5, elbow -0.6, roll 1.0', {'waist_joint': -0.8, 'shoulder_joint': 0.5,
                                                         'elbow_joint': -0.6, 'wrist_roll_joint': 1.0}),
    ]
    fig = plt.figure(figsize=(16, 11))
    light = np.array([0.4, -0.5, 0.8]) / np.linalg.norm([0.4, -0.5, 0.8])
    for i, (title, q) in enumerate(poses + [('gripper -0.4 / 0 / +0.4', None)]):
        ax = fig.add_subplot(2, 2, i + 1, projection='3d')
        if q is None:
            draw_gripper(ax, sub, fk, light, Poly3DCollection)
        else:
            T = fk(q)
            pts = []
            for ln, t in sub.items():
                R, p = T[ln]
                w = t.reshape(-1, 3) @ R.T + p
                pts.append(w)
                tri = w.reshape(-1, 3, 3)
                add(ax, tri, COL.get(ln, '#999999'), light, Poly3DCollection)
            pts = np.concatenate(pts)
            frame(ax, pts)
        ax.set_title(title, fontsize=10)
    plt.tight_layout()
    out = os.path.join(RENDER_DIR, 'robotic_arm_poses.png')
    plt.savefig(out, dpi=110)
    print('render: ' + out)


def add(ax, tri, color, light, Poly3DCollection):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    shade = 0.45 + 0.55 * np.abs(n @ light)
    import matplotlib.colors as mc
    base = np.array(mc.to_rgb(color))
    fc = np.clip(base[None, :] * shade[:, None], 0, 1)
    ax.add_collection3d(Poly3DCollection(tri, facecolors=fc, edgecolors='none'))


def frame(ax, pts, pad=0.01):
    lo, hi = pts.min(0) - pad, pts.max(0) + pad
    c, r = (lo + hi) / 2, (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(max(0, c[2] - r), c[2] + r)
    ax.set_xlabel('x')
    ax.set_ylabel('y')
    ax.set_zlabel('z')
    ax.view_init(elev=22, azim=-60)


def draw_gripper(ax, sub, fk, light, Poly3DCollection):
    pts = []
    for k, qf in enumerate((-0.4, 0.0, 0.4)):
        T = fk({'finger_left_joint': qf, 'finger_right_joint': qf})
        shift = np.array([0, k * 0.09, 0])
        for ln in ('gripper_base_link', 'finger_left_link', 'finger_right_link'):
            R, p = T[ln]
            w = sub[ln].reshape(-1, 3) @ R.T + p + shift
            pts.append(w)
            add(ax, w.reshape(-1, 3, 3), COL[ln], light, Poly3DCollection)
    frame(ax, np.concatenate(pts), pad=0.005)
    ax.view_init(elev=60, azim=-90)


if __name__ == '__main__':
    sys.exit(main())
