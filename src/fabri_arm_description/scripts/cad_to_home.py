#!/usr/bin/env python3
"""Rebuild the generated block of urdf/arm.urdf.xacro from robotic_arm_description.zip.

The zip is made on Windows from the Fusion 360 file by build_ros2_package.py. Its URDF has
its zero at the pose the CAD was saved in, with every link frame lined up with the CAD world.
This script finds the joint angles of the firmware home pose (arm straight up, wrist roll
neutral, gripper in line with the forearm, jaws closed), moves every frame into that pose and
writes the links and joints between the BEGIN/END markers of the xacro.

It also corrects the zip's wrist names. Its wrist_pitch_joint turns about the forearm (a roll)
and its wrist_roll_joint is parallel to the elbow (a pitch).

Run inside the container:
    python3 src/fabri_arm_description/scripts/cad_to_home.py robotic_arm_description.zip \
        src/fabri_arm_description/urdf/arm.urdf.xacro
"""
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

PKG = 'robotic_arm_description/'
X, Y, Z = np.eye(3)

# zip joint -> (our name, axis at home that a rising servo angle turns about, servo size, mimic)
# Shoulder, elbow and pitch directions follow codes/servo.c (see the table in the xacro).
# The wrist roll's servo direction is not known yet, so +Z (up the forearm) is a guess.
# Fingers keep the zip's direction, where a rising value opens the jaws.
JOINTS = {
    'waist_joint': ('waist_joint', Z, 'big', None),
    'shoulder_joint': ('shoulder_joint', -Y, 'big', None),
    'elbow_joint': ('elbow_joint', Y, 'big', None),
    'wrist_pitch_joint': ('wrist_roll_joint', Z, 'small', None),
    'wrist_roll_joint': ('wrist_pitch_joint', -Y, 'small', None),
    'finger_left_joint': ('gripper_joint', None, 'small', None),
    'finger_right_joint': ('finger_right_joint', None, 'small', 'gripper_joint'),
}
CHAIN = list(JOINTS)
TCP_BACK_FROM_TIP = 0.01  # m, grasp centre this far back from the fingertips


def vec(text):
    return np.array([float(v) for v in text.split()])


def fmt(v, nd=6):
    return ' '.join('0' if abs(x) < 0.5 * 10**-nd else f'{x:.{nd}f}'.rstrip('0').rstrip('.') for x in v)


def rot(axis, q):
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def turn(v, target, axis):
    """Angle about axis that turns v as close as possible to target."""
    a = axis / np.linalg.norm(axis)
    v = v - (v @ a) * a
    t = target - (target @ a) * a
    return math.atan2(np.cross(v, t) @ a, v @ t)


def rpy(r):
    """URDF roll-pitch-yaw of a rotation matrix."""
    return np.array([math.atan2(r[2, 1], r[2, 2]),
                     math.asin(-max(-1.0, min(1.0, r[2, 0]))),
                     math.atan2(r[1, 0], r[0, 0])])


def stl_vertices(data):
    count = struct.unpack('<I', data[80:84])[0]
    tri = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.frombuffer(data[84:84 + count * 50], dtype=tri)['v'].reshape(-1, 3).astype(float)


def load(zip_path):
    z = zipfile.ZipFile(zip_path)
    root = ET.fromstring(z.read(PKG + 'urdf/robotic_arm.xacro'))
    joints, links = {}, {}
    for j in root.findall('joint'):
        o = j.find('origin')
        assert not vec(o.get('rpy', '0 0 0')).any(), 'expected rpy 0 on every generated joint'
        axis = j.find('axis')
        lim = j.find('limit')
        joints[j.get('name')] = {
            'parent': j.find('parent').get('link'), 'child': j.find('child').get('link'),
            'xyz': vec(o.get('xyz')),
            'axis': vec(axis.get('xyz')) if axis is not None else None,
            'lower': float(lim.get('lower')) if lim is not None else None,
        }
    for link in root.findall('link'):
        name = link.get('name')
        inertial = link.find('inertial')
        if inertial is None:
            continue
        i = inertial.find('inertia').attrib
        links[name] = {
            'mass': float(inertial.find('mass').get('value')),
            'com': vec(inertial.find('origin').get('xyz')),
            'inertia': np.array([[float(i['ixx']), float(i['ixy']), float(i['ixz'])],
                                 [float(i['ixy']), float(i['iyy']), float(i['iyz'])],
                                 [float(i['ixz']), float(i['iyz']), float(i['izz'])]]),
            'material': link.find('visual/material').get('name'),
            'verts': stl_vertices(z.read(f'{PKG}meshes/{name}.stl')),
        }
    return joints, links


def fk(joints, q):
    pose = {'base_link': (np.eye(3), np.zeros(3))}
    for name in CHAIN:
        j = joints[name]
        r, p = pose[j['parent']]
        pose[j['child']] = (r @ rot(j['axis'], q.get(name, 0.0)), p + r @ j['xyz'])
    return pose


def home_angles(joints, links):
    q = {}
    pose = fk(joints, q)

    # Waist: turn the arm so the shoulder axis lies along +-Y and the arm faces +X
    a_sh = pose['waist_link'][0] @ joints['shoulder_joint']['axis']
    q['waist_joint'] = turn(a_sh, Y if a_sh @ Y > 0 else -Y, joints['waist_joint']['axis'])

    # Shoulder: upper arm (shoulder axis to elbow axis) straight up
    pose = fk(joints, q)
    a_sh = pose['waist_link'][0] @ joints['shoulder_joint']['axis']
    upper = pose['upper_arm_link'][0] @ joints['elbow_joint']['xyz']
    q['shoulder_joint'] = turn(upper, Z, a_sh)

    # Elbow: forearm (elbow axis to wrist centre, where roll and pitch axes cross) straight up
    roll, pitch = joints['wrist_pitch_joint'], joints['wrist_roll_joint']   # zip names are swapped
    (s, t), *_ = np.linalg.lstsq(np.column_stack([roll['axis'], -pitch['axis']]), pitch['xyz'], rcond=None)
    gap = np.linalg.norm(s * roll['axis'] - pitch['xyz'] - t * pitch['axis'])
    centre = roll['xyz'] + (s * roll['axis'] + pitch['xyz'] + t * pitch['axis']) / 2
    pose = fk(joints, q)
    a_el = pose['upper_arm_link'][0] @ joints['elbow_joint']['axis']
    q['elbow_joint'] = turn(pose['forearm_link'][0] @ centre, Z, a_el)

    # Wrist roll: pitch axis parallel to the elbow axis again
    pose = fk(joints, q)
    a_el = pose['upper_arm_link'][0] @ joints['elbow_joint']['axis']
    a_roll = pose['forearm_link'][0] @ roll['axis']
    a_pitch = pose['wrist_link'][0] @ pitch['axis']
    q['wrist_pitch_joint'] = min((turn(a_pitch, sign * a_el, a_roll) for sign in (1, -1)), key=abs)

    # Wrist pitch: gripper in line with the forearm. The gripper points perpendicular to both
    # the line between the finger pivots and the finger axes, toward the fingertips.
    left, right = joints['finger_left_joint'], joints['finger_right_joint']
    g = np.cross(right['xyz'] - left['xyz'], left['axis'])
    g /= np.linalg.norm(g)
    if (links['finger_left_link']['verts'].mean(0)) @ g < 0:
        g = -g
    pose = fk(joints, q)
    a_pitch = pose['wrist_link'][0] @ pitch['axis']
    q['wrist_roll_joint'] = turn(pose['gripper_base_link'][0] @ g, Z, a_pitch)

    # Jaws closed: the generator's lower finger limit
    q['finger_left_joint'] = left['lower']
    q['finger_right_joint'] = right['lower']
    return q, gap, g


def generate(zip_path):
    joints, links = load(zip_path)
    q, gap, g = home_angles(joints, links)
    pose = fk(joints, q)
    out = []
    say = out.append

    for name, (ours, *_) in JOINTS.items():
        print(f'{ours:20s} CAD pose is {math.degrees(-q[name]):+7.2f} deg from home (zip convention)',
              file=sys.stderr)
    print(f'roll/pitch axis gap {gap * 1000:.3f} mm', file=sys.stderr)

    for link in ['base_link'] + [joints[n]['child'] for n in CHAIN]:
        r, _ = pose[link]
        d = links[link]
        verts = d['verts'] @ r.T
        if link == 'base_link':
            # The legs are thin and lie below 20 mm. Model only the hub.
            hub = verts[verts[:, 2] >= 0.02]
            radius = np.hypot(hub[:, 0], hub[:, 1]).max()
            height = verts[:, 2].max()
            shape = f'<cylinder radius="{radius:.4f}" length="{height:.4f}"/>'
            shape_xyz = np.array([0, 0, height / 2])
        else:
            lo, hi = verts.min(0), verts.max(0)
            shape = f'<box size="{fmt(hi - lo, 4)}"/>'
            shape_xyz = (lo + hi) / 2
        inertia = r @ d['inertia'] @ r.T
        say(f'  <xacro:part name="{link}" material="{d["material"]}" mesh_rpy="{fmt(rpy(r))}"')
        say(f'              mass="{d["mass"]}" com="{fmt(r @ d["com"])}"')
        say(f'              ixx="{inertia[0, 0]:.4e}" ixy="{inertia[0, 1]:.4e}" ixz="{inertia[0, 2]:.4e}"'
            f' iyy="{inertia[1, 1]:.4e}" iyz="{inertia[1, 2]:.4e}" izz="{inertia[2, 2]:.4e}">')
        say(f'    <shape><origin xyz="{fmt(shape_xyz, 4)}"/><geometry>{shape}</geometry></shape>')
        say('  </xacro:part>')
        say('')

        for n in CHAIN:
            j = joints[n]
            if j['parent'] != link:
                continue
            ours, want, size, mimic = JOINTS[n]
            limits = mimic or ours
            axis = pose[link][0] @ j['axis']
            axis /= np.linalg.norm(axis)
            if want is not None:
                if axis @ want < 0:
                    axis = -axis
                print(f'{ours:20s} axis {math.degrees(math.acos(min(1.0, axis @ want))):.2f} deg from {want}',
                      file=sys.stderr)
            xyz = pose[j['child']][1] - pose[link][1]
            say(f'  <xacro:servo_joint name="{ours}" parent="{link}" child="{j["child"]}"'
                f' xyz="{fmt(xyz)}" axis="{fmt(axis)}"')
            say(f'                     lower="${{{limits}_lower}}" upper="${{{limits}_upper}}"'
                f' effort="${{{size}_servo_effort}}"' + (f' mimic="{mimic}"/>' if mimic else '/>'))
            say('')

    # Grasp centre: between the fingertips, a little back from the tips
    tips = np.vstack([links[f]['verts'] @ pose[f][0].T + pose[f][1] for f in ('finger_left_link', 'finger_right_link')])
    top = tips[:, 2].max()
    near = tips[tips[:, 2] > top - 0.015]
    tcp = np.array([*near[:, :2].mean(0), top - TCP_BACK_FROM_TIP]) - pose['gripper_base_link'][1]
    say('  <link name="tcp"/>')
    say('  <joint name="tcp_joint" type="fixed">')
    say('    <parent link="gripper_base_link"/>')
    say('    <child link="tcp"/>')
    say(f'    <origin xyz="{fmt(tcp, 4)}"/>')
    say('  </joint>')
    print(f'gripper direction at home {np.round(pose["gripper_base_link"][0] @ g, 4)}', file=sys.stderr)
    return '\n'.join(out)


def main():
    zip_path, xacro_path = sys.argv[1:3]
    block = generate(zip_path)
    text = open(xacro_path).read()
    begin, end = '<!-- BEGIN generated by scripts/cad_to_home.py -->', '<!-- END generated -->'
    pattern = re.compile(re.escape(begin) + '.*?' + re.escape(end), re.S)
    assert pattern.search(text), f'markers not found in {xacro_path}'
    text = pattern.sub(lambda _: f'{begin}\n{block}\n  {end}', text)
    open(xacro_path, 'w').write(text)
    print(f'wrote {xacro_path}', file=sys.stderr)


if __name__ == '__main__':
    main()
