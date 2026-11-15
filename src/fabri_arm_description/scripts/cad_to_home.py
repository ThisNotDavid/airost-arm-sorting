#!/usr/bin/env python3
"""Rebuild urdf/arm.urdf.xacro's generated block and meshes/ from robotic_arm_description.zip.

The zip is made on Windows from the Fusion 360 file by build_ros2_package.py. Its URDF has
its zero at the pose the CAD was saved in, with every link frame lined up with the CAD world.
This script finds the joint angles of the firmware home pose (arm straight up, wrist roll
neutral, gripper in line with the forearm, jaws closed), moves every frame into that pose and
writes the links and joints between the BEGIN/END markers of the xacro. It also writes every
STL into meshes/ (git-ignored, CAD licence).

Two things in the zip get corrected:
- Its wrist_pitch_joint turns about the forearm (a roll) and its wrist_roll_joint is parallel
  to the elbow (a pitch), so the names are swapped.
- Each finger is one welded mesh (gear, two bars and jaw) turning about the gear, which makes
  the jaws close in a V. The real gripper is a 4-bar linkage that keeps the jaws nearly upright.
  The script finds the linkage pins from the holes in the mesh, splits each finger into crank,
  rocker and jaw, and closes the loop in Gazebo. RViz, which can't do loops, gets linear mimic
  joints fitted to the 4-bar.

Run inside the container, from the workspace root:
    python3 src/fabri_arm_description/scripts/cad_to_home.py robotic_arm_description.zip
"""
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np

PKG = 'robotic_arm_description/'
HERE = Path(__file__).resolve().parents[1]
X, Y, Z = np.eye(3)
TRI = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])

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
FINGERS = {'finger_left_link': 'finger_left_joint', 'finger_right_link': 'finger_right_joint'}
TCP_BACK_FROM_TIP = 0.01   # m, grasp centre this far back from the fingertips
JAW_PAD = 0.03             # m, the jaw's collision box covers its top 30 mm (the gripping zone)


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
    return np.frombuffer(data[84:84 + count * 50], dtype=TRI)['v'].reshape(-1, 3).astype(float)


def write_stl(path, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=TRI)
    rec['n'], rec['v'] = n, tris.reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(b'cad_to_home.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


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
            'upper': float(lim.get('upper')) if lim is not None else None,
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
            'stl': z.read(f'{PKG}meshes/{name}.stl'),
            'collision_stl': z.read(f'{PKG}meshes/{name}_collision.stl'),
        }
        links[name]['verts'] = stl_vertices(links[name]['stl'])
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


# ---- gripper linkage ----

def find_pins(tris, pivot):
    """Linkage pins B, C, D of one finger: through-holes parallel to X above the gear pivot.

    tris are the finger's triangles in the home frame (m). Hole walls are small facets whose
    normals are perpendicular to X. Each one votes along its normal for a centre 0.7 to 4 mm
    away, and real holes collect the most votes.
    """
    t = tris * 1000
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(n, axis=1)
    n = n / np.maximum(area[:, None], 1e-12)
    cen = t.mean(1)
    wall = (np.abs(n[:, 0]) < 0.1) & (area < 2.0)
    p2, d2, x = cen[wall][:, 1:], n[wall][:, 1:], cen[wall][:, 0]
    d2 /= np.linalg.norm(d2, axis=1)[:, None]
    steps = np.concatenate([np.arange(-4, -0.6, 0.1), np.arange(0.7, 4, 0.1)])
    votes = (p2[:, None, :] + steps[None, :, None] * d2[:, None, :]).reshape(-1, 2)
    keys, count = np.unique(np.round(votes / 0.25).astype(int), axis=0, return_counts=True)
    pins = []
    for k in np.argsort(-count)[:400]:
        c = keys[k] * 0.25
        if any(np.linalg.norm(c - p) < 2.5 for p in pins):
            continue
        near = np.linalg.norm(p2 - c, axis=1) < 4.5
        radius = np.median(np.linalg.norm(p2[near] - c, axis=1))
        through = x[near].max() - x[near].min() >= 14.0
        if 1.0 <= radius <= 1.8 and through and c[1] > pivot[2] * 1000 + 10:
            pins.append(c)
        if len(pins) == 3:
            break
    assert len(pins) == 3, f'expected 3 linkage pins, found {len(pins)}'
    pins.sort(key=lambda c: c[1])   # by height: B, C, D
    return [np.array([pivot[0], c[0] / 1000, c[1] / 1000]) for c in pins]


def split_finger(tris, B, C, D):
    """Assign each triangle to the crank, rocker or jaw by its centroid (home frame)."""
    cen = tris.mean(1)
    y_split = (C[1] + B[1]) / 2
    c_side = np.sign(cen[:, 1] - y_split) == np.sign(C[1] - y_split)
    jaw = (cen[:, 2] >= D[2] - 0.004) | (c_side & (cen[:, 2] >= C[2]))
    rocker = ~jaw & ~c_side & (cen[:, 2] >= B[2] - 0.008)
    return {'crank': tris[~jaw & ~rocker], 'rocker': tris[rocker], 'jaw': tris[jaw]}


def four_bar(A, B, C, D, axis, q_max, steps=73):
    """Solve the crank A-C, jaw C-D, rocker B-D linkage for crank angles 0..q_max about axis.

    Returns the linear mimic multipliers (jaw relative to the crank, rocker), the worst gap at D
    when RViz moves the links with those linear mimics, and a table for the log.
    """
    e1 = np.cross(axis, Z)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)            # a positive turn about axis takes e1 toward e2

    def flat(v):
        return np.array([v @ e1, v @ e2])

    def r2(t):
        return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])

    def ang(v):
        return math.atan2(v[1], v[0])

    a, b, c0, d0 = flat(A), flat(B), flat(C), flat(D)
    coupler, rocker = np.linalg.norm(d0 - c0), np.linalg.norm(d0 - b)
    rows, d_prev = [], d0
    for t in np.linspace(0, q_max, steps):
        c = a + r2(t) @ (c0 - a)
        dist = np.linalg.norm(b - c)
        along = (coupler**2 - rocker**2 + dist**2) / (2 * dist)
        h = math.sqrt(max(coupler**2 - along**2, 0.0))
        u = (b - c) / dist
        perp = np.array([-u[1], u[0]])
        d = min((c + along * u + s * h * perp for s in (1, -1)), key=lambda p: np.linalg.norm(p - d_prev))
        d_prev = d
        jaw_turn = ang(d - c) - ang(d0 - c0)
        rows.append((t, jaw_turn - t, ang(d - b) - ang(d0 - b), jaw_turn))
    rows = np.array(rows)
    m_jaw = (rows[:, 0] @ rows[:, 1]) / (rows[:, 0] @ rows[:, 0])
    m_rocker = (rows[:, 0] @ rows[:, 2]) / (rows[:, 0] @ rows[:, 0])
    gap = max(np.linalg.norm((a + r2(t) @ (c0 - a) + r2(t + m_jaw * t) @ (d0 - c0))
                             - (b + r2(m_rocker * t) @ (d0 - b))) for t in rows[:, 0])
    return m_jaw, m_rocker, gap, rows


def part_inertial(tris, mass, origin):
    """Mass share, centre and box inertia of a mesh part, by surface area."""
    area = np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1)
    com = (tris.mean(1) * area[:, None]).sum(0) / area.sum() - origin
    size = tris.reshape(-1, 3).max(0) - tris.reshape(-1, 3).min(0)
    sx, sy, sz = size ** 2
    inertia = mass / 12 * np.diag([sy + sz, sx + sz, sx + sy])
    return area.sum(), com, inertia


# ---- output ----

def say_part(say, name, material, mesh_rpy, mass, com, inertia, shape, shape_xyz, mesh_collision=True):
    say(f'  <xacro:part name="{name}" material="{material}" mesh_rpy="{fmt(mesh_rpy)}"'
        + ('' if mesh_collision else ' mesh_collision="false"'))
    say(f'              mass="{mass:.6g}" com="{fmt(com)}"')
    say(f'              ixx="{inertia[0, 0]:.4e}" ixy="{inertia[0, 1]:.4e}" ixz="{inertia[0, 2]:.4e}"'
        f' iyy="{inertia[1, 1]:.4e}" iyz="{inertia[1, 2]:.4e}" izz="{inertia[2, 2]:.4e}">')
    say(f'    <shape><origin xyz="{fmt(shape_xyz, 4)}"/><geometry>{shape}</geometry></shape>')
    say('  </xacro:part>')
    say('')


def box(points):
    lo, hi = points.reshape(-1, 3).min(0), points.reshape(-1, 3).max(0)
    return f'<box size="{fmt(hi - lo, 4)}"/>', (lo + hi) / 2


def generate(zip_path, mesh_dir):
    joints, links = load(zip_path)
    q, gap, g = home_angles(joints, links)
    pose = fk(joints, q)
    out, loops = [], []
    say = out.append

    for name, (ours, *_) in JOINTS.items():
        print(f'{ours:20s} CAD pose is {math.degrees(-q[name]):+7.2f} deg from home (zip convention)',
              file=sys.stderr)
    print(f'roll/pitch axis gap {gap * 1000:.3f} mm', file=sys.stderr)

    for link in ['base_link'] + [joints[n]['child'] for n in CHAIN]:
        r, p = pose[link]
        d = links[link]
        if link in FINGERS:
            loops.append(finger(say, link, joints, links, pose, mesh_dir))
        else:
            verts = d['verts'] @ r.T
            if link == 'base_link':
                # The legs are thin and lie below 20 mm. Model only the hub.
                hub = verts[verts[:, 2] >= 0.02]
                radius = np.hypot(hub[:, 0], hub[:, 1]).max()
                height = verts[:, 2].max()
                shape = f'<cylinder radius="{radius:.4f}" length="{height:.4f}"/>'
                shape_xyz = np.array([0, 0, height / 2])
            else:
                shape, shape_xyz = box(verts)
            say_part(say, link, d['material'], rpy(r), d['mass'], r @ d['com'],
                     r @ d['inertia'] @ r.T, shape, shape_xyz)
            (mesh_dir / f'{link}.stl').write_bytes(d['stl'])
            # The zip's simplified base hull bridges the gaps between the legs, so objects on the
            # ground near the arm rest on an invisible ramp. The base never moves, so its exact
            # mesh is cheap enough to collide with.
            collision = d['stl'] if link == 'base_link' else d['collision_stl']
            (mesh_dir / f'{link}_collision.stl').write_bytes(collision)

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

    # Gazebo closes each linkage at pin D. A ball joint, so the planar loop isn't over-constrained.
    say('  <xacro:if value="$(arg sim)">')
    for name, rocker, jaw, d_in_jaw in loops:
        say('    <gazebo>')
        say(f'      <joint name="{name}" type="ball">')
        say(f'        <parent>{rocker}</parent>')
        say(f'        <child>{jaw}</child>')
        say(f'        <pose>{fmt(d_in_jaw)} 0 0 0</pose>')
        say('      </joint>')
        say('    </gazebo>')
    say('  </xacro:if>')
    say('')

    # Grasp centre: between the fingertips, a little back from the tips
    tips = np.vstack([links[f]['verts'] @ pose[f][0].T + pose[f][1] for f in FINGERS])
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


def finger(say, link, joints, links, pose, mesh_dir):
    """Emit one finger as crank (link), rocker and jaw. Returns the Gazebo loop joint to add."""
    r, A = pose[link]
    zip_joint = joints[FINGERS[link]]
    gb = pose[zip_joint['parent']][1]
    axis = pose[zip_joint['parent']][0] @ zip_joint['axis']
    axis /= np.linalg.norm(axis)
    assert abs(axis @ X) > 0.9998, 'finger axes are expected along X at home'
    tris = (links[link]['verts'] @ r.T + A).reshape(-1, 3, 3)
    B, C, D = find_pins(tris, A)
    parts = split_finger(tris, B, C, D)
    q_max = zip_joint['upper'] - zip_joint['lower']
    m_jaw, m_rocker, gap, rows = four_bar(A, B, C, D, axis, q_max)

    side = link.replace('_link', '')
    rocker, jaw = f'{side}_rocker_link', f'{side}_jaw_link'
    print(f'{link}: pins (y, z mm) A {np.round(A[1:] * 1000, 1)} B {np.round(B[1:] * 1000, 1)} '
          f'C {np.round(C[1:] * 1000, 1)} D {np.round(D[1:] * 1000, 1)}', file=sys.stderr)
    for t, _, rock, jaw_turn in rows[::12]:
        print(f'   crank {math.degrees(t):5.1f} deg: jaw turns {math.degrees(jaw_turn):+5.2f}, '
              f'rocker {math.degrees(rock):+6.2f}', file=sys.stderr)
    print(f'   mimic multipliers: jaw {m_jaw:+.4f} (relative to crank), rocker {m_rocker:+.4f}, '
          f'worst RViz gap at D {gap * 1000:.2f} mm', file=sys.stderr)

    origins = {'crank': A, 'rocker': B, 'jaw': C}
    names = {'crank': link, 'rocker': rocker, 'jaw': jaw}
    area = {k: part_inertial(v, 1.0, origins[k])[0] for k, v in parts.items()}
    total = sum(area.values())
    material = links[link]['material']
    for k, tris_k in parts.items():
        mass = links[link]['mass'] * area[k] / total
        _, com, inertia = part_inertial(tris_k, mass, origins[k])
        local = tris_k - origins[k]
        if k == 'jaw':
            # Collision pad over the gripping zone only
            shape, shape_xyz = box(local[local.mean(1)[:, 2] >= local[:, :, 2].max() - JAW_PAD])
        else:
            shape, shape_xyz = box(local)
        say_part(say, names[k], material, np.zeros(3), mass, com, inertia, shape, shape_xyz,
                 mesh_collision=False)
        write_stl(mesh_dir / f'{names[k]}.stl', local)
        print(f'   {names[k]:26s} {len(tris_k):6d} triangles, {mass * 1000:.1f} g', file=sys.stderr)

    say(f'  <xacro:passive_joint name="{side}_rocker_joint" parent="{zip_joint["parent"]}" child="{rocker}"'
        f' xyz="{fmt(B - gb)}" axis="{fmt(axis)}" multiplier="{m_rocker:.4f}"/>')
    say(f'  <xacro:passive_joint name="{side}_jaw_joint" parent="{link}" child="{jaw}"'
        f' xyz="{fmt(C - A)}" axis="{fmt(axis)}" multiplier="{m_jaw:.4f}"/>')
    say('')
    return f'{side}_loop_joint', rocker, jaw, D - C


def main():
    zip_path = sys.argv[1]
    mesh_dir = HERE / 'meshes'
    xacro_path = HERE / 'urdf' / 'arm.urdf.xacro'
    for old in mesh_dir.glob('*.stl'):
        old.unlink()   # every STL here is written by this script, so start clean
    block = generate(zip_path, mesh_dir)
    text = xacro_path.read_text()
    begin, end = '<!-- BEGIN generated by scripts/cad_to_home.py -->', '<!-- END generated -->'
    pattern = re.compile(re.escape(begin) + '.*?' + re.escape(end), re.S)
    assert pattern.search(text), f'markers not found in {xacro_path}'
    xacro_path.write_text(pattern.sub(lambda _: f'{begin}\n{block}\n  {end}', text))
    print(f'wrote {xacro_path} and {len(list(mesh_dir.glob("*.stl")))} STLs in {mesh_dir}', file=sys.stderr)


if __name__ == '__main__':
    main()
