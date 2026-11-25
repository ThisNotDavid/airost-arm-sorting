#!/usr/bin/env python3
"""Build the robotic_arm_description ROS 2 package from the Fusion exports.

Inputs
  C:/airost/fusion_export/inspect_report.json       URDF_Inspect (joints)
  C:/airost/fusion_export/parts/parts.json + *.stl  URDF_Export_Parts (meshes, mass props)
  C:/airost/fusion_scripts/link_map.json            link grouping + joint spec
Output
  C:/airost/ros2_ws/src/robotic_arm_description/    (ament_python package, Jazzy + Gazebo Harmonic)

Run:  python -I build_ros2_package.py
"""
import json
import math
import os
import re
import shutil
import struct
import sys
from collections import defaultdict

import numpy as np
from scipy.spatial import ConvexHull

ROOT = r'C:\airost'
INSPECT = os.path.join(ROOT, 'fusion_export', 'inspect_report.json')
PARTS_DIR = os.path.join(ROOT, 'fusion_export', 'parts')
LINK_MAP = os.path.join(ROOT, 'fusion_scripts', 'link_map.json')
EXPORTER_PKG = os.path.join(ROOT, 'fusion360-urdf-ros2-main', 'fusion360-urdf-ros2-main',
                            'Fusion_URDF_Exporter_ROS2', 'package')
WS_SRC = os.path.join(ROOT, 'ros2_ws', 'src')
MARKER = '.generated_by_build_ros2_package'

STL_DT = np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])


# ----------------------------------------------------------------------------- STL io
def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack_from('<I', data, 80)[0]
        if 84 + n * 50 == len(data):
            tri = np.frombuffer(data, dtype=STL_DT, count=n, offset=84)
            return tri['v'].astype(np.float64)
    txt = data.decode('ascii', 'ignore')
    vs = re.findall(r'vertex\s+(\S+)\s+(\S+)\s+(\S+)', txt)
    return np.array(vs, dtype=float).reshape(-1, 3, 3)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float64)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    ln[ln == 0] = 1.0
    arr = np.zeros(len(tris), dtype=STL_DT)
    arr['n'] = nrm / ln
    arr['v'] = tris
    with open(path, 'wb') as f:
        f.write(b'robotic_arm_description'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(arr.tobytes())


def decimate(tris, cell):
    """Vertex-clustering simplification: snap vertices to a grid of `cell`
    (same units as tris), drop collapsed and duplicate triangles."""
    v = tris.reshape(-1, 3)
    key = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    rep = np.zeros((inv.max() + 1, 3))
    np.add.at(rep, inv, v)
    rep /= np.bincount(inv)[:, None]
    f = inv.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    _, idx = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
    return rep[f[np.sort(idx)]]


def convex_hull_tris(points):
    pts = np.unique(np.round(points, 6), axis=0)
    hull = ConvexHull(pts)
    tris = pts[hull.simplices]
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    flip = np.einsum('ij,ij->i', nrm, hull.equations[:, :3]) < 0
    tris[flip] = tris[flip][:, ::-1]
    return tris


# ----------------------------------------------------------------------------- helpers
def fmt(v, nd=6):
    out = []
    for x in np.atleast_1d(v):
        x = round(float(x), nd)
        out.append('0' if x == 0 else repr(x))
    return ' '.join(out)


def tensor(six):
    xx, yy, zz, xy, yz, xz = six
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], dtype=float)


def parallel(m, d):
    d = np.asarray(d, float)
    return m * (d.dot(d) * np.eye(3) - np.outer(d, d))


def top(path):
    return path.split('+')[0] if path else None


def die(msg):
    print('ERROR: ' + msg)
    sys.exit(1)


# ----------------------------------------------------------------------------- grouping
def group_parts(link_map, report, part_names):
    owner = {}
    for link, seeds in link_map['links'].items():
        for s in seeds:
            if s not in part_names:
                die('seed %r for %s is not a top-level part' % (s, link))
            if s in owner:
                die('seed %r listed in %s and %s' % (s, owner[s], link))
            owner[s] = link
    adj = defaultdict(set)
    for j in report['joints']:
        mot = j.get('motion') or {}
        if mot.get('type') != 'rigid' or j.get('suppressed'):
            continue
        a, b = top(j['occ1']), top(j['occ2'])
        if a and b and a != b:
            adj[a].add(b)
            adj[b].add(a)
    frontier = list(owner)
    while frontier:
        nxt = []
        for p in frontier:
            for q in sorted(adj[p]):
                if q not in owner:
                    owner[q] = owner[p]
                    nxt.append(q)
                elif owner[q] != owner[p]:
                    die('rigid joint between %s (%s) and %s (%s)' % (p, owner[p], q, owner[q]))
        frontier = nxt
    missing = [p for p in part_names if p not in owner]
    if missing:
        die('parts not assigned to any link (add them to link_map.json):\n  ' + '\n  '.join(missing))
    return owner


# ----------------------------------------------------------------------------- main
def main():
    with open(LINK_MAP, encoding='utf-8') as f:
        lm = json.load(f)
    with open(INSPECT, encoding='utf-8') as f:
        report = json.load(f)
    with open(os.path.join(PARTS_DIR, 'parts.json'), encoding='utf-8') as f:
        parts_info = json.load(f)

    robot = lm['robot_name']
    pkg = lm['package_name']
    parts = {p['name']: p for p in parts_info['parts']}
    bad = [n for n, p in parts.items() if 'stl_error' in p or 'props_error' in p]
    if bad:
        die('Fusion export errors for: ' + ', '.join(bad))

    owner = group_parts(lm, report, list(parts))
    link_names = list(lm['links'])

    # --- meshes: Fusion writes each occurrence's STL in its component's local
    # coordinates (mm); place them with the occurrence transform (cm) from URDF_Inspect.
    xforms = {}
    for o in report['occurrences']:
        if not o.get('transform'):
            die('inspect_report.json has no occurrence transforms; re-run URDF_Inspect in Fusion')
        xforms[o['name']] = np.array(o['transform'], float).reshape(4, 4)
    meshes, offsets = {}, []
    ratio = 10.0  # STL mm per cm
    for n, p in parts.items():
        M = xforms[n]
        v = read_stl(os.path.join(PARTS_DIR, p['stl'])).reshape(-1, 3) / ratio
        v = v @ M[:3, :3].T + M[:3, 3]
        meshes[n] = v.reshape(-1, 3, 3)
        if len(v):
            # Fusion bounding boxes are loose for rotated parts, so compare the
            # mesh volume centroid with Fusion's centre of mass instead.
            t3 = meshes[n]
            vol = np.einsum('ij,ij->i', t3[:, 0], np.cross(t3[:, 1], t3[:, 2])) / 6.0
            cen = (t3.sum(1) / 4.0 * vol[:, None]).sum(0) / vol.sum()
            offsets.append((float(np.linalg.norm(cen - np.array(p['com_cm']))), n))
    worst = max(offsets)
    print('max mesh centroid vs Fusion centre of mass: %.3f cm (%s)' % worst)
    if worst[0] > 0.5:
        die('STL coordinates do not match the Fusion assembly positions')
    to_m = 0.01  # meshes are now in cm, world (assembly) coordinates

    # --- joints from Fusion
    fj = {j['name']: j for j in report['joints'] if j['kind'] == 'joint' and j['context'] is None}
    jdata = {}
    for js in lm['joints']:
        src = fj.get(js['fusion'])
        if not src:
            die('Fusion joint %r not found' % js['fusion'])
        if src['motion']['type'] != 'revolute':
            die('%s is not revolute' % js['fusion'])
        c1, c2 = owner[top(src['occ1'])], owner[top(src['occ2'])]
        if (c1, c2) != (js['child'], js['parent']):
            die('%s connects %s->%s, link_map says %s->%s' % (js['fusion'], c2, c1, js['parent'], js['child']))
        g = src.get('geom1') or src.get('geom2')
        jdata[js['name']] = {'origin': np.array(g['origin']) / 100.0,
                             'axis': np.array(src['motion']['axis'], float)}

    # --- frame: Y-up -> Z-up, waist axis at x=y=0, base bottom at z=0, arm toward +X
    fr = lm['frame']
    R = {'y': np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float),
         'z': np.eye(3)}[fr['up_axis']]
    pw = R @ jdata[fr['waist_joint']]['origin']
    pf = R @ jdata[fr['face_x_toward_joint']]['origin']
    d = pf - pw
    psi = -math.atan2(d[1], d[0])
    Rz = np.array([[math.cos(psi), -math.sin(psi), 0], [math.sin(psi), math.cos(psi), 0], [0, 0, 1]])
    Q = Rz @ R
    base_v = np.concatenate([meshes[n].reshape(-1, 3) * to_m for n in parts if owner[n] == 'base_link'])
    zmin = (base_v @ Q.T)[:, 2].min()
    pw_q = Q @ jdata[fr['waist_joint']]['origin']
    t = np.array([-pw_q[0], -pw_q[1], -zmin])

    def X(p):
        return np.asarray(p) @ Q.T + t

    # --- link frames
    link_origin = {'base_link': np.zeros(3)}
    for js in lm['joints']:
        link_origin[js['child']] = X(jdata[js['name']]['origin'])
    for ln in link_names:
        if ln not in link_origin:
            die('link %s has no parent joint' % ln)

    # --- inertia convention check (Fusion products of inertia sign)
    def part_inertia_c(p, sign):
        six = np.array(p['inertia_world_kgcm2'], float) / 1e4
        six[3:] *= sign
        c = np.array(p['com_cm']) / 100.0
        return tensor(six) - parallel(p['mass_kg'], c)
    sign = None
    for s in (1.0, -1.0):
        if all(np.linalg.eigvalsh(part_inertia_c(p, s)).min() > -1e-9 for p in parts.values() if p['mass_kg'] > 0):
            sign = s
            break
    if sign is None:
        die('could not make part inertias positive definite')
    print('inertia product sign convention: %+d' % sign)

    # --- mass overrides (regex on part name)
    mass_over = lm.get('mass_override_kg', {})
    dens_over = lm.get('density_override_g_cm3', {})

    def part_mass(n, p):
        for rx, m in mass_over.items():
            if rx == "comment":
                continue
            if re.search(rx, n):
                return float(m)
        for rx, rho in dens_over.items():
            if rx == "comment":
                continue
            if re.search(rx, n):
                return float(rho) * p['volume_cm3'] / 1000.0
        return p['mass_kg']

    # --- per link: meshes + inertial
    out = os.path.join(WS_SRC, pkg)
    if os.path.exists(out):
        if not os.path.exists(os.path.join(out, MARKER)):
            die('%s exists and was not generated by this script; move it away first' % out)
        shutil.rmtree(out)
    for sub in ('urdf', 'meshes', 'launch', 'config', 'resource', 'test', pkg):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    open(os.path.join(out, MARKER), 'w').close()

    links = {}
    for ln in link_names:
        members = [n for n in parts if owner[n] == ln]
        o = link_origin[ln]
        tris = np.concatenate([meshes[n] * to_m for n in members])
        tris = X(tris.reshape(-1, 3)).reshape(-1, 3, 3) - o
        cell = lm.get('visual_mesh_cell_mm', 0.6) / 1000.0
        vis = decimate(tris, cell) if cell > 0 else tris
        write_stl(os.path.join(out, 'meshes', ln + '.stl'), vis)
        write_stl(os.path.join(out, 'meshes', ln + '_collision.stl'), convex_hull_tris(tris.reshape(-1, 3)))

        ms, cs, Ics = [], [], []
        for n in members:
            p = parts[n]
            m0, m = p['mass_kg'], part_mass(n, p)
            k = m / m0 if m0 > 0 else 0.0
            ms.append(m)
            cs.append(X(np.array(p['com_cm']) / 100.0))
            Ics.append(Q @ (part_inertia_c(p, sign) * k) @ Q.T)
        M = sum(ms)
        com = sum(m * c for m, c in zip(ms, cs)) / M
        I = sum(Ic + parallel(m, c - com) for m, c, Ic in zip(ms, cs, Ics))
        ev = np.linalg.eigvalsh(I)
        if ev.min() < 1e-8:
            I = I + np.eye(3) * (1e-8 - min(ev.min(), 0))
        links[ln] = {'mass': M, 'com': com - o, 'inertia': I, 'parts': members,
                     'triangles': int(len(vis)), 'triangles_full': int(len(tris))}

    # --- report
    print('\n%-18s %8s %6s  %s' % ('link', 'mass kg', 'parts', 'members'))
    for ln, L in links.items():
        print('%-18s %8.4f %6d  %s' % (ln, L['mass'], len(L['parts']),
                                        ', '.join(sorted(L['parts']))[:150]))
    print('total mass: %.3f kg' % sum(L['mass'] for L in links.values()))

    joints = []
    for js in lm['joints']:
        axis = Q @ jdata[js['name']]['axis']
        axis = axis / np.linalg.norm(axis)
        axis[np.abs(axis) < 1e-6] = 0.0
        joints.append(dict(js, xyz=link_origin[js['child']] - link_origin[js['parent']], axis=axis))

    write_package(out, pkg, robot, lm, links, joints)

    summary = {
        'links': {ln: {'mass': L['mass'], 'com': list(L['com']), 'parts': L['parts'],
                       'origin_world': list(link_origin[ln]), 'triangles': L['triangles']}
                  for ln, L in links.items()},
        'joints': [{'name': j['name'], 'parent': j['parent'], 'child': j['child'],
                    'xyz': list(j['xyz']), 'axis': list(j['axis']),
                    'lower': j['lower'], 'upper': j['upper']} for j in joints],
        'frame_Q': Q.tolist(), 'frame_t': list(t),
    }
    with open(os.path.join(ROOT, 'fusion_export', 'build_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summary, f, indent=1)
    print('\nwrote package: ' + out)


# ----------------------------------------------------------------------------- package files
COLORS = {
    'dark_grey': '0.25 0.25 0.25 1.0',
    'blue': '0.12 0.35 0.75 1.0',
    'white': '0.92 0.92 0.92 1.0',
    'black': '0.08 0.08 0.08 1.0',
}
LINK_COLOR = {'base_link': 'dark_grey', 'waist_link': 'blue', 'upper_arm_link': 'white',
              'forearm_link': 'blue', 'wrist_link': 'white', 'gripper_base_link': 'blue',
              'finger_left_link': 'black', 'finger_right_link': 'black'}


def write_package(out, pkg, robot, lm, links, joints):
    find = '$(find %s)' % pkg

    # ---------------- main xacro
    x = ['<?xml version="1.0"?>',
         '<!-- Generated by fusion_scripts/build_ros2_package.py from robotic_arm.f3d -->',
         '<robot name="%s" xmlns:xacro="http://www.ros.org/wiki/xacro">' % robot, '',
         '  <xacro:include filename="%s/urdf/materials.xacro"/>' % find,
         '  <xacro:include filename="%s/urdf/%s.ros2control"/>' % (find, robot),
         '  <xacro:include filename="%s/urdf/%s.gazebo"/>' % (find, robot), '',
         '  <!-- Fix the arm to the ground -->',
         '  <link name="world"/>',
         '  <joint name="world_joint" type="fixed">',
         '    <parent link="world"/>', '    <child link="base_link"/>',
         '    <origin xyz="0 0 0" rpy="0 0 0"/>', '  </joint>', '']
    for ln, L in links.items():
        I = L['inertia']
        mesh = 'file://%s/meshes/%s' % (find, ln)
        x += ['  <link name="%s">' % ln,
              '    <inertial>',
              '      <origin xyz="%s" rpy="0 0 0"/>' % fmt(L['com']),
              '      <mass value="%s"/>' % fmt(L['mass']),
              '      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>'
              % tuple(fmt(v, 9) for v in (I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2])),
              '    </inertial>',
              '    <visual>',
              '      <origin xyz="0 0 0" rpy="0 0 0"/>',
              '      <geometry><mesh filename="%s.stl"/></geometry>' % mesh,
              '      <material name="%s"/>' % LINK_COLOR.get(ln, 'white'),
              '    </visual>',
              '    <collision>',
              '      <origin xyz="0 0 0" rpy="0 0 0"/>',
              '      <geometry><mesh filename="%s_collision.stl"/></geometry>' % mesh,
              '    </collision>',
              '  </link>', '']
    for j in joints:
        x += ['  <joint name="%s" type="revolute">' % j['name'],
              '    <origin xyz="%s" rpy="0 0 0"/>' % fmt(j['xyz']),
              '    <parent link="%s"/>' % j['parent'],
              '    <child link="%s"/>' % j['child'],
              '    <axis xyz="%s"/>' % fmt(j['axis']),
              '    <limit lower="%s" upper="%s" effort="%s" velocity="%s"/>'
              % (j['lower'], j['upper'], j['effort'], j['velocity']),
              '    <dynamics damping="0.05" friction="0.0"/>',
              '  </joint>', '']
    x += ['</robot>', '']
    write(out, 'urdf/%s.xacro' % robot, '\n'.join(x))

    # ---------------- materials
    m = ['<?xml version="1.0"?>', '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    for name, rgba in COLORS.items():
        m += ['  <material name="%s"><color rgba="%s"/></material>' % (name, rgba)]
    m += ['</robot>', '']
    write(out, 'urdf/materials.xacro', '\n'.join(m))

    # ---------------- ros2_control (Gazebo Harmonic)
    lim = {j['name']: j for j in joints}
    r = ['<?xml version="1.0"?>', '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
         '  <ros2_control name="GazeboSimSystem" type="system">',
         '    <hardware>', '      <plugin>gz_ros2_control/GazeboSimSystem</plugin>', '    </hardware>']
    for jn in lm['arm_joints'] + lm['gripper_joints']:
        j = lim[jn]
        r += ['    <joint name="%s">' % jn,
              '      <command_interface name="position">',
              '        <param name="min">%s</param>' % j['lower'],
              '        <param name="max">%s</param>' % j['upper'],
              '      </command_interface>',
              '      <state_interface name="position">',
              '        <param name="initial_value">0.0</param>',
              '      </state_interface>',
              '      <state_interface name="velocity"/>',
              '    </joint>']
    r += ['  </ros2_control>', '</robot>', '']
    write(out, 'urdf/%s.ros2control' % robot, '\n'.join(r))

    # ---------------- gazebo
    g = ['<?xml version="1.0"?>', '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">', '',
         '  <gazebo>',
         '    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">',
         '      <parameters>%s/config/controllers.yaml</parameters>' % find,
         '    </plugin>',
         '  </gazebo>', '']
    for ln in links:
        g += ['  <gazebo reference="%s">' % ln,
              '    <self_collide>false</self_collide>',
              '    <mu1>%s</mu1>' % ('1.0' if 'finger' in ln else '0.2'),
              '    <mu2>%s</mu2>' % ('1.0' if 'finger' in ln else '0.2'),
              '  </gazebo>']
    g += ['', '</robot>', '']
    write(out, 'urdf/%s.gazebo' % robot, '\n'.join(g))

    # ---------------- controllers
    def ylist(v):
        return '[' + ', '.join(v) + ']'
    c = ['controller_manager:',
         '  ros__parameters:',
         '    update_rate: 100',
         '    use_sim_time: true',
         '',
         '    joint_state_broadcaster:',
         '      type: joint_state_broadcaster/JointStateBroadcaster',
         '',
         '    arm_controller:',
         '      type: joint_trajectory_controller/JointTrajectoryController',
         '',
         '    gripper_controller:',
         '      type: joint_trajectory_controller/JointTrajectoryController',
         '']
    for name, js in (('arm_controller', lm['arm_joints']), ('gripper_controller', lm['gripper_joints'])):
        c += ['%s:' % name,
              '  ros__parameters:',
              '    joints: %s' % ylist(js),
              '    command_interfaces: [position]',
              '    state_interfaces: [position, velocity]',
              '    allow_partial_joints_goal: true',
              '']
    write(out, 'config/controllers.yaml', '\n'.join(c))

    write(out, 'config/ros_gz_bridge_gazebo.yaml', '\n'.join([
        '- ros_topic_name: "/clock"',
        '  gz_topic_name: "/clock"',
        '  ros_type_name: "rosgraph_msgs/msg/Clock"',
        '  gz_type_name: "gz.msgs.Clock"',
        '  direction: GZ_TO_ROS', '']))

    for rv in ('display.rviz', 'gazebo.rviz'):
        txt = open(os.path.join(EXPORTER_PKG, 'config', rv), encoding='utf-8').read()
        write(out, 'config/' + rv, txt.replace('Fixed Frame: base_link', 'Fixed Frame: world'))

    # ---------------- launch
    write(out, 'launch/display.launch.py', DISPLAY_LAUNCH.replace('@PKG@', pkg).replace('@ROBOT@', robot))
    write(out, 'launch/gazebo.launch.py', GAZEBO_LAUNCH.replace('@PKG@', pkg).replace('@ROBOT@', robot))

    # ---------------- python package boilerplate (from the exporter's skeleton)
    setup = open(os.path.join(EXPORTER_PKG, 'setup.py'), encoding='utf-8').read()
    setup = setup.replace("package_name = 'fusion2urdf_ros2'", "package_name = '%s'" % pkg)
    setup = setup.replace("maintainer='author'", "maintainer='TODO'")
    setup = setup.replace("description='The ' + package_name + ' package'",
                          "description='URDF, meshes and Gazebo Harmonic launch for robotic_arm'")
    write(out, 'setup.py', setup)
    write(out, 'setup.cfg', '[develop]\nscript_dir=$base/lib/%s\n[install]\ninstall_scripts=$base/lib/%s\n' % (pkg, pkg))
    write(out, 'package.xml', PACKAGE_XML.replace('@PKG@', pkg))
    write(out, 'resource/' + pkg, '')
    write(out, pkg + '/__init__.py', '')
    for tf in os.listdir(os.path.join(EXPORTER_PKG, 'test')):
        shutil.copy(os.path.join(EXPORTER_PKG, 'test', tf), os.path.join(out, 'test', tf))
    write(out, 'README.md', README.replace('@PKG@', pkg).replace('@ROBOT@', robot)
          .replace('@ARM@', ', '.join(lm['arm_joints'])).replace('@GRIP@', ', '.join(lm['gripper_joints'])))


def write(out, rel, text):
    with open(os.path.join(out, rel), 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)


PACKAGE_XML = """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>@PKG@</name>
  <version>0.1.0</version>
  <description>URDF, meshes, RViz and Gazebo Harmonic (ros2_control) launch for the robotic_arm, generated from robotic_arm.f3d</description>
  <maintainer email="todo@todo.com">TODO</maintainer>
  <license>TODO</license>

  <exec_depend>xacro</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>gz_ros2_control</exec_depend>
  <exec_depend>controller_manager</exec_depend>
  <exec_depend>joint_state_broadcaster</exec_depend>
  <exec_depend>joint_trajectory_controller</exec_depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
"""

DISPLAY_LAUNCH = '''import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('@PKG@')
    robot_urdf = xacro.process_file(os.path.join(share_dir, 'urdf', '@ROBOT@.xacro')).toxml()
    rviz_config_file = os.path.join(share_dir, 'config', 'display.rviz')

    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='True'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_urdf}]),
        Node(condition=UnlessCondition(gui), package='joint_state_publisher',
             executable='joint_state_publisher'),
        Node(condition=IfCondition(gui), package='joint_state_publisher_gui',
             executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config_file],
             output='screen'),
    ])
'''

GAZEBO_LAUNCH = '''import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('@PKG@')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    robot_description = xacro.process_file(
        os.path.join(pkg_share, 'urdf', '@ROBOT@.xacro')).toxml()
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge_gazebo.yaml')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r -v 3 empty.sdf'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', '/robot_description', '-name', '@ROBOT@',
                   '-allow_renaming', 'false', '-x', '0', '-y', '0', '-z', '0'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_config}])

    joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster'], output='screen')
    arm_controller = Node(
        package='controller_manager', executable='spawner',
        arguments=['arm_controller'], output='screen')
    gripper_controller = Node(
        package='controller_manager', executable='spawner',
        arguments=['gripper_controller'], output='screen')

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn, on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[arm_controller, gripper_controller])),
    ])
'''

README = r'''# @PKG@

ROS 2 description package for the robotic arm, generated from `robotic_arm.f3d`
(Fusion 360) by `C:\airost\fusion_scripts\build_ros2_package.py`.

Target: **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**.

## Robot

| Joint | Moves | Servo |
|---|---|---|
| `waist_joint` | base turntable | MG996R |
| `shoulder_joint` | upper arm | MG996R |
| `elbow_joint` | forearm | MG996R |
| `wrist_pitch_joint` | wrist | micro 9g |
| `wrist_roll_joint` | gripper base | SG90 |
| `finger_left_joint`, `finger_right_joint` | gripper fingers (geared) | SG90 |

Notes:
- The arm is fixed to the ground with a `world` link.
- The gripper's 4-bar linkage is simplified: each finger (gear + bar + jaw) is
  one rigid link turning about its gear axis. Command both finger joints with
  the same value: `-0.12` = jaws closed, `0.6` = about 52 mm open.
- Arm joint limits are +-90 deg around the pose the CAD model was saved in.
  Adjust them in `urdf/@ROBOT@.xacro` and `urdf/@ROBOT@.ros2control`.
- Masses: printed parts as PLA (1.24 g/cm3), servos/Arduino at catalogue
  weights, screws steel; total about 0.86 kg.

## Install (Ubuntu 24.04)

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager
```

## Build

```bash
mkdir -p ~/ros2_ws/src
cp -r @PKG@ ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## RViz (joint sliders)

```bash
ros2 launch @PKG@ display.launch.py
```

## Gazebo Harmonic simulation

```bash
ros2 launch @PKG@ gazebo.launch.py
```

In a second terminal (after `source ~/ros2_ws/install/setup.bash`):

```bash
ros2 control list_controllers
```

Move the arm (@ARM@):

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint], \
  points: [{positions: [0.6, -0.4, 0.5, 0.3, 0.0], time_from_start: {sec: 2}}]}}"
```

Open / close the gripper (@GRIP@):

```bash
# open
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [finger_left_joint, finger_right_joint], \
  points: [{positions: [0.5, 0.5], time_from_start: {sec: 1}}]}}"
# close
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [finger_left_joint, finger_right_joint], \
  points: [{positions: [-0.1, -0.1], time_from_start: {sec: 1}}]}}"
```

## Regenerating

This package is generated. Change the inputs and re-run rather than editing by hand:

- `C:\airost\fusion_scripts\link_map.json`: link grouping, joint names/limits, mass overrides
- `python C:\airost\fusion_scripts\build_ros2_package.py`
- `python C:\airost\fusion_scripts\verify_package.py` (offline checks + render)
'''


if __name__ == '__main__':
    main()
