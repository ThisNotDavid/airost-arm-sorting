"""URDF_Inspect - read-only dump of the active Fusion design's structure.

Writes C:\\airost\\fusion_export\\inspect_report.json with the occurrence tree,
every joint (root, nested, as-built), rigid groups and document info.
Usable as a Fusion script (run) or from another script (main(app)).
"""
import adsk.core
import adsk.fusion
import json
import os
import traceback

OUT = r'C:\airost\fusion_export\inspect_report.json'
JOINT_TYPES = ['rigid', 'revolute', 'slider', 'cylindrical', 'pin_slot', 'planar', 'ball']


def _xyz(p):
    if p is None:
        return None
    return [round(p.x, 4), round(p.y, 4), round(p.z, 4)]


def _safe(fn, default=None):
    try:
        return fn()
    except Exception:
        return default


def _occ(occ):
    bb = _safe(lambda: occ.boundingBox)
    return {
        'name': occ.name,
        'path': occ.fullPathName,
        'component': occ.component.name,
        'bodies': occ.bRepBodies.count,
        'body_names': [occ.bRepBodies.item(i).name for i in range(occ.bRepBodies.count)],
        'visible': _safe(lambda: occ.isLightBulbOn),
        'referenced': _safe(lambda: occ.isReferencedComponent),
        'grounded': _safe(lambda: occ.isGrounded),
        'origin_cm': _safe(lambda: _xyz(occ.transform2.translation)),
        'transform': _safe(lambda: list(occ.transform2.asArray())),
        'bbox_cm': [_xyz(bb.minPoint), _xyz(bb.maxPoint)] if bb else None,
        'children': [_occ(c) for c in occ.childOccurrences],
    }


def _geom_origin(g):
    if g is None:
        return None
    jg = adsk.fusion.JointGeometry.cast(g)
    if jg:
        return {'origin': _safe(lambda: _xyz(jg.origin)),
                'z': _safe(lambda: _xyz(jg.primaryAxisVector)),
                'x': _safe(lambda: _xyz(jg.secondaryAxisVector))}
    jo = adsk.fusion.JointOrigin.cast(g)
    if jo:
        return {'joint_origin': jo.name,
                'origin': _safe(lambda: _xyz(jo.geometry.origin)),
                'z': _safe(lambda: _xyz(jo.zAxis))}
    return None


def _motion(m):
    d = {'type': JOINT_TYPES[m.jointType] if m.jointType < len(JOINT_TYPES) else str(m.jointType)}
    rev = adsk.fusion.RevoluteJointMotion.cast(m)
    if rev:
        lim = rev.rotationLimits
        d['axis'] = _safe(lambda: _xyz(rev.rotationAxisVector))
        d['axis_enum'] = _safe(lambda: rev.rotationAxis)
        d['value_rad'] = _safe(lambda: rev.rotationValue)
        d['limits'] = {
            'min_on': lim.isMinimumValueEnabled, 'min': lim.minimumValue,
            'max_on': lim.isMaximumValueEnabled, 'max': lim.maximumValue,
        }
    sl = adsk.fusion.SliderJointMotion.cast(m)
    if sl:
        lim = sl.slideLimits
        d['axis'] = _safe(lambda: _xyz(sl.slideDirectionVector))
        d['value_cm'] = _safe(lambda: sl.slideValue)
        d['limits'] = {
            'min_on': lim.isMinimumValueEnabled, 'min': lim.minimumValue,
            'max_on': lim.isMaximumValueEnabled, 'max': lim.maximumValue,
        }
    return d


def _joint(j, kind, context=None):
    d = {'kind': kind, 'name': j.name, 'context': context}
    d['suppressed'] = _safe(lambda: j.isSuppressed)
    d['health'] = _safe(lambda: j.healthState)
    d['occ1'] = _safe(lambda: j.occurrenceOne.fullPathName if j.occurrenceOne else None)
    d['occ2'] = _safe(lambda: j.occurrenceTwo.fullPathName if j.occurrenceTwo else None)
    d['motion'] = _safe(lambda: _motion(j.jointMotion))
    if kind == 'joint':
        d['geom1'] = _safe(lambda: _geom_origin(j.geometryOrOriginOne))
        d['geom2'] = _safe(lambda: _geom_origin(j.geometryOrOriginTwo))
    else:
        d['geom'] = _safe(lambda: _geom_origin(j.geometry))
    return d


def collect(app):
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        return {'error': 'no active Fusion design',
                'documents': [d.name for d in app.documents]}
    root = design.rootComponent
    rep = {
        'active_document': app.activeDocument.name,
        'documents': [d.name for d in app.documents],
        'root_name': root.name,
        'design_type': 'parametric' if design.designType == adsk.fusion.DesignTypes.ParametricDesignType else 'direct',
        'length_unit': design.unitsManager.defaultLengthUnits,
        'root_bodies': [root.bRepBodies.item(i).name for i in range(root.bRepBodies.count)],
        'occurrences': [_occ(o) for o in root.occurrences],
        'joints': [], 'rigid_groups': [], 'joint_origins': [],
    }
    for j in root.joints:
        rep['joints'].append(_joint(j, 'joint'))
    for j in root.asBuiltJoints:
        rep['joints'].append(_joint(j, 'as_built'))
    for g in root.rigidGroups:
        rep['rigid_groups'].append({'name': g.name, 'context': None,
                                    'occs': [o.fullPathName for o in g.occurrences]})
    for jo in root.jointOrigins:
        rep['joint_origins'].append({'name': jo.name, 'context': None,
                                     'origin': _safe(lambda: _xyz(jo.geometry.origin))})
    for occ in root.allOccurrences:
        comp = occ.component
        ctx = occ.fullPathName
        for j in comp.joints:
            p = _safe(lambda: j.createForAssemblyContext(occ))
            rep['joints'].append(_joint(p or j, 'joint', ctx))
        for j in comp.asBuiltJoints:
            p = _safe(lambda: j.createForAssemblyContext(occ))
            rep['joints'].append(_joint(p or j, 'as_built', ctx))
        for g in comp.rigidGroups:
            p = _safe(lambda: g.createForAssemblyContext(occ)) or g
            rep['rigid_groups'].append({'name': g.name, 'context': ctx,
                                        'occs': _safe(lambda: [o.fullPathName for o in p.occurrences], [])})
    return rep


def main(app):
    rep = collect(app)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(rep, f, indent=1)
    n_occ = len(rep.get('occurrences', []))
    n_j = len(rep.get('joints', []))
    msg = 'doc={} root={} top-level occurrences={} joints={} -> {}'.format(
        rep.get('active_document'), rep.get('root_name'), n_occ, n_j, OUT)
    print(msg)
    return msg


def run(context):
    app = adsk.core.Application.get()
    try:
        app.userInterface.messageBox('URDF_Inspect: ' + main(app))
    except Exception:
        app.userInterface.messageBox('URDF_Inspect failed:\n' + traceback.format_exc())
