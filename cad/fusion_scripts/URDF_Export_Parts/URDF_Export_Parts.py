"""URDF_Export_Parts - export every top-level part of the active design.

Read-only on the design (nothing is moved, renamed or saved). For each
top-level occurrence it writes:
  C:\\airost\\fusion_export\\parts\\NNN.stl   (binary STL, assembly/world coords)
and one C:\\airost\\fusion_export\\parts\\parts.json with mass, centre of mass
and inertia about the world origin for each part.

The parts are then grouped into URDF links outside Fusion by
C:\\airost\\fusion_scripts\\build_ros2_package.py.
"""
import adsk.core
import adsk.fusion
import json
import os
import traceback

OUT_DIR = r'C:\airost\fusion_export\parts'


def _materials(occ, acc):
    for i in range(occ.bRepBodies.count):
        b = occ.bRepBodies.item(i)
        try:
            acc.add(b.material.name)
        except Exception:
            pass
    for c in occ.childOccurrences:
        _materials(c, acc)
    return acc


def main(app):
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        raise RuntimeError('No active Fusion design')
    os.makedirs(OUT_DIR, exist_ok=True)
    exp = design.exportManager
    parts = []
    root = design.rootComponent
    for i, occ in enumerate(root.occurrences):
        rec = {'index': i, 'name': occ.name, 'path': occ.fullPathName,
               'component': occ.component.name}
        try:
            p = occ.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
            _, xx, yy, zz, xy, yz, xz = p.getXYZMomentsOfInertia()
            rec.update({
                'mass_kg': p.mass,
                'volume_cm3': p.volume,
                'com_cm': list(p.centerOfMass.asArray()),
                'inertia_world_kgcm2': [xx, yy, zz, xy, yz, xz],
                'materials': sorted(_materials(occ, set())),
            })
        except Exception:
            rec['props_error'] = traceback.format_exc()
        try:
            bb = occ.boundingBox
            rec['bbox_cm'] = [list(bb.minPoint.asArray()), list(bb.maxPoint.asArray())]
        except Exception:
            pass
        stl = os.path.join(OUT_DIR, '%03d.stl' % i)
        try:
            opts = exp.createSTLExportOptions(occ, stl)
            opts.sendToPrintUtility = False
            opts.isBinaryFormat = True
            opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
            exp.execute(opts)
            rec['stl'] = os.path.basename(stl)
        except Exception:
            rec['stl_error'] = traceback.format_exc()
        parts.append(rec)
        adsk.doEvents()
    info = {
        'document': app.activeDocument.name,
        'length_unit': design.unitsManager.defaultLengthUnits,
        'parts': parts,
    }
    with open(os.path.join(OUT_DIR, 'parts.json'), 'w', encoding='utf-8') as f:
        json.dump(info, f, indent=1)
    n_err = sum(1 for p in parts if 'stl_error' in p or 'props_error' in p)
    return 'exported {} parts ({} with errors) to {}'.format(len(parts), n_err, OUT_DIR)


def run(context):
    app = adsk.core.Application.get()
    try:
        app.userInterface.messageBox('URDF_Export_Parts: ' + main(app))
    except Exception:
        app.userInterface.messageBox('URDF_Export_Parts failed:\n' + traceback.format_exc())
