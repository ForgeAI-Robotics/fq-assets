"""Measure the two identified datum planes in the composed USD, in wrist axes.
A: silver wrist distal annular end face (source X=41.5 mm).
B: tracked bracket shoulder (old source X=42 mm, area ~702 mm²); after
orientation correction this is no longer the old wrist-facing datum.
Report signed B-A and absolute axial plane distance, not collision clearance.
"""
from pathlib import Path
import json
import numpy as np
from pxr import Usd, UsdGeom, Gf
ROOT = Path(__file__).resolve().parent
stage = Usd.Stage.Open(str(ROOT / 'generated/g1_o6_white_table_basket.usda'))
cache = UsdGeom.XformCache()
results = {}
for side in ('left', 'right'):
    wrist = stage.GetPrimAtPath(f'/World/Robot/pelvis/{side}_wrist_yaw_link')
    inv = cache.GetLocalToWorldTransform(wrist).GetInverse()
    selected = {}
    for name, token, area_target in [('A', f'{side}_wrist_yaw_link', 1190),
                                     ('B', f'o6_{side}_camera_bracket_two_piece', 702.41)]:
        meshes = [p for p in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies())
                  if p.IsA(UsdGeom.Mesh) and p.GetName() == token and '/visuals/' in str(p.GetPath())]
        assert len(meshes) == 1
        prim = meshes[0]; mesh = UsdGeom.Mesh(prim)
        mat = cache.GetLocalToWorldTransform(prim) * inv
        points = np.array([mat.Transform(Gf.Vec3d(*map(float, v))) for v in mesh.GetPointsAttr().Get()]) * 1000
        counts = np.array(mesh.GetFaceVertexCountsAttr().Get()); assert np.all(counts == 3)
        triangles = points[np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
        areas = np.linalg.norm(np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0]),axis=1)/2
        flat = np.ptp(triangles[:,:,0],axis=1) < .001
        xs = triangles[:,:,0].mean(axis=1)
        groups = []
        for x in np.unique(np.round(xs[flat], 2)):
            mask = flat & (np.round(xs,2) == x)
            groups.append((abs(float(areas[mask].sum()) - area_target), mask))
        _, mask = min(groups, key=lambda g:g[0])
        area = float(areas[mask].sum()); assert abs(area-area_target)<2, (side,name,area)
        selected[name] = {'mesh':str(prim.GetPath()), 'x_mm':float(np.average(xs[mask],weights=areas[mask])),
                          'area_mm2':area, 'triangle_count':int(mask.sum())}
    signed = selected['B']['x_mm'] - selected['A']['x_mm']
    results[side] = {**selected, 'signed_B_minus_A_mm':signed, 'axial_plane_distance_mm':abs(signed),
                     'target_minus_measured_mm': 3.29999544-signed}
report = {'datum_definition':__doc__, 'sides':results}
(ROOT/'generated/wrist_mount_measurement.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))

import sys
if '--check' in sys.argv:
    assert all(abs(v['signed_B_minus_A_mm'] - 3.29999544) < .001 for v in results.values()), results
    path = ROOT / 'generated/import_report.json'
    imported = json.loads(path.read_text())
    imported['wrist_mount_gap_validated'] = True
    imported['wrist_mount_validation_scope'] = 'signed axial datum plane distance only; not collision clearance'
    path.write_text(json.dumps(imported, indent=2))
