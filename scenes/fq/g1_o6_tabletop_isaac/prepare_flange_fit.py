"""Derived visual flange relief at the mating tongue's outer rounded edges.
Preserve hole rings (Z=+/-11 mm), fixing plate and hand-side mounting face.
This is an explicit mesh fit correction, not a manufacturing CAD validation.
"""
from pathlib import Path
import json, hashlib
import numpy as np
import trimesh
ROOT = Path(__file__).resolve().parent
out = ROOT/'overrides/wrist_brackets'
manifest = json.loads((out/'manifest.json').read_text())
for side, cfg in manifest.items():
    source = ROOT/f'assets/fq/robots/g1_o6/meshes/o6_{side}_hand_transfer_flange_two_piece.stl'
    mesh = trimesh.load(source, process=False)
    before = mesh.vertices.copy()
    # Small clearance on the interference band only, smoothly blended toward
    # the unchanged screw holes and back into the plate over 0.5 mm.
    x, z = before[:,0], before[:,2]
    axial_weight = np.clip((.059 - x) / .0005, 0, 1)
    outer_weight = np.clip((np.abs(z) - .020) / .003, 0, 1)
    relief = .00015 * axial_weight * outer_weight
    mesh.vertices[:,2] -= np.sign(z) * relief
    target = out/f'o6_{side}_hand_transfer_flange_fitted.stl'
    mesh.export(target)
    assert np.allclose(mesh.vertices[np.abs(z)<.020], before[np.abs(z)<.020])
    assert np.allclose(mesh.vertices[x>=.059], before[x>=.059])
    cfg['flange_fit'] = {'source':str(source.relative_to(ROOT)),
        'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
        'derived_mesh':target.name,'derived_sha256':hashlib.sha256(target.read_bytes()).hexdigest(),
        'max_relief_mm':float(relief.max()*1000),
        'region':'tongue exterior |Z|>20 mm; tapered back to unchanged plate at X=59 mm',
        'hole_geometry_unchanged':True,'hand_mount_face_unchanged':True,
        'scope':'derived simulation visual mesh clearance; not manufacturing CAD approval'}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2))
