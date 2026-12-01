"""Bake user USDZ geometry into meter-unit STL in the existing bracket frame."""
from pathlib import Path
import hashlib, json
import numpy as np
import trimesh
from pxr import Usd, UsdGeom, Gf
ROOT = Path(__file__).resolve().parent / 'overrides/wrist_brackets'
manifest = json.loads((ROOT/'manifest.json').read_text())
for side, cfg in manifest.items():
    source = ROOT/cfg['source']
    assert hashlib.sha256(source.read_bytes()).hexdigest() == cfg['sha256']
    stage = Usd.Stage.Open(str(source)); cache = UsdGeom.XformCache()
    vertices, faces = [], []
    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh): continue
        mesh = UsdGeom.Mesh(prim); points = mesh.GetPointsAttr().Get()
        if points is None or len(points) == 0: continue
        matrix = cache.GetLocalToWorldTransform(prim)
        xyz = np.array([matrix.Transform(Gf.Vec3d(*map(float,p))) for p in points]) * UsdGeom.GetStageMetersPerUnit(stage)
        xyz = xyz @ np.array(cfg['rotation']).T + cfg['translation_m']
        indices = list(mesh.GetFaceVertexIndicesAttr().Get()); offset = sum(len(v) for v in vertices); cursor = 0
        for count in mesh.GetFaceVertexCountsAttr().Get():
            for j in range(1,count-1): faces.append([offset+indices[cursor],offset+indices[cursor+j],offset+indices[cursor+j+1]])
            cursor += count
        vertices.append(xyz)
    result = trimesh.Trimesh(vertices=np.concatenate(vertices), faces=faces, process=False)
    result.export(ROOT/cfg['derived_mesh'])
    cfg['derived_sha256'] = hashlib.sha256((ROOT/cfg['derived_mesh']).read_bytes()).hexdigest()
    cfg['triangle_count'] = len(result.faces)
    cfg['bounds_m'] = result.bounds.tolist()
    print(side, len(result.faces), result.extents * 1000)
(ROOT/'manifest.json').write_text(json.dumps(manifest,indent=2))
