"""Photo-based O6 finger materials; authored only on composed visual meshes."""
import numpy as np
import trimesh
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt


def apply_finger_materials(stage):
    materials = {}
    for name, rgb, metal, rough in [('Silver', (196, 204, 199), .55, .32),
                                   ('Graphite', (36, 41, 43), .05, .57)]:
        material = UsdShade.Material.Define(stage, '/World/RobotMaterials/O6Finger' + name)
        shader = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        color = tuple(((v / 255 + .055) / 1.055) ** 2.4 for v in rgb)
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        materials[name] = material
    report = []
    cache = UsdGeom.XformCache()
    names = ['thumb_metacarpals_base2', 'thumb_metacarpals', 'thumb_distal']
    names += [f'{finger}_{part}' for finger in ('index', 'middle', 'ring', 'pinky') for part in ('proximal', 'distal')]
    for side in ('left', 'right'):
        for name in names:
            body = stage.GetPrimAtPath(f'/World/Robot/pelvis/{side}_o6_{name}')
            visual = stage.GetPrimAtPath(str(body.GetPath()) + f'/visuals/o6_{side}_{name}')
            assert visual.IsValid(), name
            # Release the previous stronger parent binding so face materials resolve.
            UsdShade.MaterialBindingAPI(visual).UnbindAllBindings()
            for prim in list(Usd.PrimRange(visual)):
                if prim.IsInstance(): prim.SetInstanceable(False)
            meshes = [p for p in Usd.PrimRange(visual) if p.IsA(UsdGeom.Mesh)]
            assert meshes, name
            for prim in meshes:
                mesh = UsdGeom.Mesh(prim)
                mat = cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(body).GetInverse()
                points = np.array([mat.Transform(Gf.Vec3d(*map(float, p))) for p in mesh.GetPointsAttr().Get()])
                counts = np.array(mesh.GetFaceVertexCountsAttr().Get()); assert np.all(counts == 3)
                faces = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
                centers = points[faces].mean(axis=1)
                dark = np.zeros(len(faces), dtype=bool)
                if name.endswith('_proximal'):
                    # Photo's exposed dark finger roots; source STL has no material regions.
                    dark = centers[:, 2] < .0138
                elif name == 'thumb_metacarpals_base2':
                    dark[:] = True
                elif name == 'thumb_metacarpals':
                    dark = centers[:, 2] < .007
                elif name.endswith('_distal'):
                    # Separate closed pad shells are already disconnected in source STL.
                    tm = trimesh.Trimesh(vertices=points, faces=faces, process=False)
                    tm.merge_vertices()
                    for ids in trimesh.graph.connected_components(tm.face_adjacency, nodes=np.arange(len(faces)), min_len=1):
                        v = points[faces[ids].ravel()]
                        pad = v[:, 2].min() > (.02 if name == 'thumb_distal' else .01)
                        if pad and len(ids) > 100: dark[ids] = True
                binding = UsdShade.MaterialBindingAPI.Apply(prim)
                binding.Bind(materials['Silver'], bindingStrength=UsdShade.Tokens.weakerThanDescendants)
                for label, mask in [('Graphite', dark), ('Silver', ~dark)]:
                    ids = np.flatnonzero(mask).tolist()
                    if not ids: continue
                    subset = binding.CreateMaterialBindSubset(label, Vt.IntArray(ids), UsdGeom.Tokens.face)
                    UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(materials[label])
                binding.SetMaterialBindSubsetsFamilyType(UsdGeom.Tokens.partition)
                report.append({'mesh':str(prim.GetPath()), 'silver_faces':int((~dark).sum()), 'graphite_faces':int(dark.sum())})
    assert len(report) == 22, len(report)
    return report
