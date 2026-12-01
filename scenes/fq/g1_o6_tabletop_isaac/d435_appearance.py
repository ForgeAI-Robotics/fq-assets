"""D435i enclosure/window materials from official product imagery.

Preserves CAD triangles and transforms, including head-specific cutouts. Material
regions use existing disconnected CAD parts in the common housing frame (meters).
The three camera bodies share one palette; optical frames are not modified.
"""
from pathlib import Path
import hashlib
import json

import numpy as np
import trimesh
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt

ROOT = Path(__file__).resolve().parent / 'overrides/d435i_appearance'


def linear_color(hex_color):
    values = [int(hex_color[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    return [v / 12.92 if v <= .04045 else ((v + .055) / 1.055) ** 2.4 for v in values]


def component_material(part, lo, hi):
    """Classify measured CAD component bounds, not projected image pixels."""
    center = (lo + hi) / 2
    if part == '12_0':
        if lo[0] < -.040 and hi[0] > .040 and lo[1] < -.008 and hi[1] > .008 and lo[2] > -.003:
            return 'FrontGlass'
        for x, radius, projector in ((-.0325, .0056, False), (.0175, .0056, False), (-.0115, .0056, True)):
            near = abs(center[0] - x) < .0003 and abs(center[1]) < .0003
            r = max(hi[0] - lo[0], hi[1] - lo[1]) / 2
            if near and r < radius and lo[2] > -.0045:
                if projector:
                    return 'OpticalRing' if r > .005 else 'ProjectorGlass'
                if r > .0048 and lo[2] > -.002:
                    return 'OpticalRing'
                if r < .0036 and hi[2] > -.0025:
                    return 'LensGlass'
        if abs(center[0]) < .005 and lo[1] < -.011 and hi[2] < -.010:
            return 'ConnectorSteel'
        return 'Polymer'
    if part == '12_1':
        # Separate USB-C insert, surrounded by the original silver enclosure.
        if lo[1] > .011 and hi[2] < -.019 and hi[0] - lo[0] < .020:
            return 'Polymer'
        return 'Enclosure'
    return {'01_0': 'ConnectorSteel', '02_0': 'ConnectorSteel',
            '12_2': 'ConnectorSteel', '15_0': 'LensGlass',
            '16_0': 'LensGlass'}.get(part, 'Polymer')


def apply_d435_materials(stage, xml):
    palette = json.loads((ROOT / 'palette.json').read_text())
    materials = {}
    for name, values in palette['materials'].items():
        material = UsdShade.Material.Define(stage, '/World/RobotMaterials/D435' + name)
        shader = UsdShade.Shader.Define(stage, material.GetPath().AppendChild('Shader'))
        shader.CreateIdAttr('UsdPreviewSurface')
        linear = linear_color(values['srgb_hex'])
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*linear))
        for attr in ('metallic', 'roughness', 'clearcoat', 'clearcoatRoughness'):
            if attr in values:
                shader.CreateInput(attr, Sdf.ValueTypeNames.Float).Set(values[attr])
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        values['linear_rgb'] = linear
        materials[name] = material

    cache = UsdGeom.XformCache()
    report = {}
    for view in ('head', 'left', 'right'):
        housing = stage.GetPrimAtPath(f'/World/Robot/pelvis/d435i_{view}_housing')
        inv = cache.GetLocalToWorldTransform(housing).GetInverse()
        body = xml.find(f".//body[@name='d435i_{view}_housing']")
        entries = []
        front_components = 0
        for geom in body.findall('geom'):
            if float(geom.get('rgba', '1 1 1 1').split()[3]) == 0:
                continue  # Preserve the head RGB aperture's existing hidden parts.
            part = geom.get('name').split('_d435i_visual_', 1)[1]
            visual = stage.GetPrimAtPath(housing.GetPath().AppendPath('visuals/' + geom.get('mesh')))
            assert visual, (view, part)
            UsdShade.MaterialBindingAPI(visual).UnbindAllBindings()
            for prim in list(Usd.PrimRange(visual)):
                if prim.IsInstance(): prim.SetInstanceable(False)
            for prim in Usd.PrimRange(visual):
                if not prim.IsA(UsdGeom.Mesh): continue
                mesh = UsdGeom.Mesh(prim)
                raw = np.array(mesh.GetPointsAttr().Get(), dtype=float)
                matrix = np.asarray(cache.GetLocalToWorldTransform(prim) * inv)
                vertices = (np.column_stack((raw, np.ones(len(raw)))) @ matrix)[:, :3]
                assert np.all(np.array(mesh.GetFaceVertexCountsAttr().Get()) == 3)
                faces = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
                tm = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
                tm.merge_vertices()
                groups = {}
                components = (trimesh.graph.connected_components(tm.face_adjacency, nodes=np.arange(len(faces)), min_len=1)
                              if part in ('12_0', '12_1') else [np.arange(len(faces))])
                for ids in components:
                    v = vertices[faces[ids].ravel()]
                    label = component_material(part, v.min(0), v.max(0))
                    groups.setdefault(label, []).extend(ids.tolist())
                    front_components += int(label == 'FrontGlass')
                binding = UsdShade.MaterialBindingAPI.Apply(prim)
                base = max(groups, key=lambda name: len(groups[name]))
                binding.Bind(materials[base], bindingStrength=UsdShade.Tokens.weakerThanDescendants)
                if len(groups) > 1:
                    for label, indices in groups.items():
                        subset = binding.CreateMaterialBindSubset('D435' + label, Vt.IntArray(sorted(indices)), UsdGeom.Tokens.face)
                        UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(materials[label])
                    binding.SetMaterialBindSubsetsFamilyType(UsdGeom.Tokens.partition)
                    valid, reason = UsdGeom.Subset.ValidateFamily(mesh, 'face', 'materialBind')
                    assert valid, (prim.GetPath(), reason)
                resolved, _ = binding.ComputeBoundMaterial()
                assert resolved.GetPath() == materials[base].GetPath()
                entries.append({'mesh': str(prim.GetPath()), 'cad_part': part,
                                'material_faces': {k: len(v) for k, v in groups.items()}})
        assert front_components == 1, (view, front_components)
        assert len(entries) == (18 if view == 'head' else 20), (view, len(entries))
        report[view] = entries
    palette['bindings'] = report
    palette['reference_image_sha256'] = palette['reference_image_sha256']
    return palette
