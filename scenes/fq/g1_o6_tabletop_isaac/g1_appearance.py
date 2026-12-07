"""Official-image-based G1 appearance, confined to existing body visual meshes.

The official URDF supplies link identities, not calibrated paint colors. The
palette is an explicit visual fit. Motor covers use disconnected source mesh
components; the forearm cuff uses the existing machined shoulder at x=71 mm.
"""
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt

ROOT = Path(__file__).resolve().parent / 'overrides/g1_appearance'


def linear_color(hex_color):
    rgb = [int(hex_color[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    return [v / 12.92 if v <= .04045 else ((v + .055) / 1.055) ** 2.4 for v in rgb]


def apply_g1_materials(stage):
    palette = json.loads((ROOT / 'palette.json').read_text())
    materials = {}
    for name, values in palette['materials'].items():
        material = UsdShade.Material.Define(stage, '/World/RobotMaterials/G1' + name)
        shader = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        linear = linear_color(values['srgb_hex'])
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*linear))
        for attr in ('metallic', 'roughness'):
            shader.CreateInput(attr, Sdf.ValueTypeNames.Float).Set(values[attr])
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        values['linear_rgb'] = linear
        materials[name] = material

    reference = ROOT / 'references/official_g1_29dof.urdf'
    links = [p.get('name') for p in ET.parse(reference).findall('link')
             if p.find('visual') is not None and not p.get('name').endswith('rubber_hand')]
    dark_links = {'pelvis', 'pelvis_contour_link', 'waist_yaw_link',
                  'waist_roll_link', 'waist_support_link',
                  'left_hip_pitch_link', 'right_hip_pitch_link'}
    report = []
    for name in links:
        body_path = '/World/Robot/pelvis/' + name
        visuals = stage.GetPrimAtPath(body_path + '/visuals')
        assert visuals.IsValid(), name
        label = ('DarkMechanism' if name in dark_links else
                 'HeadGraphite' if name == 'head_link' else
                 'FootRubber' if name.endswith('ankle_roll_link') else
                 'Logo' if name == 'logo_link' else 'SilverShell')
        for visual in visuals.GetChildren():
            # Exact G1 link allowlist prevents changes to O6/camera/bracket prims.
            UsdShade.MaterialBindingAPI(visual).UnbindAllBindings()
            for prim in list(Usd.PrimRange(visual)):
                if prim.IsInstance():
                    prim.SetInstanceable(False)
            for prim in Usd.PrimRange(visual):
                if not prim.IsA(UsdGeom.Mesh):
                    continue
                mesh = UsdGeom.Mesh(prim)
                points = np.array(mesh.GetPointsAttr().Get())
                counts = np.array(mesh.GetFaceVertexCountsAttr().Get())
                assert np.all(counts == 3), prim.GetPath()
                faces = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
                dark = np.zeros(len(faces), dtype=bool)
                rule = None
                if name.endswith(('shoulder_yaw_link', 'hip_yaw_link')):
                    # Both covers are separate watertight components in the STL.
                    # Mirrored G1 links put the inner motor cover on opposite Y sides.
                    tm = trimesh.Trimesh(vertices=points, faces=faces, process=False)
                    tm.merge_vertices()
                    components = trimesh.graph.connected_components(
                        tm.face_adjacency, nodes=np.arange(len(faces)), min_len=1)
                    selected = 0
                    sign = 1 if name.startswith('left_') else -1
                    for ids in components:
                        v = points[faces[ids].ravel()].copy()
                        v[:, 1] *= sign
                        lo, hi = v.min(axis=0), v.max(axis=0)
                        if name.endswith('shoulder_yaw_link'):
                            match = hi[1] < -.025 and hi[2] < -.04
                            rule = 'separate inner elbow motor cover component'
                        else:
                            match = hi[0] < -.03 and hi[2] < -.13 and lo[1] < -.04
                            rule = 'separate inner knee motor cover component'
                        if match:
                            dark[ids] = True
                            selected += 1
                    assert selected == 1, (name, selected)
                elif name.endswith('elbow_link'):
                    dark = points[faces].mean(axis=1)[:, 0] >= .071
                    rule = 'forearm motor cuff after existing local x=71 mm shoulder'
                binding = UsdShade.MaterialBindingAPI.Apply(prim)
                binding.Bind(materials[label], bindingStrength=UsdShade.Tokens.weakerThanDescendants)
                subsets = {}
                if dark.any():
                    assert not dark.all(), name
                    for subset_name, mask, material_name in (
                        ('G1MotorCover', dark, 'MotorCover'),
                        ('G1Shell', ~dark, label),
                    ):
                        subset = binding.CreateMaterialBindSubset(
                            subset_name, Vt.IntArray(np.flatnonzero(mask).tolist()), UsdGeom.Tokens.face)
                        UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(materials[material_name])
                        subsets[subset_name] = int(mask.sum())
                    binding.SetMaterialBindSubsetsFamilyType(UsdGeom.Tokens.partition)
                bound, _ = binding.ComputeBoundMaterial()
                assert bound.GetPath() == materials[label].GetPath(), prim.GetPath()
                report.append({'mesh': str(prim.GetPath()), 'material': label,
                               'face_subsets': subsets, 'subset_rule': rule})
    assert len(report) == len(links), (len(report), len(links))
    palette.update({'bindings': report, 'mesh_count': len(report),
                    'official_urdf_sha256': hashlib.sha256(reference.read_bytes()).hexdigest()})
    return palette
