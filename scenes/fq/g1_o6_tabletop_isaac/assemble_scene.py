"""Compose pinned native object USDs and the imported O6 robot."""
from pathlib import Path
import json
from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, UsdUtils, UsdShade, Sdf, Gf
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "generated"
from prepare_payloads import ensure_payloads
ensure_payloads()
from portable_materials import convert_importer_defaults
base = Usd.Stage.Open(str(OUT / 'configuration/g1_o6_v018_base.usd'))
convert_importer_defaults(base)
base.GetRootLayer().Save()
stage = Usd.Stage.CreateNew(str(OUT / "g1_o6_white_table_basket.usda"))
UsdGeom.SetStageUpAxis(stage, "Z")
UsdGeom.SetStageMetersPerUnit(stage, 1)
world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())
sources = {
    "Robot": ("generated/g1_o6_v018.usd", (0, 0, 0)),
    "RoundTable": ("assets/fq/tabletop/isaac/round_table.usd", (0.70, 0, 0)),
    "Coke": ("assets/fq/tabletop/isaac/coke.usd", (0.53, -0.13, 0.8227)),
    "Basket": ("assets/fq/photo_basket/basket.usd", (0.77, 0.09, 0.75)),
}
for name, (file, xyz) in sources.items():
    path = ROOT / file
    assert path.is_file(), path
    prim = UsdGeom.Xform.Define(stage, "/World/" + name)
    import os
    prim.GetPrim().GetReferences().AddReference(os.path.relpath(path, OUT))
    op = prim.AddTranslateOp(opSuffix="placement")
    if name == "Robot":
        # Place the neutral robot's lowest visible geometry on the floor.
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        box = cache.ComputeWorldBound(prim.GetPrim()).ComputeAlignedBox()
        xyz = (0, 0, -float(box.GetMin()[2]))
    op.Set(Gf.Vec3d(*xyz))

# The importer assigns STL submeshes a stronger white material. Restore the
# source visual RGBA at each instance boundary, without modifying source assets.
xml = ET.parse(OUT / 'robot_for_isaac.xml')
visuals = {}
for body in xml.findall('.//worldbody//body'):
    for geom in body.findall('geom'):
        if geom.get('contype') == '0' and geom.get('mesh'):
            rgba = tuple(float(x) for x in geom.get('rgba', '.5 .5 .5 1').split())
            visuals[(body.get('name'), geom.get('mesh'))] = rgba
            if geom.get('name'): visuals[(body.get('name'), geom.get('name'))] = rgba
materials = {}
restored = []
for prim in list(stage.Traverse()):
    if str(prim.GetPath()).startswith('/World/Robot/') and prim.GetName() == 'visuals' and prim.IsInstance():
        prim.SetInstanceable(False)
for prim in list(stage.Traverse()):
    path = str(prim.GetPath())
    if not path.startswith('/World/Robot/') or '/visuals/' not in path:
        continue
    bodypath, child = path.split('/visuals/', 1)
    if '/' in child: continue
    key = (bodypath.split('/')[-1], child)
    rgba = visuals.get(key)
    if rgba is None: continue
    if rgba[3] == 0:
        UsdGeom.Imageable(prim).MakeInvisible()
    if rgba not in materials:
        material = UsdShade.Material.Define(stage, '/World/RobotMaterials/m' + str(len(materials)))
        shader = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgba[:3]))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.45)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        materials[rgba] = material
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        materials[rgba], bindingStrength=UsdShade.Tokens.strongerThanDescendants)
    restored.append({'prim':path, 'rgba':rgba})
assert len(restored) > 60, len(restored)

from g1_appearance import apply_g1_materials
g1_appearance = apply_g1_materials(stage)

# Photo-matched O6 palm shells: pale silver gray with a subtle green tint.
# sRGB #C4CCC7 converted to linear shader color; approximate photo appearance.
shell_srgb = (196 / 255, 204 / 255, 199 / 255)
shell_linear = tuple(((c + .055) / 1.055) ** 2.4 for c in shell_srgb)
shell_material = UsdShade.Material.Define(stage, '/World/RobotMaterials/O6HandShellSilver')
shell_shader = UsdShade.Shader.Define(stage, str(shell_material.GetPath()) + '/Shader')
shell_shader.CreateIdAttr('UsdPreviewSurface')
shell_shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*shell_linear))
shell_shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(.35)
shell_shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.38)
shell_material.CreateSurfaceOutput().ConnectToSource(shell_shader.ConnectableAPI(), 'surface')
shell_bindings = []
for side in ('left', 'right'):
    path = f'/World/Robot/pelvis/{side}_o6_hand_base_link/visuals/o6_{side}_hand_base_link'
    prim = stage.GetPrimAtPath(path)
    assert prim.IsValid(), path
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        shell_material, bindingStrength=UsdShade.Tokens.strongerThanDescendants)
    shell_bindings.append(path)

from hand_appearance import apply_finger_materials
finger_appearance = apply_finger_materials(stage)

from d435_appearance import apply_d435_materials
d435_appearance = apply_d435_materials(stage, xml)

floor = UsdGeom.Cube.Define(stage, "/World/Floor")
floor.CreateSizeAttr(1)
floor.AddScaleOp().Set(Gf.Vec3f(4, 4, .04))
floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -.5))
floor.CreateDisplayColorAttr([Gf.Vec3f(.22, .23, .25)])
UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(700)
light = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
light.CreateIntensityAttr(1600)
light.CreateAngleAttr(15)
light.AddRotateXYZOp().Set(Gf.Vec3f(-35, -30, 0))
cam = UsdGeom.Camera.Define(stage, "/World/Cameras/Overview")
cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
    Gf.Vec3d(2.4, -2.5, 1.8), Gf.Vec3d(.35, 0, .8), Gf.Vec3d(0, 0, 1)).GetInverse())
cam.CreateFocalLengthAttr(28)
cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100))

def mjcf_pose(element):
    position = Gf.Vec3d(*map(float, element.get("pos", "0 0 0").split()))
    qw, qx, qy, qz = map(float, element.get("quat", "1 0 0 0").split())
    transform = Gf.Matrix4d().SetRotate(Gf.Quatd(qw, qx, qy, qz).GetNormalized())
    return transform.SetTranslateOnly(position)


rgb_cameras = {}
guide_colors = {"head": (.05, .8, 1), "left": (.15, 1, .12), "right": (1, .38, .025)}
usd_robot_links = {p.GetName(): p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Robot"))
                   if p.IsA(UsdGeom.Xform) and p.GetParent().GetName() == "pelvis"}
for view in ("head", "left", "right"):
    name = f"d435i_{view}_rgb"
    housing_name = f"d435i_{view}_housing"
    parent = next(body for body in xml.iter("body") if body.find(f"camera[@name='{name}']") is not None)
    source_cam = parent.find(f"camera[@name='{name}']")
    optical_site = parent.find(f"site[@name='{name}_optical']")
    housing = parent.find(f"body[@name='{housing_name}']")
    source_pose = mjcf_pose(source_cam)
    optical_pose = mjcf_pose(optical_site)
    center_error = (source_pose.ExtractTranslation() - optical_pose.ExtractTranslation()).GetLength()
    forward_error = (source_pose.TransformDir(Gf.Vec3d(0, 0, -1))
                     - optical_pose.TransformDir(Gf.Vec3d(0, 0, 1))).GetLength()
    assert center_error < 1e-9 and forward_error < 1e-9, name

    path = usd_robot_links[housing_name].GetPath().AppendChild(name)
    camera = UsdGeom.Camera.Define(stage, path)
    camera_pose = source_pose * mjcf_pose(housing).GetInverse()
    camera.AddTransformOp().Set(camera_pose)
    width, height = map(int, source_cam.get("resolution").split())
    fx, fy = map(float, source_cam.get("focalpixel").split())
    dx, dy = map(float, source_cam.get("principalpixel").split())
    focal = 18.0
    camera.CreateFocalLengthAttr(focal)
    camera.CreateHorizontalApertureAttr(focal * width / fx)
    camera.CreateVerticalApertureAttr(focal * height / fy)
    camera.CreateHorizontalApertureOffsetAttr(-focal * dx / fx)
    camera.CreateVerticalApertureOffsetAttr(focal * dy / fy)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.005, 100))

    guide_path = path.AppendChild("OpticalGuide")
    rgb_cameras[view] = {
        "prim": str(path),
        "optical_guide": str(guide_path),
        "optical_axis_length_m": .13,
        "resolution": [width, height],
        "intrinsics_px": {"fx": fx, "fy": fy, "cx": width / 2 + dx, "cy": height / 2 + dy},
        "optical_center_in_housing_m": list(camera_pose.ExtractTranslation()),
        "asset_camera_to_optical_site_center_error_m": center_error,
        "asset_camera_to_optical_site_forward_error": forward_error,
    }

from d435_optical_guides import apply as apply_d435_optics
optical_frames, optical_inspections = apply_d435_optics(stage, xml, rgb_cameras)

# Close inspection views for the corrected bracket/flange mating region.
inspection_cameras = dict(optical_inspections)
# Whole-body appearance views. Props are hidden only in the viewer's session
# layer when inspecting these views, leaving the saved task scene unchanged.
for name, eye in {
    'appearance_front': (2.5, -.85, 1.05),
    'appearance_side': (0, -2.7, 1.0),
    'appearance_back': (-2.5, .85, 1.05),
}.items():
    camera = UsdGeom.Camera.Define(stage, '/World/Cameras/' + name)
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(*eye), Gf.Vec3d(.03, 0, .68), Gf.Vec3d(0, 0, 1)).GetInverse())
    camera.CreateFocalLengthAttr(36)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.01, 100))
    inspection_cameras[name] = {'prim': str(camera.GetPath()), 'resolution': [1280, 1280]}
for side in ('left', 'right'):
    frame = stage.GetPrimAtPath(f'/World/Robot/pelvis/{side}_o6_camera_bracket_link')
    world_from_frame = UsdGeom.XformCache().GetLocalToWorldTransform(frame)
    target = world_from_frame.Transform(Gf.Vec3d(.054, 0, 0))
    eye = world_from_frame.Transform(Gf.Vec3d(.065, .18 if side == 'left' else -.18, .10))
    up = world_from_frame.TransformDir(Gf.Vec3d(0, 0, 1))
    name = 'mount_' + side
    camera = UsdGeom.Camera.Define(stage, '/World/Cameras/' + name)
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse())
    camera.CreateFocalLengthAttr(55)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001, 100))
    inspection_cameras[name] = {'prim':str(camera.GetPath()), 'resolution':[1280,960]}

head = stage.GetPrimAtPath('/World/Robot/pelvis/d435i_head_housing')
head_center = UsdGeom.XformCache().GetLocalToWorldTransform(head).Transform(Gf.Vec3d(0, 0, -.0125))
head_eye = head_center + Gf.Vec3d(.38, -.16, .08)
head_inspection = UsdGeom.Camera.Define(stage, '/World/Cameras/mount_head')
head_inspection.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(head_eye, head_center, Gf.Vec3d(0,0,1)).GetInverse())
head_inspection.CreateFocalLengthAttr(45)
head_inspection.CreateClippingRangeAttr(Gf.Vec2f(.001,100))
inspection_cameras['mount_head'] = {'prim':str(head_inspection.GetPath()), 'resolution':[1280,960]}

stage.GetRootLayer().Save()
_, _, missing = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(stage.GetRootLayer().identifier))
report = {"scene": stage.GetRootLayer().identifier, "sources": sources,
          "source_material_bindings_restored": restored,
          "inspection_cameras": inspection_cameras,
          "optical_frames": optical_frames,
          "g1_appearance": g1_appearance,
          "d435_appearance": d435_appearance,
          "finger_appearance": finger_appearance,
          "hand_shell_appearance": {"srgb_hex": "#C4CCC7", "linear_rgb": shell_linear,
                                    "metallic": .35, "roughness": .38, "prims": shell_bindings,
                                    "reference": "user real-hand photo; visual approximation"},
          "rgb_cameras": rgb_cameras,
          "unresolved": [str(x) for x in missing], "mode": "static_asset_inspection",
          "physics_task_validated": False}
(OUT / "scene_report.json").write_text(json.dumps(report, indent=2))
assert not missing, missing
print(json.dumps(report))
