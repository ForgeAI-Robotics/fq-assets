"""Import the pinned G1/O6 MJCF into Isaac; never edit upstream assets."""
from pathlib import Path
import json
import hashlib
import numpy as np
import os
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "generated"
OUT.mkdir(exist_ok=True)
source = ROOT / "assets/fq/robots/g1_o6/robot.xml"
tree = ET.parse(source)
import mujoco
model = mujoco.MjModel.from_xml_path(str(source))
types = ['plane', 'hfield', 'sphere', 'capsule', 'ellipsoid', 'cylinder', 'box', 'mesh']
# The legacy adapter meshes are not part of this scene. Keep their frames for wrist camera transforms.
removed_meshes = {"o6_left_camera_adapter", "o6_right_camera_adapter"}
for body in tree.findall('.//worldbody//body'):
    bid = model.body(body.get('name')).id
    for offset, geom in enumerate(body.findall('geom')):
        if geom.get("mesh") in removed_meshes:
            body.remove(geom)
            continue
        gid = int(model.body_geomadr[bid]) + offset
        geom.set('type', types[int(model.geom_type[gid])])
        for key in ['contype', 'conaffinity', 'group']:
            geom.set(key, str(int(getattr(model, 'geom_' + key)[gid])))
compiler = tree.getroot().find("compiler")
meshdir = source.parent / compiler.get("meshdir", "")
overrides_root = ROOT / "overrides/wrist_brackets"
bracket_overrides = json.loads((overrides_root / "manifest.json").read_text())
override_meshes = {f"o6_{side}_camera_bracket_two_piece": cfg for side, cfg in bracket_overrides.items()}
for side, cfg in bracket_overrides.items():
    override_meshes[f"o6_{side}_hand_transfer_flange_two_piece"] = cfg["flange_fit"]
head_override_root = ROOT / "overrides/head_center"
head_override = json.loads((head_override_root / "manifest.json").read_text())
assets = tree.getroot().find("asset")
for asset in list(assets):
    if asset.tag == "mesh" and asset.get("name") in removed_meshes:
        assets.remove(asset)
        continue
    if "file" in asset.attrib:
        path = (meshdir / asset.get("file")).resolve()
        if asset.get("name") in override_meshes:
            cfg = override_meshes[asset.get("name")]
            path = overrides_root / cfg["derived_mesh"]
            assert hashlib.sha256(path.read_bytes()).hexdigest() == cfg["derived_sha256"]
        if asset.get("name") == "head_camera_slot":
            path = head_override_root / head_override["visual_mesh"]
            assert hashlib.sha256(path.read_bytes()).hexdigest() == head_override["mesh_sha256"][path.name]
        assert path.is_file(), path
        asset.set("file", os.path.relpath(path, OUT))
compiler.attrib.pop("meshdir", None)

# Preserve the approved mount-frame offset; the corrected bracket orientation
# changes the tracked shoulder from signed -4.2 mm to +3.3 mm.
# See measure_wrist_mount.py and generated/wrist_mount_measurement.json.
wrist_mount_shift_m = -0.004699802571535111
for side in ("left", "right"):
    wrist = tree.find(f".//body[@name='{side}_wrist_yaw_link']")
    bracket = wrist.find(f"body[@name='{side}_o6_camera_bracket_link']")
    housing = wrist.find(f"body[@name='d435i_{side}_housing']")
    # Keep the D435 lenses facing the palm: mount on the forward face of
    # the corrected camera plate, rather than blindly rotating cameras rearward.
    # Source plate rear X=38 mm becomes the new forward face at tx-38 mm.
    correction = bracket_overrides[side]["pairing_correction"]
    tx, ty, tz = correction["translation_m"]
    old_pos = np.array(list(map(float, housing.get("pos").split())))
    old_quat = np.array(list(map(float, housing.get("quat").split())))
    old_rot = np.empty(9); mujoco.mju_quat2Mat(old_rot, old_quat)
    new_quat = np.array([np.sqrt(.5), 0., np.sqrt(.5), 0.])
    new_rot = np.empty(9); mujoco.mju_quat2Mat(new_rot, new_quat)
    rotation = new_rot.reshape(3,3) @ old_rot.reshape(3,3).T
    # Actual D435 mesh rear plane is local Z=-25.06446086 mm.
    new_pos = np.array([tx - .038 + .025064460860472152 + .00002,
                        old_pos[1], tz - old_pos[2]])
    attached = [housing]
    for stream in ("rgb", "depth"):
        attached += [wrist.find(f"camera[@name='d435i_{side}_{stream}']"),
                     wrist.find(f"site[@name='d435i_{side}_{stream}_optical']")]
    for element in attached:
        xyz = np.array(list(map(float, element.get("pos", "0 0 0").split())))
        q = np.array(list(map(float, element.get("quat", "1 0 0 0").split())))
        r = np.empty(9); mujoco.mju_quat2Mat(r, q)
        q_new = np.empty(4); mujoco.mju_mat2Quat(q_new, (rotation @ r.reshape(3,3)).ravel())
        element.set("pos", " ".join(f"{v:.15g}" for v in (new_pos + rotation @ (xyz-old_pos))))
        element.set("quat", " ".join(f"{v:.15g}" for v in q_new))
    # Legacy adapter reference follows bracket orientation; it has no mesh.
    adapter = bracket.find(f"body[@name='{side}_o6_camera_adapter_link']")
    if adapter is not None:
        x, y, z = map(float, adapter.get("pos").split())
        adapter.set("pos", f"{tx-x:.15g} {ty+y:.15g} {tz-z:.15g}")
        w, x, y, z = map(float, adapter.get("quat", "1 0 0 0").split())
        adapter.set("quat", f"{-y:.15g} {z:.15g} {w:.15g} {-x:.15g}")
    # Four 2 mm hand-base bosses must enter the 2.2 mm counterbores.
    # Seat the hand shoulder on the flange face; all finger descendants follow.
    hand = bracket.find(f".//body[@name='{side}_o6_hand_base_link']")
    hx, hy, hz = map(float, hand.get("pos").split())
    hand.set("pos", f"{hx-.002:.15g} {hy:.15g} {hz:.15g}")
    # The flange and O6 hand already descend from the bracket. The camera
    # housing, camera and optical site are siblings in MJCF.
    components = [bracket, housing]
    for stream in ("rgb", "depth"):
        camera = f"d435i_{side}_{stream}"
        components.extend((wrist.find(f"camera[@name='{camera}']"),
                           wrist.find(f"site[@name='{camera}_optical']")))
    for component in components:
        x, y, z = component.get("pos", "0 0 0").split()
        component.set("pos", f"{float(x) + wrist_mount_shift_m:.15g} {y} {z}")

# Center the head camera shell, not the off-center RGB lens.
head_shift = np.array(head_override["translation_torso_m"])
for element in tree.iter():
    name = element.get("name", "")
    if ((element.tag == "body" and name == "d435i_head_housing") or
        (element.tag in ("camera", "site") and name.startswith("d435i_head_"))):
        xyz = np.array(list(map(float, element.get("pos", "0 0 0").split()))) + head_shift
        element.set("pos", " ".join(f"{v:.15g}" for v in xyz))
head = tree.find(".//body[@name='head_link']")
old_colliders = [g for g in head.findall("geom") if g.get("mesh", "").startswith("head_camera_slot_collision_")]
assert len(old_colliders) == 4
collider_attributes = dict(old_colliders[0].attrib)
for geom in old_colliders: head.remove(geom)
for filename in head_override["collision_meshes"]:
    path = head_override_root / filename
    assert hashlib.sha256(path.read_bytes()).hexdigest() == head_override["mesh_sha256"][filename]
    name = path.stem
    ET.SubElement(assets, "mesh", {"name": name, "file": os.path.relpath(path, OUT)})
    geom_attributes = dict(collider_attributes)
    geom_attributes.update({"mesh": name, "name": name})
    ET.SubElement(head, "geom", geom_attributes)

# Rebuild every optical frame from the final housing pose and one authoritative
# nominal D435i profile. Never carry unrelated per-device depth extrinsics over.
optics_profile = json.loads((ROOT / "overrides/d435i_optics/profile.json").read_text())
for view in ("head", "left", "right"):
    housing = tree.find(f".//body[@name='d435i_{view}_housing']")
    parent = next(body for body in tree.iter("body") if housing in list(body))
    hpos = np.array(list(map(float, housing.get("pos").split())))
    hquat = np.array(list(map(float, housing.get("quat").split())))
    hrot = np.empty(9); mujoco.mju_quat2Mat(hrot, hquat); hrot=hrot.reshape(3,3)
    for stream in ("rgb", "depth", "depth_aligned_to_color", "ir1", "ir2"):
        source_stream = "rgb" if stream in ("rgb", "depth_aligned_to_color") else ("ir2" if stream=="ir2" else "depth")
        pos = hpos + hrot @ np.array(optics_profile["centers_housing_m"][source_stream])
        name=f"d435i_{view}_{stream}"
        for tag, suffix, convention in (("camera", "", "gl_rotation_housing"), ("site", "_optical", "optical_rotation_housing")):
            element=parent.find(f"{tag}[@name='{name+suffix}']")
            if element is None:
                if tag=="camera": continue
                element=ET.SubElement(parent,"site",{"name":name+suffix,"size":".001","rgba":"0 0 0 0"})
            q=np.empty(4);mujoco.mju_mat2Quat(q,(hrot @ np.array(optics_profile[convention])).ravel())
            element.set("pos", " ".join(f"{v:.15g}" for v in pos))
            element.set("quat", " ".join(f"{v:.15g}" for v in q))

normalized = OUT / "robot_for_isaac.xml"
tree.write(normalized, encoding="unicode")
sys.argv += ["--portable-root", str(ROOT / "runtime")]
from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "multi_gpu": False})
try:
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.asset.importer.mjcf")
    import omni.kit.commands
    from pxr import Usd, UsdGeom, UsdPhysics

    ok, config = omni.kit.commands.execute("MJCFCreateImportConfig")
    assert ok
    config.fix_base = False
    config.import_inertia_tensor = True
    config.merge_fixed_joints = False
    config.make_instanceable = False
    config.create_physics_scene = False
    dest = OUT / "g1_o6_v018.usd"
    ok, result = omni.kit.commands.execute(
        "MJCFCreateAsset", mjcf_path=str(normalized), import_config=config,
        prim_path="/Robot", dest_path=str(dest))
    assert ok, result
    stage = Usd.Stage.Open(str(dest))
    assert stage
    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    prims = list(Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()))
    assert not removed_meshes.intersection(p.GetName() for p in prims)
    joints = [p.GetName() for p in prims if p.IsA(UsdPhysics.Joint)]
    expected = [j.get("name") for j in tree.findall(".//worldbody//joint")
                if j.get("name") and j.get("type", "hinge") != "free"]
    missing = sorted(set(expected) - set(joints))
    report = {"source": str(source), "usd": str(dest), "missing_joints": missing,
              "bracket_overrides": bracket_overrides,
              "head_center_override": head_override,
              "optics_profile": optics_profile,
              "wrist_camera_mount": {"face": "corrected plate forward face",
                                      "rear_clearance_mm": .02, "nominal_front": "wrist +X",
                                      "handeye_calibrated": False},
              "hand_seating_inward_shift_m": .002,
              "wrist_mount_local_x_shift_m": wrist_mount_shift_m,
              "wrist_mount_measured_ab_gap_mm": 3.2,
              "wrist_mount_target_signed_ab_mm": 3.29999544,
              "wrist_mount_extra_inward_adjustment_mm": 1.0,
              "wrist_mount_gap_validated": False,
              "wrist_mount_adjustment_status": "hole_registered_bracket_orientation_corrected",
              "meshes": sum(p.IsA(UsdGeom.Mesh) for p in prims),
              "rigid_bodies": sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in prims),
              "colliders": sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in prims),
              "physics_task_validated": False}
    (OUT / "import_report.json").write_text(json.dumps(report, indent=2))
    stage.GetRootLayer().Save()
    print(json.dumps(report), flush=True)
    assert not missing, missing
    assert report['meshes'] > 100 and report['colliders'] > 30, report
finally:
    app.close()
