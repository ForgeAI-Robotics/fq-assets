"""Open the latest O6 tabletop assembly, paused for asset inspection."""
from pathlib import Path
import argparse
import json
import os
import sys

ROOT = Path(__file__).resolve().parent
os.chdir(ROOT)
from prepare_payloads import ensure_payloads
ensure_payloads()
parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--frames", type=int, default=0)
parser.add_argument("--capture", action="store_true")
parser.add_argument("--camera", choices=("overview", "head", "left", "right", "mount_left", "mount_right", "mount_head", "optics_head", "optics_left", "optics_right", "appearance_front", "appearance_side", "appearance_back"), default="overview")
parser.add_argument("--capture-rgb", action="store_true", help="Save all three asset RGB views.")
parser.add_argument("--capture-mounts", action="store_true", help="Save wrist and head mounting inspection views.")
parser.add_argument("--capture-optics", action="store_true", help="Capture all three optical-frame inspection views.")
parser.add_argument("--capture-appearance", action="store_true", help="Capture front, side and rear G1 material views with tabletop props hidden.")
parser.add_argument("--optics-xray", action="store_true", help="Hide camera covers in optical inspections to reveal internal optical centers.")
parser.add_argument("--hide-optical-guides", action="store_true", help="Inspect materials without optical markers; inspection captures get a _clean suffix.")
args, rest = parser.parse_known_args()
if args.headless and args.frames < 1:
    parser.error("headless verification requires --frames")
sys.argv = [sys.argv[0], *rest, "--portable-root", str(ROOT / "runtime")]
from isaacsim import SimulationApp
app = SimulationApp({"headless": args.headless, "multi_gpu": False})
try:
    import carb.settings
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport
    settings = carb.settings.get_settings()
    auto_frame_setting = '/persistent/app/viewport/autoFrame/mode'
    previous_auto_frame = settings.get(auto_frame_setting)
    settings.set_string(auto_frame_setting, 'never')
    scene = ROOT / "generated/g1_o6_white_table_basket.usda"
    assert omni.usd.get_context().open_stage(str(scene)), scene
    report = json.loads((scene.parent / "scene_report.json").read_text())
    cameras = report["rgb_cameras"]
    cameras.update(json.loads((scene.parent / "scene_report.json").read_text()).get("inspection_cameras", {}))
    cameras["overview"] = {"prim": "/World/Cameras/Overview", "resolution": [1280, 960]}
    selected = cameras[args.camera]
    for _ in range(10): app.update()
    viewport = get_active_viewport()
    if viewport: viewport.camera_path = selected["prim"]
    guide_setting = "/persistent/app/hydra/displayPurpose/guide"
    previous_show_guides = settings.get_as_bool(guide_setting)
    from pxr import Usd, UsdGeom
    stage = omni.usd.get_context().get_stage()
    sensor_views = ("head", "left", "right")
    def set_debug(enabled, xray=False, render=False):
        settings.set_bool(guide_setting, enabled)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for view, frames in report['optical_frames'].items():
                for frame in frames.values():
                    guide = UsdGeom.Imageable(stage.GetPrimAtPath(frame['guide']))
                    guide.GetPurposeAttr().Set('default' if enabled and render else 'guide')
                    guide.CreateVisibilityAttr().Set('inherited' if enabled else 'invisible')
                root=f'/World/Robot/pelvis/d435i_{view}_housing'
                labels=UsdGeom.Imageable(stage.GetPrimAtPath(root+'/OpticalWindowLabels'))
                labels.GetPurposeAttr().Set('default' if enabled and render else 'guide')
                labels.CreateVisibilityAttr().Set('inherited' if enabled else 'invisible')
                UsdGeom.Imageable(stage.GetPrimAtPath(root+'/visuals')).CreateVisibilityAttr().Set('invisible' if xray else 'inherited')
                outline=UsdGeom.Imageable(stage.GetPrimAtPath(root+'/OpticalHousingOutline'))
                outline.GetPurposeAttr().Set('default' if enabled and render else 'guide')
                outline.GetVisibilityAttr().Set('inherited' if xray else 'invisible')
    def set_appearance_view(enabled):
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for name in ('RoundTable', 'Coke', 'Basket'):
                UsdGeom.Imageable(stage.GetPrimAtPath('/World/' + name)).CreateVisibilityAttr().Set(
                    'invisible' if enabled else 'inherited')
    set_appearance_view(args.camera.startswith('appearance_'))
    show_debug = args.camera not in sensor_views and not args.camera.startswith('appearance_') and not args.hide_optical_guides
    set_debug(show_debug, args.optics_xray and args.camera.startswith('optics_'))
    captures = dict.fromkeys(("head", "left", "right")) if args.capture_rgb else {}
    if args.capture_mounts:
        captures.update(dict.fromkeys(("mount_left", "mount_right", "mount_head")))
    if args.capture_optics:
        captures.update(dict.fromkeys(("optics_head", "optics_left", "optics_right")))
    if args.capture_appearance:
        captures.update(dict.fromkeys(("appearance_front", "appearance_side", "appearance_back")))
    if args.capture:
        captures[args.camera] = None
    if captures:
        import omni.replicator.core as rep
    def prepare_captures(views):
        # Create each product after applying its visibility state. Reusing a
        # product that saw the table/guides leaves temporal-denoiser ghosts.
        for view in views:
            camera = cameras[view]
            product = rep.create.render_product(camera["prim"], tuple(camera["resolution"]))
            annotator = rep.AnnotatorRegistry.get_annotator("rgb")
            annotator.attach([product])
            captures[view] = (annotator, product)
    # Allow viewport render settings and camera state to settle before reporting ready.
    for _ in range(20): app.update()
    if viewport:
        world=UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(selected['prim']))
        (scene.parent/'viewport_validation.json').write_text(json.dumps({
            'selected_camera':selected['prim'], 'active_camera':str(viewport.camera_path),
            'camera_world_matrix':[list(row) for row in world],
            'viewport_view_matrix':[list(row) for row in viewport.view]},indent=2))
    print('VIEW_READY', args.camera, 'optics_xray', args.optics_xray, flush=True)
    frame = 0
    while app.is_running() and (not args.frames or frame < args.frames):
        app.update()
        frame += 1
    if captures:
        from PIL import Image
        def save_capture(view, suffix=""):
            annotator, _ = captures[view]
            data = annotator.get_data()
            width, height = cameras[view]["resolution"]
            assert data.shape[:2] == (height, width), data.shape
            if view == "overview": stem="isaac_overview"
            elif view.startswith(("optics_", "appearance_")): stem="isaac_"+view
            else: stem="isaac_rgb_"+view
            Image.fromarray(data[:, :, :3]).save(scene.parent / (stem+suffix+".png"))
        clean = [view for view in captures if view in sensor_views]
        appearance = [view for view in captures if view.startswith('appearance_')]
        debug = [view for view in captures if view not in sensor_views and view not in appearance]
        set_appearance_view(False)
        if clean:
            set_debug(False)
            prepare_captures(clean)
            rep.orchestrator.step(rt_subframes=32, delta_time=0.0, pause_timeline=True)
            for view in clean: save_capture(view)
        if debug:
            set_debug(not args.hide_optical_guides, render=True)
            prepare_captures(debug)
            rep.orchestrator.step(rt_subframes=32, delta_time=0.0, pause_timeline=True)
            for view in debug: save_capture(view, '_clean' if args.hide_optical_guides else '')
        optical = [view for view in debug if view.startswith('optics_')]
        if args.optics_xray and optical:
            set_debug(not args.hide_optical_guides, True, render=True)
            rep.orchestrator.step(rt_subframes=32, delta_time=0.0, pause_timeline=True)
            for view in optical: save_capture(view, "_xray_clean" if args.hide_optical_guides else "_xray")
        if appearance:
            set_appearance_view(True)
            set_debug(False)
            # Flush visibility edits before sampling; prevents stale prop/guide
            # history from the preceding overview in these material previews.
            for _ in range(8): app.update()
            prepare_captures(appearance)
            rep.orchestrator.step(rt_subframes=32, delta_time=0.0, pause_timeline=True)
            for view in appearance: save_capture(view)
        set_appearance_view(args.camera.startswith('appearance_'))
        set_debug(show_debug, args.optics_xray and args.camera.startswith('optics_'))
    print("OPEN_VALIDATED", scene, "updates", frame, flush=True)
    (ROOT / 'generated/open_validation.json').write_text(
        json.dumps({'scene':str(scene), 'updates':frame, 'capture':bool(captures),
                    'camera':args.camera, 'captured_views':list(captures),
                    'physics_task_validated':False}, indent=2))
except BaseException:
    import traceback
    message = traceback.format_exc()
    print(message, flush=True)
    (ROOT / 'logs/open_error.txt').write_text(message)
    raise
finally:
    if "previous_auto_frame" in locals():
        if previous_auto_frame is None: settings.destroy_item(auto_frame_setting)
        else: settings.set(auto_frame_setting, previous_auto_frame)
    if "previous_show_guides" in locals():
        settings.set_bool(guide_setting, previous_show_guides)
    app.close()
