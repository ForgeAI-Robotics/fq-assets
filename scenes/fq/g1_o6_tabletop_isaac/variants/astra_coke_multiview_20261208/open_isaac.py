from pathlib import Path
import argparse,sys,os,json
p=argparse.ArgumentParser();p.add_argument('--render',action='store_true');p.add_argument('--sensor',action='store_true');p.add_argument('--single-view',action='store_true');a=p.parse_args();R=Path(__file__).resolve().parent;O=R;os.chdir(R)
for n,f in [('XDG_CACHE_HOME',R/'runtime/cache'),('TMPDIR',R/'runtime/tmp')]:f.mkdir(parents=True,exist_ok=True);os.environ[n]=str(f)
sys.argv=[sys.argv[0],'--portable-root',str(R/'runtime')]
from prepare import prepare
scene=prepare()
from isaacsim import SimulationApp
app=SimulationApp({'headless':a.render,'multi_gpu':False})
try:
 import omni.usd
 from pxr import UsdGeom,Usd,Gf
 assert omni.usd.get_context().open_stage(str(scene))
 for _ in range(30):app.update()
 stage=omni.usd.get_context().get_stage();sensor='/World/Robot/pelvis/d435i_head_housing/d435i_head_rgb'
 left_sensor='/World/Robot/pelvis/d435i_left_housing/d435i_left_rgb'
 for path in (sensor,left_sensor):assert stage.GetPrimAtPath(path).IsA(UsdGeom.Camera),path
 if a.render:
  import omni.replicator.core as rep,numpy as np,cv2
  refs=[]
  for name,cam,size in [('scene_overview','/World/Cameras/SceneOverview',(1280,960)),('coke_closeup','/World/Cameras/CokeCloseup',(960,960)),('head_rgb',sensor,(640,480)),('left_wrist_rgb',left_sensor,(640,480))]:
   rp=rep.create.render_product(cam,size);ann=rep.AnnotatorRegistry.get_annotator('rgb');ann.attach([rp]);refs.append((rp,ann))
   for _ in range(25):app.update()
   rep.orchestrator.step(rt_subframes=24,delta_time=0.,pause_timeline=True);im=np.asarray(ann.get_data());assert im.ndim==3
   cv2.imwrite(str(O/(name+'.png')),cv2.cvtColor(im[:,:,:3],cv2.COLOR_RGB2BGR));print('RENDERED',name,flush=True)
  (O/'render_status.json').write_text(json.dumps({'success':True,'physics_started':False}))
 else:
  from omni.kit.viewport.utility import get_active_viewport
  from isaacsim.core.utils.viewports import set_camera_view
  import numpy as np
  vp=get_active_viewport()
  if a.sensor:vp.camera_path=sensor
  else:
   with Usd.EditContext(stage,stage.GetSessionLayer()):
    cam=UsdGeom.Camera.Define(stage,'/OmniverseKit_Persp');cam.CreateClippingRangeAttr(Gf.Vec2f(.005,100));vp.camera_path='/OmniverseKit_Persp';set_camera_view(np.array([1.9,-2.2,1.65]),np.array([.35,0,.8]),viewport_api=vp)
  windows=[]
  if not a.single_view:
   from omni.kit.viewport.utility import create_viewport_window
   import omni.ui as ui
   for title,path in [('Top Camera RGB',sensor),('Left Wrist Camera RGB',left_sensor)]:
    win=create_viewport_window(title,width=640,height=480,camera_path=path)
    assert win is not None,title
    win.viewport_api.resolution=(640,480)
    windows.append(win)
   for _ in range(10):app.update()
   main=ui.Workspace.get_window('Viewport')
   if main:
    windows[0].dock_in(main,ui.DockPosition.RIGHT,0.4)
    windows[1].dock_in(windows[0],ui.DockPosition.BOTTOM,0.5)
  for _ in range(30):app.update()
  (O/'multiview_status.json').write_text(json.dumps({'main':str(vp.camera_path),'sensors':[str(w.viewport_api.camera_path) for w in windows],'physics_started':False},indent=2))
  print('MULTIVIEW_READY',flush=True)
  while app.is_running():app.update()
except Exception:
 import traceback
 (O/'render_error.txt').write_text(traceback.format_exc());traceback.print_exc();raise
finally:app.close()
