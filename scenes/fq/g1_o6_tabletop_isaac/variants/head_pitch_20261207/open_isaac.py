"""Static inspection viewer. Never starts physics or robot services."""
from pathlib import Path
import argparse,os,sys
from prepare import prepare
p=argparse.ArgumentParser();p.add_argument('--optics',action='store_true');p.add_argument('--sensor',action='store_true');p.add_argument('--headless',action='store_true');a=p.parse_args()
R=Path(__file__).resolve().parent;stage_path=prepare();os.chdir(R)
for name,path in [('XDG_CACHE_HOME',R/'runtime/cache'),('TMPDIR',R/'runtime/tmp')]:
 path.mkdir(parents=True,exist_ok=True);os.environ[name]=str(path)
sys.argv=[sys.argv[0],'--portable-root',str(R/'runtime')]
from isaacsim import SimulationApp
app=SimulationApp({'headless':a.headless,'multi_gpu':False})
try:
 import omni.usd
 from pxr import Usd,UsdGeom,Gf
 assert omni.usd.get_context().open_stage(str(stage_path))
 for _ in range(30):app.update()
 stage=omni.usd.get_context().get_stage();root='/World/Robot/pelvis/d435i_head_housing'
 with Usd.EditContext(stage,stage.GetSessionLayer()):
  for stream in ['rgb','depth','ir2']:
   p=stage.GetPrimAtPath(root+'/d435i_head_'+stream+'/OpticalGuide');g=UsdGeom.Imageable(p);g.CreatePurposeAttr('default');g.CreateVisibilityAttr().Set('inherited' if a.optics and not a.sensor else 'invisible')
  if not a.headless:
   from omni.kit.viewport.utility import get_active_viewport
   from isaacsim.core.utils.viewports import set_camera_view
   import numpy as np
   vp=get_active_viewport()
   if a.sensor:vp.camera_path=root+'/d435i_head_rgb'
   else:
    cam=UsdGeom.Camera.Define(stage,'/OmniverseKit_Persp');cam.CreateClippingRangeAttr(Gf.Vec2f(.005,100));vp.camera_path='/OmniverseKit_Persp';center=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(root))).T[:3,3] if a.optics else np.array([0,0,.8]);eye=center+np.array([.42,-.38,.18]) if a.optics else np.array([2,-2,1.8]);set_camera_view(eye,center,viewport_api=vp)
 if a.headless:
  for _ in range(30):app.update()
  print('STATIC_STAGE_OPEN_OK',flush=True)
 else:
  while app.is_running():app.update()
finally:app.close()
