"""Check composed head-camera centering, shell envelope clearance and optics."""
from pathlib import Path
import sys,json
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'runtime/python_tools'))
import numpy as np,trimesh
from pxr import Usd,UsdGeom,Gf
stage=Usd.Stage.Open(str(ROOT/'generated/g1_o6_white_table_basket.usda'));cache=UsdGeom.XformCache()
torso=stage.GetPrimAtPath('/World/Robot/pelvis/torso_link')
housing=stage.GetPrimAtPath('/World/Robot/pelvis/d435i_head_housing')
inv_torso=cache.GetLocalToWorldTransform(torso).GetInverse()
inv_housing=cache.GetLocalToWorldTransform(housing).GetInverse()

def mesh_points(prim, inv):
    mesh=UsdGeom.Mesh(prim);T=cache.GetLocalToWorldTransform(prim)*inv
    points=np.array([T.Transform(Gf.Vec3d(*map(float,p))) for p in mesh.GetPointsAttr().Get()])
    assert all(n==3 for n in mesh.GetFaceVertexCountsAttr().Get())
    return points,np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)

local=[];torso_points=[];head=None;colliders=[]
for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
    if not prim.IsA(UsdGeom.Mesh):continue
    path=str(prim.GetPath())
    if '/d435i_head_housing/visuals/' in path and UsdGeom.Imageable(prim).ComputeVisibility()!=UsdGeom.Tokens.invisible:
        local.append(mesh_points(prim,inv_housing)[0]);torso_points.append(mesh_points(prim,inv_torso)[0])
    elif '/head_link/visuals/' in path:
        vertices,faces=mesh_points(prim,inv_housing);head=trimesh.Trimesh(vertices=vertices,faces=faces,process=True)
    elif '/head_link/collisions/' in path:
        vertices,faces=mesh_points(prim,inv_housing);colliders.append(trimesh.Trimesh(vertices=vertices,faces=faces,process=True))
assert head is not None and len(colliders)==5
local=np.concatenate(local);torso_points=np.concatenate(torso_points)
center_y=float((torso_points[:,1].min()+torso_points[:,1].max())/2)
assert abs(center_y)<.00002,center_y
lo,hi=local.min(0),local.max(0)
envelope=trimesh.creation.box(extents=hi-lo);envelope.apply_translation((lo+hi)/2)
intersection=trimesh.boolean.intersection([head,envelope],engine='manifold')
vol=abs(intersection.volume) if len(intersection.faces) else 0.
assert vol<1e-10,vol
collider_volumes=[]
for collider in colliders:
    v=trimesh.boolean.intersection([collider,envelope],engine='manifold')
    collider_volumes.append(abs(v.volume) if len(v.faces) else 0.)
assert max(collider_volumes)<1e-10,collider_volumes
cfg=json.loads((ROOT/'overrides/head_center/manifest.json').read_text())
pocket_lo=np.array(cfg['cut_box_min_m']);pocket_hi=np.array(cfg['cut_box_max_m'])
clearances=np.minimum(lo-pocket_lo,pocket_hi-hi)*1000
assert clearances.min()>1,clearances
camera=stage.GetPrimAtPath(str(housing.GetPath())+'/d435i_head_rgb')
optical_in_torso=cache.GetLocalToWorldTransform(camera)*inv_torso
report={'shell_aabb_center_y_torso_mm':center_y*1000,'shell_y_bounds_torso_mm':(np.array([torso_points[:,1].min(),torso_points[:,1].max()])*1000).tolist(),
 'translation_torso_mm':(np.array(cfg['translation_torso_m'])*1000).tolist(),
 'shell_envelope_head_intersection_mm3':vol*1e9,'shell_envelope_collider_intersections_mm3':[v*1e9 for v in collider_volumes],
 'slot_clearance_per_axis_mm':clearances.tolist(),'rgb_optical_position_torso_mm':[v*1000 for v in optical_in_torso.ExtractTranslation()],
 'rgb_forward_torso':list(optical_in_torso.TransformDir(Gf.Vec3d(0,0,-1)).GetNormalized()),
 'scope':'simulation shell center and slot clearance; no new real-camera calibration'}
(ROOT/'generated/head_center_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
