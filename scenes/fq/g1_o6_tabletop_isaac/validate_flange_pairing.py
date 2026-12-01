"""Measure imported USD flange fit: bore registration and sampled penetration.
Surface sampling is not an exact watertight-solid intersection certificate.
"""
from pathlib import Path
import json
import numpy as np
import trimesh
from pxr import Usd, UsdGeom, Gf
ROOT=Path(__file__).resolve().parent
stage=Usd.Stage.Open(str(ROOT/'generated/g1_o6_white_table_basket.usda'))
cache=UsdGeom.XformCache()
np.random.seed(42)

def load_mesh(token, frame):
    prims=[p for p in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Mesh) and p.GetName()==token and '/visuals/' in str(p.GetPath())]
    assert len(prims)==1, token
    prim=prims[0];m=UsdGeom.Mesh(prim)
    matrix=cache.GetLocalToWorldTransform(prim)*cache.GetLocalToWorldTransform(frame).GetInverse()
    points=np.array([matrix.Transform(Gf.Vec3d(*map(float,p))) for p in m.GetPointsAttr().Get()])*1000
    assert all(n==3 for n in m.GetFaceVertexCountsAttr().Get())
    return trimesh.Trimesh(vertices=points,faces=np.array(m.GetFaceVertexIndicesAttr().Get()).reshape(-1,3),process=True)

def holes(mesh, y):
    section=mesh.section(plane_origin=[0,y,0],plane_normal=[0,1,0]);result=[]
    for curve in section.discrete:
        p=curve[:,[0,2]];span=np.ptp(p,axis=0)
        if not (np.all(span>2) and np.all(span<4)):continue
        cx,cz,c=np.linalg.lstsq(np.column_stack([2*p,np.ones(len(p))]),(p*p).sum(1),rcond=None)[0]
        result.append({'center_xz_mm':[float(cx),float(cz)],'diameter_mm':float(2*np.sqrt(c+cx*cx+cz*cz))})
    assert len(result)==2,result
    return sorted(result,key=lambda h:h['center_xz_mm'][1])

report={}
for side in ('left','right'):
    frame=stage.GetPrimAtPath(f'/World/Robot/pelvis/{side}_o6_camera_bracket_link')
    bracket=load_mesh(f'o6_{side}_camera_bracket_two_piece',frame)
    flange=load_mesh(f'o6_{side}_hand_transfer_flange_two_piece',frame)
    a,b=holes(bracket,-5 if side=='left' else 5),holes(flange,0)
    errors=[float(np.linalg.norm(np.array(h1['center_xz_mm'])-h2['center_xz_mm'])) for h1,h2 in zip(a,b)]
    samples=np.concatenate([flange.vertices,trimesh.sample.sample_surface(flange,20000)[0]])
    samples=samples[samples[:,0]<58.5001]
    distances=[]
    for batch in np.array_split(samples,12):
        if len(batch):distances.extend(trimesh.proximity.signed_distance(bracket,batch).tolist())
    penetration=max(0.,max(distances));tolerance=.01
    assert max(errors)<.01,(side,errors)
    assert penetration<tolerance,(side,penetration)
    housing=stage.GetPrimAtPath(f'/World/Robot/pelvis/d435i_{side}_housing')
    visuals=stage.GetPrimAtPath(str(housing.GetPath())+'/visuals')
    box=UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default','render']).ComputeRelativeBound(visuals,frame).ComputeAlignedBox()
    # Corrected camera plate forward face, in bracket-link coordinates.
    cfg=json.loads((ROOT/'overrides/wrist_brackets/manifest.json').read_text())[side]
    plate_x=(cfg['pairing_correction']['translation_m'][0]-.038)*1000
    gap=float(box.GetMin()[0])*1000-plate_x
    camera=stage.GetPrimAtPath(str(housing.GetPath())+f'/d435i_{side}_rgb')
    optical=cache.GetLocalToWorldTransform(camera)*cache.GetLocalToWorldTransform(frame).GetInverse()
    forward=optical.TransformDir(Gf.Vec3d(0,0,-1)).GetNormalized()
    assert abs(gap-.02)<.001,(side,gap)
    assert forward[0]>.99999,(side,forward)
    report[side]={'camera_rear_to_plate_mm':gap,'rgb_forward_in_wrist':list(forward),'bracket_bores':a,'flange_bores':b,'hole_axis_errors_mm':errors,
        'flange_surface_samples':len(samples),'sampled_max_penetration_mm':penetration,
        'penetration_tolerance_mm':tolerance,'bracket_watertight':bool(bracket.is_watertight),
        'flange_watertight':bool(flange.is_watertight),
        'validation_scope':'USD meshes; bore fits and sampled surface signed distances; non-watertight right mesh prevents exact solid guarantee'}
(ROOT/'generated/flange_pairing_validation.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
