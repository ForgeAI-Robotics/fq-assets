"""Measure four hand-base bosses against the transfer flange in actual USD.
Uses the bracket-link frame in millimeters; includes mating planes, bore fits,
and sampled surface penetration. It is not exact solid boolean validation.
"""
from pathlib import Path
import argparse,json
import numpy as np
import trimesh
from pxr import Usd,UsdGeom,Gf
ROOT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');args=parser.parse_args()
stage=Usd.Stage.Open(str(ROOT/'generated/g1_o6_white_table_basket.usda'));cache=UsdGeom.XformCache()

def mesh_in_frame(token,frame):
    prims=[p for p in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Mesh) and p.GetName()==token and '/visuals/' in str(p.GetPath())]
    assert len(prims)==1,token
    prim=prims[0];mesh=UsdGeom.Mesh(prim)
    transform=cache.GetLocalToWorldTransform(prim)*cache.GetLocalToWorldTransform(frame).GetInverse()
    vertices=np.array([transform.Transform(Gf.Vec3d(*map(float,v))) for v in mesh.GetPointsAttr().Get()])*1000
    assert all(n==3 for n in mesh.GetFaceVertexCountsAttr().Get())
    faces=np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
    return trimesh.Trimesh(vertices=vertices,faces=faces,process=True)

def planes(mesh):
    tri=mesh.triangles;xs=tri[:,:,0].mean(1);flat=np.ptp(tri[:,:,0],axis=1)<.02
    result=[]
    for x in np.unique(np.round(xs[flat],2)):
        mask=flat&(np.round(xs,2)==x);area=mesh.area_faces[mask].sum()
        if area>1:result.append((float(np.average(xs[mask],weights=mesh.area_faces[mask])),float(area)))
    return result

def circle(points):
    # Subsample equal-length mesh segments already present in the section.
    cy,cz,c=np.linalg.lstsq(np.column_stack([2*points,np.ones(len(points))]),(points*points).sum(1),rcond=None)[0]
    return np.array([cy,cz]),float(np.sqrt(c+cy*cy+cz*cz))

report={};np.random.seed(42)
for side in ('left','right'):
    frame=stage.GetPrimAtPath(f'/World/Robot/pelvis/{side}_o6_camera_bracket_link')
    hand=mesh_in_frame(f'o6_{side}_hand_base_link',frame)
    flange=mesh_in_frame(f'o6_{side}_hand_transfer_flange_two_piece',frame)
    hp=planes(hand);fp=planes(flange)
    tip=min(x for x,area in hp)
    seat=min(x for x,area in hp if area>500)
    face=max(x for x,area in fp)
    bottom=min(fp,key=lambda p:abs(p[1]-75.9))[0]
    hand_section=hand.section(plane_origin=[(tip+seat)/2,0,0],plane_normal=[1,0,0])
    bosses=[]
    for curve in hand_section.discrete:
        yz=curve[:,1:];span=np.ptp(yz,axis=0)
        if np.all(span>5) and np.all(span<6):bosses.append(circle(yz))
    assert len(bosses)==4,(side,len(bosses))
    section=flange.section(plane_origin=[(bottom+face)/2,0,0],plane_normal=[1,0,0])
    points=np.concatenate([curve[:,1:] for curve in section.discrete])
    pairs=[]
    for center,radius in sorted(bosses,key=lambda b:tuple(np.round(b[0]))):
        # Two counterbores open into the cable slot. Fit their surviving arcs.
        radial=np.linalg.norm(points-center,axis=1)
        arc=points[np.abs(radial-2.95)<.04]
        assert len(arc)>20,(side,center,len(arc))
        hole_center,hole_radius=circle(arc)
        error=float(np.linalg.norm(center-hole_center))
        pairs.append({'boss_center_yz_mm':center.tolist(),'bore_center_yz_mm':hole_center.tolist(),
            'axis_offset_mm':error,'boss_diameter_mm':2*radius,'bore_diameter_mm':2*hole_radius,
            'minimum_radial_clearance_mm':hole_radius-radius-error})
    samples=np.concatenate([hand.vertices,trimesh.sample.sample_surface(hand,30000)[0]])
    samples=samples[(samples[:,0]<face-.001)&(samples[:,0]>bottom)]
    depth=0.
    if len(samples):
        for batch in np.array_split(samples,8):
            if len(batch):depth=max(depth,float(trimesh.proximity.signed_distance(flange,batch).max()))
    result={'boss_tip_x_mm':tip,'hand_seating_face_x_mm':seat,'flange_face_x_mm':face,
            'counterbore_bottom_x_mm':bottom,'shoulder_gap_mm':seat-face,
            'boss_height_mm':seat-tip,'counterbore_depth_mm':face-bottom,
            'bottom_clearance_mm':tip-bottom,'boss_bore_pairs':pairs,
            'inserted_surface_samples':len(samples),'sampled_max_penetration_mm':depth,
            'scope':'four boss/bore fits and seating planes in USD; surface sampling, not solid boolean proof'}
    if args.check:
        assert abs(seat-face)<.01,(side,result)
        assert abs(tip-bottom-.2)<.01,(side,result)
        assert max(v['axis_offset_mm'] for v in pairs)<.02,(side,pairs)
        assert min(v['minimum_radial_clearance_mm'] for v in pairs)>.15,(side,pairs)
        assert len(samples)>100 and depth<.01,(side,depth,len(samples))
    report[side]=result
(ROOT/'generated/hand_seating_validation.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
