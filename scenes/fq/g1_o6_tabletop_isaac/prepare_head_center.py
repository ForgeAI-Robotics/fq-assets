"""Center the head camera shell on torso Y=0; regenerate its head pocket.
Original source meshes and nominal optical poses are preserved as inputs.
"""
from pathlib import Path
import sys,json,hashlib,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'runtime/python_tools'))
import numpy as np,trimesh,mujoco
OUT=ROOT/'overrides/head_center';OUT.mkdir(parents=True,exist_ok=True)
SOURCE=ROOT/'assets/fq/robots/g1_o6';xml=ET.parse(SOURCE/'robot.xml')
assets={m.get('name'):m for m in xml.findall('./asset/mesh')}

def pose(element):
    q=np.array(list(map(float,element.get('quat','1 0 0 0').split())))
    r=np.empty(9);mujoco.mju_quat2Mat(r,q)
    t=np.eye(4);t[:3,:3]=r.reshape(3,3);t[:3,3]=list(map(float,element.get('pos','0 0 0').split()))
    return t

housing=xml.find(".//body[@name='d435i_head_housing']");head=xml.find(".//body[@name='head_link']")
original_pose=pose(housing);points=[]
for geom in housing.findall('geom'):
    if float(geom.get('rgba','1 1 1 1').split()[3])==0:continue
    mesh=trimesh.load(SOURCE/'meshes'/assets[geom.get('mesh')].get('file'),process=False)
    points.append(trimesh.transform_points(mesh.vertices,original_pose@pose(geom)))
points=np.concatenate(points);before=(points[:,1].min()+points[:,1].max())/2
shift=np.array([0.,-before,0.]);new_pose=original_pose.copy();new_pose[:3,3]+=shift
head_from_slot=np.linalg.inv(pose(head))@new_pose
slot=json.loads((SOURCE/'head_camera_slot.json').read_text())
lo=np.array(slot['cut_box_min_m']);hi=np.array(slot['cut_box_max_m'])
box=trimesh.creation.box(extents=hi-lo);box.apply_translation((lo+hi)/2);box.apply_transform(head_from_slot)
original=trimesh.load(SOURCE/'meshes/head_link.STL')
opened=trimesh.boolean.difference([original,box],engine='manifold')
assert opened.is_watertight and 0<opened.volume<original.volume
opened.export(OUT/'head_camera_slot_centered.STL')
# Partition the original convex hull by the six outside regions of the slot.
# Each region is convex and can be imported as a PhysX convex collider.
hull=original.convex_hull;hull.apply_transform(np.linalg.inv(head_from_slot))
mins=hull.bounds[0]-.001;maxs=hull.bounds[1]+.001;remaining_lo=mins.copy();remaining_hi=maxs.copy();colliders=[]
for axis in range(3):
    for lower in (True,False):
        a=remaining_lo.copy();b=remaining_hi.copy()
        if lower:b[axis]=min(b[axis],lo[axis])
        else:a[axis]=max(a[axis],hi[axis])
        if np.any(b-a<=1e-8):continue
        region=trimesh.creation.box(extents=b-a);region.apply_translation((a+b)/2)
        piece=trimesh.boolean.intersection([hull,region],engine='manifold')
        if len(piece.faces)==0 or piece.volume<1e-12:continue
        piece=piece.convex_hull;piece.apply_transform(head_from_slot)
        name=f'head_camera_slot_centered_collision_{len(colliders)+1}'
        piece.export(OUT/(name+'.STL'));colliders.append(name)
    remaining_lo[axis]=max(remaining_lo[axis],lo[axis]);remaining_hi[axis]=min(remaining_hi[axis],hi[axis])
intersection=trimesh.boolean.intersection([opened,box],engine='manifold')
report={'translation_torso_m':shift.tolist(),'shell_aabb_center_y_before_mm':float(before*1000),
        'shell_aabb_center_y_after_mm':float((before+shift[1])*1000),'height_and_rotation_preserved':True,
        'housing_position_torso_m':new_pose[:3,3].tolist(),'head_T_slot':head_from_slot.tolist(),
        'cut_box_min_m':lo.tolist(),'cut_box_max_m':hi.tolist(),
        'original_head_sha256':hashlib.sha256((SOURCE/'meshes/head_link.STL').read_bytes()).hexdigest(),
        'visual_mesh':'head_camera_slot_centered.STL','visual_watertight':bool(opened.is_watertight),
        'removed_volume_fraction':float(1-opened.volume/original.volume),
        'pocket_intersection_volume_m3':float(intersection.volume) if len(intersection.faces) else 0.,
        'collision_meshes':[name+'.STL' for name in colliders],
        'geometry_status':'derived simulation pocket, not a measured physical head modification'}
report['mesh_sha256']={name:hashlib.sha256((OUT/name).read_bytes()).hexdigest() for name in [report['visual_mesh'],*report['collision_meshes']]}
(OUT/'manifest.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
