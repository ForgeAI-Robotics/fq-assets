"""Validate the actual USD optical origins, axes and visible markers."""
from pathlib import Path
import hashlib,json,numpy as np
import xml.etree.ElementTree as ET
from pxr import Usd,UsdGeom,Gf
ROOT=Path(__file__).resolve().parent
stage=Usd.Stage.Open(str(ROOT/'generated/g1_o6_white_table_basket.usda'));cache=UsdGeom.XformCache()
profile=json.loads((ROOT/'overrides/d435i_optics/profile.json').read_text())
# Check the profile against the pinned official source, not only itself.
urdf=(ROOT/'overrides/d435i_optics/official_d435.urdf.xacro').read_bytes()
assert hashlib.sha256(urdf).hexdigest()==profile['urdf_sha256']
properties={e.get('name'):e.get('value') for e in ET.fromstring(urdf).iter()
            if e.tag.endswith('}property')}
dx=float(properties['d435_cam_depth_py'])
dz=-float(properties['d435_glass_to_front'])-float(properties['d435_zero_depth_to_glass'])
official={'depth':[dx,0,dz],
          'rgb':[dx+float(properties['d435_cam_depth_to_color_offset']),0,dz],
          'ir2':[dx+float(properties['d435_cam_depth_to_infra2_offset']),0,dz]}
for stream,center in official.items():
    assert np.allclose(profile['centers_housing_m'][stream],center,atol=1e-12,rtol=0),stream
scene=json.loads((ROOT/'generated/scene_report.json').read_text());out={}
for view,frames in scene['optical_frames'].items():
    h=stage.GetPrimAtPath(f'/World/Robot/pelvis/d435i_{view}_housing');hinv=cache.GetLocalToWorldTransform(h).GetInverse()
    results={};centers={}
    for stream,data in frames.items():
        p=stage.GetPrimAtPath(data['prim']);t=cache.GetLocalToWorldTransform(p)*hinv
        center=np.array(t.ExtractTranslation());expected=np.array(profile['centers_housing_m'][stream]);err=np.linalg.norm(center-expected)
        forward=np.array(t.TransformDir(Gf.Vec3d(0,0,-1)).GetNormalized());axis_err=np.linalg.norm(forward-[0,0,1])
        dot=stage.GetPrimAtPath(data['guide']+'/OpticalCenter');dt=cache.GetLocalToWorldTransform(dot)*hinv
        marker_err=np.linalg.norm(np.array(dt.ExtractTranslation())-center)
        radius=UsdGeom.Sphere(dot).GetRadiusAttr().Get();assert abs(radius-.001)<1e-9
        assert UsdGeom.Imageable(stage.GetPrimAtPath(data['guide'])).ComputePurpose()=='guide'
        assert err<1e-7 and axis_err<1e-7 and marker_err<1e-9,(view,stream,err,axis_err,marker_err)
        centers[stream]=center
        results[stream]={'center_housing_mm':(center*1000).tolist(),'position_error_mm':float(err*1000),
                         'forward_housing':forward.tolist(),'axis_vector_error':float(axis_err),'marker_error_mm':float(marker_err*1000)}
    baseline=np.linalg.norm(centers['depth']-centers['ir2'])*1000
    offset=np.linalg.norm(centers['rgb']-centers['depth'])*1000
    assert abs(baseline-50)<.001 and abs(offset-15)<.001
    assert set(frames)=={'rgb','depth','ir2'}, 'The projector must not be an imaging camera.'
    labels=stage.GetPrimAtPath(h.GetPath().AppendChild('OpticalWindowLabels'))
    assert labels and UsdGeom.Imageable(labels).ComputePurpose()=='guide'
    assert labels.GetChild('projector').IsA(UsdGeom.BasisCurves)
    out[view]={'frames':results,'stereo_baseline_mm':float(baseline),'rgb_depth_offset_mm':float(offset),
               'front_window_order':['IR2','IR TX (projector)','IR1 / native depth','RGB'],
               'guides_excluded_from_sensor_render_by_default':True}
report={'calibration_status':profile['status'],'official_urdf_profile_verified':True,'views':out,'sources':profile['sources']}
(ROOT/'generated/d435_optics_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
