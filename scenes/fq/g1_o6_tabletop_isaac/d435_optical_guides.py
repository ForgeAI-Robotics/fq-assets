"""Nominal D435i optical frames and precise inspection guides (meters)."""
from pathlib import Path
import json,math
from pxr import UsdGeom,UsdShade,Sdf,Gf
ROOT=Path(__file__).resolve().parent

# Line glyphs keep inspection labels as USD guide geometry, without textures.
GLYPHS={
    'I':[[(0,1),(1,1)],[(.5,1),(.5,0)],[(0,0),(1,0)]],
    'R':[[(0,0),(0,1),(.8,1),(1,.8),(1,.6),(.8,.5),(0,.5)],[(.5,.5),(1,0)]],
    'G':[[(1,.8),(.8,1),(.2,1),(0,.8),(0,.2),(.2,0),(1,0),(1,.5),(.5,.5)]],
    'B':[[(0,0),(0,1),(.8,1),(1,.8),(1,.7),(.8,.5),(0,.5)],[(.8,.5),(1,.3),(1,.2),(.8,0),(0,0)]],
    'T':[[(0,1),(1,1)],[(.5,1),(.5,0)]],
    'X':[[(0,0),(1,1)],[(0,1),(1,0)]],
    '1':[[(0,.7),(.5,1),(.5,0)],[(0,0),(1,0)]],
    '2':[[(0,.8),(.2,1),(.8,1),(1,.8),(1,.6),(0,0),(1,0)]],
}

def window_label(stage,path,label,x,material,above=False):
    strokes=[];spacing=.0034;width=.0024;height=.004
    start=x-((len(label)-1)*spacing+width)/2
    for i,char in enumerate(label):
        if char==' ':continue
        ybase=.017 if above else -.021
        strokes.extend([[(start+i*spacing+a*width,ybase+b*height,.001) for a,b in line] for line in GLYPHS[char]])
    side=1 if above else -1
    strokes.append([(x,side*.015,.001),(x,side*.007,.001)])
    curves=UsdGeom.BasisCurves.Define(stage,path)
    curves.CreateTypeAttr('linear');curves.CreateCurveVertexCountsAttr([len(line) for line in strokes])
    curves.CreatePointsAttr([Gf.Vec3f(*p) for line in strokes for p in line]);curves.CreateWidthsAttr([.00022])
    UsdShade.MaterialBindingAPI.Apply(curves.GetPrim()).Bind(material)

def pose(e):
    w,x,y,z=map(float,e.get('quat','1 0 0 0').split())
    return Gf.Matrix4d().SetRotate(Gf.Quatd(w,x,y,z).GetNormalized()).SetTranslateOnly(Gf.Vec3d(*map(float,e.get('pos','0 0 0').split())))

def apply(stage,xml,rgb):
    profile=json.loads((ROOT/'overrides/d435i_optics/profile.json').read_text())
    colors={'rgb':(.1,1,.15),'depth':(.05,.7,1),'ir2':(1,.25,.8)}
    materials={}
    for stream,color in {**colors,'projector':(1,.65,.05),'outline':(.55,.55,.55)}.items():
        material=UsdShade.Material.Define(stage,'/World/RobotMaterials/D435Optical_'+stream)
        shader=UsdShade.Shader.Define(stage,material.GetPath().AppendChild('Shader'));shader.CreateIdAttr('UsdPreviewSurface')
        for key in ('diffuseColor','emissiveColor'):shader.CreateInput(key,Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');materials[stream]=material
    report={};inspections={}
    for view in ('head','left','right'):
        housing=xml.find(f".//body[@name='d435i_{view}_housing']")
        parent=next(body for body in xml.iter('body') if housing in list(body))
        root=f'/World/Robot/pelvis/d435i_{view}_housing';report[view]={}
        for stream in ('rgb','depth','ir2'):
            name=f'd435i_{view}_{stream}'
            camera_path=root+'/'+name
            if stream=='rgb':camera=UsdGeom.Camera.Get(stage,camera_path)
            elif stream=='depth':
                e=parent.find(f"camera[@name='{name}']")
                camera=UsdGeom.Camera.Define(stage,camera_path);camera.AddTransformOp().Set(pose(e)*pose(housing).GetInverse())
                width,height=map(int,e.get('resolution').split());fx,fy=map(float,e.get('focalpixel').split());dx,dy=map(float,e.get('principalpixel').split());f=18.
                camera.CreateFocalLengthAttr(f);camera.CreateHorizontalApertureAttr(f*width/fx);camera.CreateVerticalApertureAttr(f*height/fy)
                camera.CreateHorizontalApertureOffsetAttr(-f*dx/fx);camera.CreateVerticalApertureOffsetAttr(f*dy/fy);camera.CreateClippingRangeAttr(Gf.Vec2f(.005,100))
            else:
                e=parent.find(f"site[@name='{name}_optical']")
                camera=UsdGeom.Xform.Define(stage,camera_path)
                flip=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0),180))
                camera.AddTransformOp().Set(flip*pose(e)*pose(housing).GetInverse())
            guide_path=camera_path+'/OpticalGuide';guide=UsdGeom.Xform.Define(stage,guide_path);guide.CreatePurposeAttr('guide')
            sphere=UsdGeom.Sphere.Define(stage,guide_path+'/OpticalCenter');sphere.CreateRadiusAttr(.001)
            shaft=UsdGeom.Cylinder.Define(stage,guide_path+'/OpticalAxis');shaft.CreateRadiusAttr(.00045);shaft.CreateHeightAttr(.072);shaft.CreateAxisAttr('Z');shaft.AddTranslateOp().Set(Gf.Vec3d(0,0,-.036))
            cone=UsdGeom.Cone.Define(stage,guide_path+'/ForwardArrow');cone.CreateRadiusAttr(.002);cone.CreateHeightAttr(.008);cone.CreateAxisAttr('Z');cone.AddTranslateOp().Set(Gf.Vec3d(0,0,-.076));cone.AddRotateYOp().Set(180)
            # Thin ring marks the front-glass crossing, NOT the optical origin.
            ring=UsdGeom.BasisCurves.Define(stage,guide_path+'/FrontGlassReference')
            ring.CreateTypeAttr('linear');ring.CreateCurveVertexCountsAttr([33]);ring.CreatePointsAttr([Gf.Vec3f(.0018*math.cos(t*2*math.pi/32),.0018*math.sin(t*2*math.pi/32),-.0042) for t in range(33)]);ring.CreateWidthsAttr([.00025])
            UsdShade.MaterialBindingAPI.Apply(guide.GetPrim()).Bind(materials[stream])
            camera.GetPrim().SetDocumentation('D435i '+('RGB' if stream=='rgb' else 'left IR / native depth' if stream=='depth' else 'right IR')+' nominal optical frame; not IR projector; +Z optical forward equals local -Z here.')
            report[view][stream]={'prim':camera_path,'guide':guide_path,'center_housing_m':profile['centers_housing_m'][stream],'color':colors[stream],'axis_length_m':.08,'center_radius_m':.001}
        rgb[view]['optical_guide']=report[view]['rgb']['guide'];rgb[view]['optical_axis_length_m']=.08
        labels=UsdGeom.Xform.Define(stage,root+'/OpticalWindowLabels');labels.CreatePurposeAttr('guide')
        labels.GetPrim().SetDocumentation('Front view: IR2, IR TX (projector, not a camera), IR1/native depth, RGB. The order follows the official D435 CAD and URDF reused by D435i.')
        # Datasheet Fig. 4-7: the projector window is 29 mm from IR1.
        # This labels a front window only, not a projector optical origin.
        for stream,label in [('ir2','IR2'),('projector','IR TX'),('depth','IR1'),('rgb','RGB')]:
            x=(profile['centers_housing_m']['depth'][0]-.029 if stream=='projector'
               else profile['centers_housing_m'][stream][0])
            window_label(stage,str(labels.GetPath())+'/'+stream,label,x,materials[stream],above=view=='right')
        # A reference outline remains visible when covers are hidden for x-ray inspection.
        outline_path=root+'/OpticalHousingOutline';outline=UsdGeom.BasisCurves.Define(stage,outline_path);outline.CreatePurposeAttr('guide');outline.CreateVisibilityAttr('invisible');outline.CreateTypeAttr('linear')
        corners=[Gf.Vec3f(x,y,z) for z in (0,-.02505) for y in (-.0125,.0125) for x in (-.045,.045)]
        edges=[(0,1),(0,2),(1,3),(2,3),(4,5),(4,6),(5,7),(6,7),(0,4),(1,5),(2,6),(3,7)]
        outline.CreateCurveVertexCountsAttr([2]*12);outline.CreatePointsAttr([corners[i] for edge in edges for i in edge]);outline.CreateWidthsAttr([.00035]);outline.CreateDisplayColorAttr([Gf.Vec3f(.7,.7,.7)])
        outline.SetWidthsInterpolation('constant')
        UsdShade.MaterialBindingAPI.Apply(outline.GetPrim()).Bind(materials['outline'])
        h=stage.GetPrimAtPath(root);world=UsdGeom.XformCache().GetLocalToWorldTransform(h)
        # Inspect each wrist from the open side; the palms lie on opposite Y sides.
        eye_local=(.055,.085,.27) if view=='head' else (.025,-.12 if view=='left' else .12,.25)
        target=world.Transform(Gf.Vec3d(0,-.004,.025));eye=world.Transform(Gf.Vec3d(*eye_local));up=world.TransformDir(Gf.Vec3d(0,1,0))
        c=UsdGeom.Camera.Define(stage,'/World/Cameras/optics_'+view);c.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye,target,up).GetInverse());c.CreateFocalLengthAttr(32);c.CreateClippingRangeAttr(Gf.Vec2f(.001,100))
        inspections['optics_'+view]={'prim':str(c.GetPath()),'resolution':[1280,960]}
    return report,inspections
