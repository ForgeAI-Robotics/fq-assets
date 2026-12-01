"""Replace importer-only MDL defaults with equivalent portable USD shaders."""
from pxr import UsdShade, Sdf, Gf


def convert_importer_defaults(stage):
    converted = []
    for prim in list(stage.Traverse()):
        attr = prim.GetAttribute('info:mdl:sourceAsset')
        if not attr or not attr.Get():
            continue
        color_attr = prim.GetAttribute('inputs:diffuse_color_constant')
        color = color_attr.Get() if color_attr else Gf.Vec3f(1)
        for prop in list(prim.GetProperties()):
            if prop.GetName().startswith('info:mdl:') or prop.GetName() == 'outputs:out':
                prim.RemoveProperty(prop.GetName())
        shader = UsdShade.Shader(prim)
        shader.CreateImplementationSourceAttr().Set('id')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.45)
        material = UsdShade.Material(prim.GetParent())
        assert material, prim.GetPath()
        for prop in list(material.GetPrim().GetProperties()):
            if prop.GetName().startswith('outputs:mdl:'):
                material.GetPrim().RemoveProperty(prop.GetName())
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        converted.append(str(prim.GetPath()))
    return converted
