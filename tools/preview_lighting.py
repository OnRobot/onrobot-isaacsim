"""Scene lights for inspecting small silver tools without changing their materials."""


def add_preview_lighting(stage, center, radius, *, path='/Lighting', style='studio'):
    """Add a reproducible light setup in a new scene; leave exposure unchanged."""
    from pxr import Gf, UsdGeom, UsdLux
    if style not in ('baseline', 'studio'):
        raise ValueError('Lighting must be baseline or studio')
    if stage.GetPrimAtPath(path):
        raise ValueError('Lighting path already exists: ' + path)
    dome = UsdLux.DomeLight.Define(stage, path + '/Fill')
    dome.CreateIntensityAttr(400. if style == 'baseline' else 220.)
    if style == 'baseline':
        key = UsdLux.DistantLight.Define(stage, path + '/Key')
        key.CreateIntensityAttr(1000.)
        UsdGeom.Xformable(key).AddRotateXYZOp().Set((30., -35., -30.))
        return
    # Large rectangles provide visible reflection bands on curved aluminum.
    # These are scene lights, not part of the portable gripper asset.
    for index, (direction, intensity, width) in enumerate((
            ((2, -1, -.5), 6000., .9), ((-2, -2, -1), 4000., 1.8))):
        light = UsdLux.RectLight.Define(stage, f'{path}/Panel{index}')
        light.CreateIntensityAttr(intensity)
        light.CreateWidthAttr(radius * width)
        light.CreateHeightAttr(radius * 4.)
        eye = center + Gf.Vec3d(*direction).GetNormalized() * radius * 2.5
        UsdGeom.Xformable(light).MakeMatrixXform().Set(
            Gf.Matrix4d().SetLookAt(eye, center, Gf.Vec3d(0, 0, -1)).GetInverse())
