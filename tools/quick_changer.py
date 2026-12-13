"""Select a tool's removable robot-side Quick Changer without moving its frame."""


def _reference_mount(tool, choice, reference_asset):
    """Compose the defining asset without scene-local overrides."""
    from pxr import Usd
    if reference_asset is not None:
        reference = Usd.Stage.Open(str(reference_asset))
        expected = reference.GetDefaultPrim()
    else:
        # The weakest complete definition belongs to the asset, not to a
        # stronger scene variant that can override its mass and geometry.
        definition = next((spec for spec in reversed(tool.GetPrimStack())
                           if 'RobotSideQC' in spec.variantSets and
                           {'normal', 'tool_only'} <=
                           set(spec.variantSets['RobotSideQC'].variants.keys())), None)
        if definition is None:
            raise ValueError('The asset is missing its Quick Changer definition')
        reference = Usd.Stage.Open(definition.layer)
        expected = reference.GetPrimAtPath(definition.path)
    if not expected:
        raise ValueError('The asset is missing its Quick Changer root')
    with Usd.EditContext(reference, reference.GetSessionLayer()):
        for name, selection in tool.GetVariantSets().GetAllVariantSelections().items():
            variants = expected.GetVariantSet(name)
            if selection in variants.GetVariantNames():
                variants.SetVariantSelection(selection)
        expected.GetVariantSet('RobotSideQC').SetVariantSelection(choice)
    if reference.GetCompositionErrors():
        raise ValueError('Could not compose the Quick Changer reference asset')
    return reference, expected


def _mount_geometry(root):
    """Read the fixed base geometry and collider settings, in the tool frame."""
    from pxr import Usd, UsdGeom, UsdPhysics
    base = root.GetPrimAtPath('Geometry/base_link')
    if not base:
        raise ValueError('The asset is missing its Quick Changer base')
    geometry = {}
    transforms = UsdGeom.XformCache()
    for prim in Usd.PrimRange(base, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Imageable):
            continue
        xform = UsdGeom.Xformable(prim)
        image = UsdGeom.Imageable(prim)
        if ((xform and xform.TransformMightBeTimeVarying())
                or image.GetVisibilityAttr().ValueMightBeTimeVarying()):
            raise ValueError('Expected static Quick Changer geometry')
        if not prim.IsA(UsdGeom.Gprim):
            continue
        collision = prim.HasAPI(UsdPhysics.CollisionAPI)
        enabled = prim.GetAttribute('physics:collisionEnabled')
        if collision and (enabled.GetNumTimeSamples() or enabled.GetConnections()):
            raise ValueError('Expected a static Quick Changer collider')
        mesh = UsdGeom.Mesh(prim)
        topology = ()
        if mesh:
            attrs = (mesh.GetPointsAttr(), mesh.GetFaceVertexCountsAttr(), mesh.GetFaceVertexIndicesAttr())
            if any(attr.GetNumTimeSamples() or attr.GetConnections() for attr in attrs):
                raise ValueError('Expected static Quick Changer mesh geometry')
            topology = tuple(attr.Get() for attr in attrs)
        schemas = tuple(sorted(name for name in prim.GetPrimTypeInfo().GetAppliedAPISchemas()
                               if name.startswith(('Physics', 'Physx', 'Newton', 'Mjc'))))
        path = prim.GetPath().MakeRelativePath(base.GetPath())
        purpose = image.ComputePurpose()
        # Nonstock finger assemblies omit these stock grasp guides. Neither is part of the mount.
        if (purpose == UsdGeom.Tokens.guide and not collision and not schemas
                and prim.IsA(UsdGeom.BasisCurves)
                and str(path) in ('grasp_site/gripper_forward_axis', 'grasp_site/gripper_grip_line')):
            continue
        geometry[path] = (
            prim.GetTypeName(), transforms.ComputeRelativeTransform(prim, root),
            image.ComputeVisibility(), purpose, collision,
            enabled.Get(), schemas, prim.GetAttribute('physics:approximation').Get(), topology)
    return geometry


def select_robot_side_qc(tool, included=True, *, reference_asset=None):
    """Keep the default assembly, or remove its receiver, collisions and mass.

    Older assets without this variant remain usable with their normal assembly.
    Removing the receiver requires a compatible asset; it is never approximated
    by hiding the complete base or by moving the gripper.
    """
    if not isinstance(included, bool):
        raise ValueError('robot_side_qc must be true or false')
    if not tool:
        raise ValueError('The gripper prim is missing')
    variants = tool.GetVariantSet('RobotSideQC')
    choices = set(variants.GetVariantNames())
    if not choices and included:
        return
    if not {'normal', 'tool_only'} <= choices:
        raise ValueError('This asset does not support removing the robot-side Quick Changer')
    choice = 'normal' if included else 'tool_only'
    edit = tool.GetStage().GetEditTarget()
    layer = edit.GetLayer()
    path = edit.MapToSpecPath(tool.GetPath())
    spec = layer.GetPrimAtPath(path)
    previous = spec.variantSelections.get('RobotSideQC') if spec else None
    absent = []
    parent = path
    while parent and not parent.IsAbsoluteRootPath() and not layer.GetPrimAtPath(parent):
        absent.append(parent)
        parent = parent.GetParentPath()

    def restore():
        spec = layer.GetPrimAtPath(path)
        if spec:
            if previous is None:
                if 'RobotSideQC' in spec.variantSelections:
                    del spec.variantSelections['RobotSideQC']
            else:
                spec.variantSelections['RobotSideQC'] = previous
        for parent in absent:
            spec = layer.GetPrimAtPath(parent)
            if spec:
                layer.ScheduleRemoveIfInert(spec)

    try:
        selected = variants.SetVariantSelection(choice)
        if not selected or variants.GetVariantSelection() != choice:
            raise ValueError('A stronger USD layer prevents the requested Quick Changer selection')
        base = tool.GetStage().GetPrimAtPath(tool.GetPath().AppendPath('Geometry/base_link'))
        receiver = tool.GetStage().GetPrimAtPath(base.GetPath().AppendChild('robot_side_qc')) if base else None
        if not receiver or receiver.IsActive() != included:
            raise ValueError('A stronger USD layer overrides the Quick Changer geometry selection')
        reference, expected = _reference_mount(tool, choice, reference_asset)
        expected_base = expected.GetPrimAtPath('Geometry/base_link')
        from pxr import UsdPhysics
        if base.HasAPI(UsdPhysics.MassAPI) != expected_base.HasAPI(UsdPhysics.MassAPI):
            raise ValueError('A stronger USD layer overrides the Quick Changer mass API')
        for name in ('mass', 'centerOfMass', 'diagonalInertia', 'principalAxes'):
            attribute = base.GetAttribute('physics:'+name)
            value = expected_base.GetAttribute('physics:'+name).Get()
            if value is None:
                raise ValueError('The asset is missing Quick Changer mass properties: '+name)
            if attribute.GetNumTimeSamples() or attribute.GetConnections() or attribute.Get() != value:
                raise ValueError('A stronger USD layer overrides the Quick Changer mass properties: '+name)
        if _mount_geometry(tool) != _mount_geometry(expected):
            raise ValueError('A stronger USD layer overrides the Quick Changer geometry or colliders')
    except Exception:
        restore()
        raise
