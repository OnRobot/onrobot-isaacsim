"""Read-only selection and checks for supported two-finger assemblies."""
from pathlib import Path
import math


# The QC split changed these fingerprints, not the finger or joint contract.
# Older normal mounts still undergo every geometry/physics check below.
_LEGACY_NORMAL_QC_HASHES = {
    ('2fg7', 'outward_standard_silicone'): '8304e5c7431b746fa6fa2dfe9d4e23a212cbae7eaaed65263ad60f4c130c7e6d',
    ('2fg7', 'inward_standard_silicone'): 'a31211f51ca179e87f468c9a83e4bd58108c304184bdb124639d3b0fa3eb6bb9',
    ('2fg7', 'outward_standard_aluminum'): 'c9fb816ef62cccb6682bfd11fd4ccb15805f2fbf8245945c61302922191442f7',
    ('2fg7', 'inward_standard_aluminum'): 'e900484b20ef898be990523ce9b6402d28dc8f45e6a91b3b1b26c63ae3bf348f',
    ('2fg14', 'outward_standard_silicone'): '68b4444e1151957f863b7824ff03452e6f9859ba8651c290f15771a949507681',
    ('2fg14', 'inward_standard_silicone'): '317490f8394443f3292906e4b5204d9cbc48fc9047d4928b846e0a6a5617a998',
}


def assembly_asset(model, assembly='outward_standard_silicone', *, repository=None):
    """Return the assembly entry point in this checkout or a staged repository."""
    if model not in ('2fg7', '2fg14'):
        raise ValueError('Choose a supported two-finger model')
    repository = Path(repository) if repository is not None else Path(__file__).resolve().parents[1]
    if assembly == 'outward_standard_silicone':
        return repository / f'assets/onrobot_{model}/simready_usd/onrobot_{model}.usda'
    if assembly == 'inward_standard_silicone':
        return repository / f'assets/assemblies/{model}_inward.usda'
    if model == '2fg7' and assembly in ('outward_standard_aluminum', 'inward_standard_aluminum'):
        mounting = assembly.split('_', 1)[0]
        return repository / f'assets/assemblies/2fg7_aluminum_{mounting}.usda'
    raise ValueError('Unsupported controller assembly for '+model+': '+str(assembly))


def config_for_assembly(model='2fg7', assembly='outward_standard_silicone'):
    """Use model gains with the selected canonical assembly's aperture mapping.

    This selects geometry only. It does not establish force calibration for
    different fingertips or turn inward mounting into an internal grip command.
    """
    if __package__:
        from .two_finger_controller import Config
    else:
        from two_finger_controller import Config
    asset = assembly_asset(model, assembly)
    if assembly == 'outward_standard_silicone':
        return Config.for_model(model)
    from pxr import Usd
    source = Usd.Stage.Open(str(asset))
    root = source.GetDefaultPrim()
    if not root or source.GetCompositionErrors():
        raise ValueError('Could not compose the selected controller assembly')
    aperture = root.GetAttribute('onrobot:externalApertureRange').Get()
    joint = source.GetPrimAtPath(root.GetPath().AppendPath('Physics/finger_stroke'))
    lo = joint.GetAttribute('physics:lowerLimit').Get()
    hi = joint.GetAttribute('physics:upperLimit').Get()
    if (aperture is None or lo is None or hi is None or
            not all(math.isfinite(v) for v in (*aperture, lo, hi)) or
            not 0 <= aperture[0] < aperture[1] or not 0 <= lo < hi or
            not math.isclose(aperture[1]-aperture[0], 2*(hi-lo), abs_tol=1e-8, rel_tol=0.)):
        raise ValueError('Invalid symmetric aperture mapping in the canonical assembly')
    # Round float-authored limits to 10 nm so their representation error does
    # not narrow the metric command endpoints. Feedback keeps its measured value.
    return Config.for_model(model, closed_aperture_m=float(aperture[0]),
                            stroke_min_m=round(lo, 8), stroke_max_m=round(hi, 8))


def validate_configuration(stage, root_path, model, *, mount_joint_path=None,
                           assembly='outward_standard_silicone', engine='physx'):
    """Check composed metadata, joint anchors and body-local contact geometry.

    Compare with the shipped assembly contract. Rigid-body poses and joint state
    are live simulation feedback, so they are deliberately not configuration.
    """
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    if model not in ('2fg7', '2fg14'):
        raise ValueError('Choose a supported two-finger model')
    path = Sdf.Path(root_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError('Use an absolute gripper prim path')
    root = stage.GetPrimAtPath(path)
    asset = assembly_asset(model, assembly)
    if engine == 'newton':
        if assembly != 'outward_standard_silicone':
            raise ValueError('Newton control requires the stock outward silicone assembly')
        asset = asset.with_name(f'onrobot_{model}_newton.usda')
    elif engine != 'physx':
        raise ValueError('Unknown physics engine: '+str(engine))
    reference = Usd.Stage.Open(str(asset))
    expected = reference.GetDefaultPrim()
    actual_hash = root.GetAttribute('onrobot:assemblyHash').Get() if root else None
    legacy_normal = (root and not root.GetVariantSet('RobotSideQC').GetVariantNames()
                     and actual_hash is not None
                     and actual_hash == _LEGACY_NORMAL_QC_HASHES.get((model, assembly)))
    if (not root or not expected or stage.GetCompositionErrors() or reference.GetCompositionErrors()
            or root.GetAssetInfo().get('name') != 'onrobot_'+model
            or not expected.GetAttribute('onrobot:assemblyHash').Get()
            or (actual_hash != expected.GetAttribute('onrobot:assemblyHash').Get() and not legacy_normal)
            or root.GetAttribute('onrobot:assembly').Get() != expected.GetAttribute('onrobot:assembly').Get()
            or root.GetAttribute('onrobot:externalApertureRange').Get() !=
                expected.GetAttribute('onrobot:externalApertureRange').Get()
            or root.GetVariantSet('Physics').GetVariantSelection() != ('mujoco' if engine == 'newton' else 'physx')
            or (engine == 'newton' and root.GetVariantSet('Newton').GetVariantSelection() != 'Enabled')):
        raise ValueError('Select the '+assembly+' assembly for '+model)
    units = UsdGeom.GetStageMetersPerUnit(stage)
    if not math.isfinite(units) or abs(units-1.) > 1e-9:
        raise ValueError('Two-finger control requires stage units in metres')

    def targets(prim, name, base):
        return tuple(str(p.MakeRelativePath(base)) for p in prim.GetRelationship(name).GetTargets())

    def equal(value, wanted):
        if value is None or wanted is None:
            return value is wanted
        if isinstance(wanted, Gf.Quatf):
            a = Gf.Vec4f(value.GetReal(), *value.GetImaginary())
            b = Gf.Vec4f(wanted.GetReal(), *wanted.GetImaginary())
            return Gf.IsClose(a, b, 1e-6) or Gf.IsClose(a, -b, 1e-6)
        if isinstance(wanted, (float, Gf.Vec3f, Gf.Matrix4d)):
            return Gf.IsClose(value, wanted, 1e-6)
        return value == wanted

    # The world anchor may be mounted anywhere. Internal joint frames define
    # the stroke direction and fingertip mounting independently of current q.
    joint_names = ('finger_stroke', 'left_finger_base_joint',
                   'left_fingertip_joint', 'right_fingertip_joint', 'root_joint')
    for name in joint_names:
        joint = stage.GetPrimAtPath(path.AppendPath('Physics/'+name))
        standard = reference.GetPrimAtPath(expected.GetPath().AppendPath('Physics/'+name))
        if not joint or not joint.IsActive() or joint.GetTypeName() != standard.GetTypeName():
            raise ValueError('Missing standard joint: '+name)
        relations = (('physics:body1',) if name == 'root_joint' and mount_joint_path is not None
                     else ('physics:body0', 'physics:body1'))
        for rel in relations:
            if targets(joint, rel, path) != targets(standard, rel, expected.GetPath()):
                raise ValueError('Incompatible joint body: '+name)
        attrs = ('physics:localPos1', 'physics:localRot1')
        if name != 'root_joint':
            attrs += ('physics:localPos0', 'physics:localRot0')
        if name in joint_names[:2]:
            attrs += ('physics:axis', 'physics:lowerLimit', 'physics:upperLimit')
        for attr in attrs:
            if not equal(joint.GetAttribute(attr).Get(), standard.GetAttribute(attr).Get()):
                raise ValueError('Incompatible joint anchor or limits: '+name+' '+attr)
        enabled = joint.GetAttribute('physics:jointEnabled').Get()
        if name == 'root_joint' and mount_joint_path is not None and engine == 'physx':
            if enabled is not False:
                raise ValueError('Mounted assembly must disable its world anchor')
        elif enabled is False:
            raise ValueError('Standard joints must be enabled')
    anchor = stage.GetPrimAtPath(path.AppendPath('Physics/root_joint'))
    if mount_joint_path is None:
        if not anchor.HasAPI(UsdPhysics.ArticulationRootAPI):
            raise ValueError('Missing standard articulation root')
    if mount_joint_path is not None and engine == 'physx':
        def applied_schemas(prim):
            schemas = prim.GetMetadata('apiSchemas')
            return set(schemas.GetAppliedItems()) if schemas else set()
        if ('PhysicsArticulationRootAPI' in applied_schemas(anchor) or
                'PhysicsArticulationRootAPI' not in applied_schemas(root)):
            raise ValueError('Mounted assembly must place its articulation root on the gripper')
        if 'PhysxArticulationAPI' not in applied_schemas(root):
            raise ValueError('Move PhysxArticulationAPI and its settings to the mounted gripper root')
    if mount_joint_path is not None:
        mount_path = Sdf.Path(mount_joint_path)
        if not mount_path.IsAbsolutePath() or not mount_path.IsPrimPath():
            raise ValueError('Use an absolute mount joint path')
        mount_joint = UsdPhysics.FixedJoint(stage.GetPrimAtPath(mount_path))
        if not mount_joint or not mount_joint.GetPrim().IsActive() or mount_joint.GetJointEnabledAttr().Get() is False:
            raise ValueError('Mount must use an enabled fixed joint')
        if engine == 'physx' and not mount_joint.GetExcludeFromArticulationAttr().Get():
            raise ValueError('The PhysX mount must be excluded from the articulation')
        if engine == 'newton' and (mount_path != anchor.GetPath() or mount_joint.GetExcludeFromArticulationAttr().Get()):
            raise ValueError('Connect the external body to the stock Newton root joint')
        body0 = mount_joint.GetBody0Rel().GetTargets()
        body1 = mount_joint.GetBody1Rel().GetTargets()
        if (len(body0) != 1 or body0[0].HasPrefix(path) or
                body1 != [path.AppendPath('Geometry/base_link')]):
            raise ValueError('Mount must connect one body to the standard gripper base')
        mount = stage.GetPrimAtPath(body0[0])
        if (not mount or not mount.IsActive() or not mount.HasAPI(UsdPhysics.RigidBodyAPI) or
                not UsdPhysics.RigidBodyAPI(mount).GetRigidBodyEnabledAttr().Get()):
            raise ValueError('Mount body must be an active, enabled external rigid body')
        if engine == 'newton':
            # A weld between two moving bodies is not a valid articulation root.
            if anchor.HasAPI(UsdPhysics.ArticulationRootAPI):
                raise ValueError('Put the Newton articulation root on the external assembly, not the tool weld')
            host=mount
            while not host.IsPseudoRoot() and not host.HasAPI(UsdPhysics.ArticulationRootAPI):
                host=host.GetParent()
            if host.IsPseudoRoot():
                raise ValueError('The declared mount must belong to a rooted external assembly')
    follower = stage.GetPrimAtPath(path.AppendPath('Physics/left_finger_base_joint'))
    prefix = 'physxMimicJoint:rotX:'
    schemas = follower.GetMetadata('apiSchemas')
    if engine == 'newton':
        coupled = (schemas and 'NewtonMimicAPI' in schemas.GetAppliedItems() and
                   targets(follower, 'newton:mimicJoint', path) == ('Physics/finger_stroke',) and
                   follower.GetAttribute('newton:mimicCoef1').Get() == 1 and
                   follower.GetAttribute('newton:mimicCoef0').Get() == 0)
    else:
        coupled = (schemas and 'PhysxMimicJointAPI:rotX' in schemas.GetAppliedItems() and
                   targets(follower, prefix+'referenceJoint', path) == ('Physics/finger_stroke',) and
                   follower.GetAttribute(prefix+'gearing').Get() == -1 and
                   follower.GetAttribute(prefix+'offset').Get() == 0)
    if not coupled:
        raise ValueError('Expected the standard one-to-one finger coupling')

    def static_value(attribute):
        if attribute and attribute.GetNumTimeSamples():
            raise ValueError('Time-varying fingertip configuration is unsupported: '+str(attribute.GetPath()))
        return attribute.Get()

    def physics_properties(prim):
        # Include added physics properties, including compliance and cooking
        # options. A list of just the familiar names can miss an override.
        return {attr.GetName(): static_value(attr) for attr in prim.GetAttributes()
                if attr.GetName().startswith(('physics:', 'physx'))
                and not attr.GetName().startswith('physxContactReport:')}

    def physics_schemas(prim):
        schemas = prim.GetMetadata('apiSchemas')
        # Sensors can add reporting without changing contact response.
        return tuple(sorted(name for name in schemas.GetAppliedItems()
                            if name.startswith(('Physics', 'Physx'))
                            and name != 'PhysxContactReportAPI')) if schemas else ()

    def contact_material(prim):
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')
        if not material:
            return None
        # Compare effective properties, not binding paths: the same assembly
        # may be referenced under a different enclosing prim.
        prim = material.GetPrim()
        return physics_schemas(prim), physics_properties(prim)

    def collisions(body):
        result = {}
        for prim in Usd.PrimRange(body, Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            # Accumulate only transforms below the body, never its live pose.
            transform = Gf.Matrix4d(1.)
            node = prim
            while node != body:
                xf = UsdGeom.Xformable(node)
                if xf:
                    if xf.GetResetXformStack():
                        raise ValueError('Contact geometry must inherit its fingertip transform')
                    for op in xf.GetOrderedXformOps():
                        static_value(op.GetAttr())
                    transform = transform * xf.GetLocalTransformation()
                node = node.GetParent()
            shape = tuple(static_value(prim.GetAttribute(n)) for n in (
                'points', 'faceVertexCounts', 'faceVertexIndices', 'size', 'radius', 'height', 'axis'))
            result[str(prim.GetPath().MakeRelativePath(body.GetPath()))] = (
                prim.GetTypeName(), prim.GetAttribute('physics:collisionEnabled').Get(), transform, shape,
                physics_schemas(prim), physics_properties(prim), contact_material(prim))
        return result

    rigid_animation = {getattr(UsdGeom.XformOp, 'Type'+name) for name in (
        'Translate', 'TranslateX', 'TranslateY', 'TranslateZ', 'Orient',
        'RotateX', 'RotateY', 'RotateZ', 'RotateXYZ', 'RotateXZY', 'RotateYXZ',
        'RotateYZX', 'RotateZXY', 'RotateZYX') if hasattr(UsdGeom.XformOp, 'Type'+name)}
    for name in ('base_link', 'left_finger_base_link', 'right_finger_base_link',
                 'left_fingertip_link', 'right_fingertip_link'):
        body = stage.GetPrimAtPath(path.AppendPath('Geometry/'+name))
        if (not body or not body.IsActive() or not body.HasAPI(UsdPhysics.RigidBodyAPI)
                or body.GetAttribute('physics:rigidBodyEnabled').Get() is False):
            raise ValueError('Missing standard rigid body: '+name)
        if UsdPhysics.RigidBodyAPI(body).GetKinematicEnabledAttr().Get():
            raise ValueError('Gripper bodies must be dynamic: '+name)
        # Every operation must preserve lengths. Checking only a few composed
        # poses can miss deformation between keys, for example a rotation
        # between a nonuniform scale and its inverse. Translation and rotation
        # ops remain rigid when interpolated; scale and matrix animation do not.
        node = body
        while node and not node.IsPseudoRoot():
            xf = UsdGeom.Xformable(node)
            if xf:
                for op in xf.GetOrderedXformOps():
                    samples = op.GetAttr().GetTimeSamples()
                    if samples and op.GetOpType() not in rigid_animation:
                        raise ValueError('Animated scale or matrix transforms are unsupported; use translation and rotation ops')
                    for time in (Usd.TimeCode.Default(), *samples):
                        tf = op.GetOpTransform(time)
                        axes = [tf.TransformDir(Gf.Vec3d(*(1. if i == j else 0. for i in range(3)))) for j in range(3)]
                        if (any(not math.isfinite(tf[i, j]) for i in range(4) for j in range(4))
                                or any(abs(tf[i, 3]-(1. if i == 3 else 0.)) > 1e-12 for i in range(4))
                                or abs(tf.GetDeterminant()-1.) > 1e-5
                                or any(not math.isfinite(Gf.Dot(a, b)) or
                                       abs(Gf.Dot(a, b)-(1. if i == j else 0.)) > 1e-5
                                       for i, a in enumerate(axes) for j, b in enumerate(axes))):
                            raise ValueError('Scaled gripper geometry is unsupported')
            node = node.GetParent()
        if 'fingertip' not in name:
            continue
        standard = reference.GetPrimAtPath(expected.GetPath().AppendPath('Geometry/'+name))
        if (body.HasAPI(UsdPhysics.MassAPI) != standard.HasAPI(UsdPhysics.MassAPI) or
                any(static_value(body.GetAttribute(attr)) != static_value(standard.GetAttribute(attr))
                    for attr in ('physics:mass', 'physics:density', 'physics:centerOfMass',
                                 'physics:diagonalInertia', 'physics:principalAxes'))):
            raise ValueError('Incompatible fingertip mass properties: '+name)
        wanted = collisions(standard)
        actual = collisions(body)
        if not wanted or actual.keys() != wanted.keys():
            raise ValueError('Incompatible fingertip collision geometry')
        for key, (kind, enabled, transform, shape, schemas, properties, material) in actual.items():
            wkind, wenabled, wtransform, wshape, wschemas, wproperties, wmaterial = wanted[key]
            if (kind != wkind or enabled != wenabled or not equal(transform, wtransform)
                    or any(not equal(a, b) for a, b in zip(shape, wshape))
                    or schemas != wschemas or properties != wproperties or material != wmaterial):
                raise ValueError('Incompatible fingertip collision geometry: '+key)


def validate_articulation(stage, articulation_path, model, *, mount_joint_path=None,
                          assembly='outward_standard_silicone'):
    """Validate a standard root joint or an explicitly mounted articulation."""
    from pxr import Sdf
    path = Sdf.Path(articulation_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError('Use an absolute articulation prim path')
    if mount_joint_path is None:
        if not articulation_path.endswith('/Physics/root_joint'):
            raise ValueError('Use the articulation path ending in /Physics/root_joint')
        root = path.GetParentPath().GetParentPath()
    else:
        root = path
    validate_configuration(stage, root, model, mount_joint_path=mount_joint_path, assembly=assembly)
