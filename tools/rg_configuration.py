"""Select a supported RG assembly and check its composed X-tip geometry."""
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import struct

if __package__:
    from .quick_changer import select_robot_side_qc
    from .rg_controller import Config
else:
    from quick_changer import select_robot_side_qc
    from rg_controller import Config

# Resolved configuration identifiers for the two supported X assemblies.
_X_ASSEMBLY_HASH = {
    'rg2': '98306afa40369e5c6895374c104805d0f71d40293b3b3950088d821e15791112',
    'rg6': '73fa695f43c68ee7c4f9a6eaf9feef6cf6bf3d24df5704a2d6e6c1c7f36cbe7b',
}
_REPOSITORY = Path(__file__).resolve().parents[1]


def assembly_asset(model, fingertip='standard_rubber', repository=None):
    """Return the selected assembly entry point in the requested repository."""
    if model not in ('rg2', 'rg6'):
        raise ValueError('Choose rg2 or rg6')
    base = Path(repository) if repository is not None else Path(__file__).resolve().parents[1]
    if fingertip == 'standard_rubber':
        return base / f'assets/onrobot_{model}/simready_usd/onrobot_{model}.usda'
    if fingertip == 'x_shape':
        return base / f'assets/assemblies/{model}_x_inward.usda'
    raise ValueError('Choose standard_rubber or x_shape fingertips')


def _static(attr):
    if attr and (attr.GetNumTimeSamples() or attr.GetConnections()):
        raise ValueError(f'Expected a static configuration value at {attr.GetPath()}')
    return attr.Get()


def _canonical_x(config):
    from pxr import Usd
    reference = Usd.Stage.Open(str(assembly_asset(config.model, 'x_shape')))
    root = reference.GetDefaultPrim()
    if (not root or reference.GetCompositionErrors() or
            any(layer.dirty for layer in reference.GetUsedLayers())):
        raise ValueError('Expected the unmodified canonical RG X-tip assembly')
    # A saved local edit is no longer dirty. Check file bytes against the
    # existing asset manifest before using this installation as the reference.
    try:
        files = json.loads((_REPOSITORY / 'asset_manifest.json').read_text())['files']
        for layer in reference.GetUsedLayers():
            if layer.anonymous:
                continue
            path = Path(layer.realPath).absolute()
            # Look up the requested layer name, not a possible symlink target.
            # RG6 bytes under an RG2 filename must not validate as RG6.
            key = path.relative_to(_REPOSITORY.absolute()).as_posix()
            if hashlib.sha256(path.read_bytes()).hexdigest() != files.get(key):
                raise ValueError('RG X-tip reference file does not match the asset manifest: '+key)
    except (OSError, KeyError, TypeError, json.JSONDecodeError) as error:
        raise ValueError('A matching asset manifest is required for RG X-tip control') from error
    return reference


def _check_mapping(root, config):
    from pxr import Gf, UsdGeom, UsdPhysics
    if (not root or not root.IsActive() or
            root.GetAssetInfo().get('name') != 'onrobot_'+config.model or
            root.GetVariantSet('Physics').GetVariantSelection() != config.physics_variant or
            UsdGeom.GetStageMetersPerUnit(root.GetStage()) != 1. or
            UsdPhysics.GetStageKilogramsPerUnit(root.GetStage()) != 1. or
            _static(root.GetAttribute('onrobot:assembly')) != config.model+'_x_inward' or
            _static(root.GetAttribute('onrobot:assemblyHash')) != _X_ASSEMBLY_HASH[config.model]):
        raise ValueError(f'Expected the {config.model} X-tip assembly in metres and kilograms')
    joint = root.GetPrimAtPath('Physics/finger_joint')
    if not joint:
        raise ValueError('Missing RG leader joint')
    lo = _static(joint.GetAttribute('physics:lowerLimit'))
    hi = _static(joint.GetAttribute('physics:upperLimit'))
    # USD stores degrees as binary32. Accept the decimal default and its
    # authored float representation without applying a feedback tolerance.
    def usd_degrees(radians):
        return struct.unpack('f', struct.pack('f', math.degrees(radians)))[0]
    if (lo, hi) != (usd_degrees(config.joint_lower_rad), usd_degrees(config.joint_upper_rad)):
        raise ValueError('RG X-tip configuration does not match the authored joint limits')
    limits = _static(root.GetAttribute('onrobot:externalApertureRange'))
    gaps = tuple(round(config.aperture(math.radians(q)), 8) for q in (lo, hi))
    if limits != Gf.Vec2d(*gaps) or gaps != (0., config.maximum_aperture_m):
        raise ValueError('RG X-tip aperture range does not match its joint limits')
    return math.radians(hi)


def config_for_assembly(model='rg2', fingertip='standard_rubber'):
    """Use the model's motion parameters and the selected fingertip mapping."""
    config = Config(model=model, fingertip=fingertip)
    if fingertip == 'standard_rubber':
        return config
    reference = _canonical_x(config)
    root = reference.GetDefaultPrim()
    upper = _check_mapping(root, config)
    return replace(config, joint_upper_rad=upper)


def _rigid_ops(prim):
    from pxr import Gf, Usd, UsdGeom
    xf = UsdGeom.Xformable(prim)
    if not xf:
        return
    _static(xf.GetXformOpOrderAttr())
    for op in xf.GetOrderedXformOps():
        samples = op.GetAttr().GetTimeSamples()
        kind = op.GetOpTypeToken(op.GetOpType())
        if samples and not kind.startswith(('translate', 'rotate', 'orient')):
            raise ValueError(f'Animated scale or matrix at {prim.GetPath()}')
        for time in (Usd.TimeCode.Default(), *samples):
            matrix = op.GetOpTransform(time)
            rotation = matrix.ExtractRotationMatrix()
            if (not all(math.isfinite(v) for row in matrix for v in row) or
                    matrix.GetColumn(3) != Gf.Vec4d(0, 0, 0, 1) or rotation.GetDeterminant() <= 0 or
                    not Gf.IsClose(rotation * rotation.GetTranspose(), Gf.Matrix3d(1), 1e-6)):
                raise ValueError(f'Non-rigid gripper transform at {prim.GetPath()}')


def _physics(prim):
    # Read composed metadata directly: offline USD need not register PhysX.
    metadata = prim.GetMetadata('apiSchemas')
    schemas = frozenset(s for s in metadata.GetAppliedItems() if s.startswith(('Physics', 'Physx'))
                        and s != 'PhysxContactReportAPI') if metadata else frozenset()
    attrs = {a.GetName(): _static(a) for a in prim.GetAttributes()
             if a.GetName().startswith(('physics:', 'physx')) and
             not a.GetName().startswith('physxContactReport:')}
    return schemas, attrs


def _contact_mesh(prim):
    from pxr import UsdGeom, UsdShade
    mesh = UsdGeom.Mesh(prim)
    if not mesh or mesh.GetResetXformStack():
        raise ValueError('Expected a body-local RG X-tip mesh')
    _rigid_ops(prim)
    for op in mesh.GetOrderedXformOps():
        _static(op.GetAttr())
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')
    if not material:
        raise ValueError('Missing X-tip physics material')
    contact = _physics(material.GetPrim())
    for subset in UsdGeom.Subset.GetAllGeomSubsets(mesh):
        bound, _ = UsdShade.MaterialBindingAPI(subset.GetPrim()).ComputeBoundMaterial('physics')
        if not bound or _physics(bound.GetPrim()) != contact:
            raise ValueError('Incompatible material on RG X-tip mesh faces')
    geometry = tuple(_static(prim.GetAttribute(name)) for name in (
        'points', 'velocities', 'accelerations', 'faceVertexCounts', 'faceVertexIndices',
        'holeIndices', 'orientation', 'subdivisionScheme'))
    return mesh.GetLocalTransformation(), geometry, _physics(prim), contact


def _relative_targets(prim, rel, root):
    return tuple(p.MakeRelativePath(root.GetPath()) for p in prim.GetRelationship(rel).GetTargets())


def _mimic(prim, root):
    metadata = prim.GetMetadata('apiSchemas')
    schemas = tuple(s for s in metadata.GetAppliedItems()
                    if s.startswith('PhysxMimicJointAPI:')) if metadata else ()
    attrs = {a.GetName(): _static(a) for a in prim.GetAttributes()
             if a.GetName().startswith('physxMimicJoint:')}
    refs = {r.GetName(): _relative_targets(prim, r.GetName(), root) for r in prim.GetRelationships()
            if r.GetName().startswith('physxMimicJoint:')}
    return schemas, attrs, refs


def _drives(prim):
    schemas = frozenset(s for s in prim.GetAppliedSchemas() if s.startswith('PhysicsDriveAPI:'))
    attrs = {a.GetName(): _static(a) for a in prim.GetAttributes() if a.GetName().startswith('drive:')}
    # The controller replaces static leader targets, gains and effort limits.
    # No animated/connected property or additional follower drive may compete.
    if prim.GetName() == 'finger_joint':
        attrs = {name: value for name, value in attrs.items() if name.endswith(':type')}
    return schemas, attrs


def _body_settings(prim):
    # RigidPrim can apply PhysxRigidBodyAPI without changing its settings.
    # Compare authored overrides, not the defaults exposed by that API.
    settings = {a.GetName(): _static(a) for a in prim.GetAttributes()
                if a.GetName().startswith('physxRigidBody:') and
                (a.HasAuthoredValueOpinion() or a.GetConnections())}
    # Native contact-sensor setup keeps its body awake. This does not change
    # the contact impulse limit, mass or friction. Animated values still fail.
    if settings.get('physxRigidBody:sleepThreshold') == 0.:
        del settings['physxRigidBody:sleepThreshold']
    return settings


def _mechanism(root):
    from pxr import Usd, UsdPhysics
    bodies, joints, colliders = {}, {}, set()
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        path = prim.GetPath().MakeRelativePath(root.GetPath())
        if prim.IsA(UsdPhysics.Joint):
            joints[path] = prim
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[path] = prim
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            colliders.add(path)
    return bodies, joints, colliders


def validate_configuration(stage, root_path, config):
    """Verify the composed X-tip mechanism before taking command ownership."""
    from pxr import Sdf, Usd, UsdPhysics
    if not isinstance(config, Config) or config.fingertip != 'x_shape':
        raise ValueError('Expected an RG X-tip configuration')
    path = Sdf.Path(root_path)
    if not stage or not path.IsAbsolutePath() or not path.IsPrimPath() or stage.GetCompositionErrors():
        raise ValueError('Expected an absolute gripper prim path on a composed stage')
    reference = _canonical_x(config)
    expected = reference.GetDefaultPrim()
    root = stage.GetPrimAtPath(path)
    _check_mapping(root, config)
    qc = root.GetVariantSet('RobotSideQC')
    choice = qc.GetVariantSelection()
    if choice in ('normal', 'tool_only'):
        included = choice == 'normal'
        with Usd.EditContext(reference, reference.GetSessionLayer()):
            select_robot_side_qc(expected, included)
        base = root.GetPrimAtPath('Geometry/base_link')
        expected_base = expected.GetPrimAtPath('Geometry/base_link')
        receiver = base.GetChild('robot_side_qc') if base else None
        if (not receiver or receiver.IsActive() != included or
                any(_static(base.GetAttribute('physics:'+name)) !=
                    _static(expected_base.GetAttribute('physics:'+name))
                    for name in ('mass', 'centerOfMass', 'diagonalInertia', 'principalAxes'))):
            raise ValueError('RG Quick Changer geometry and mass properties must agree')
    bodies, joints, colliders = _mechanism(root)
    ref_bodies, ref_joints, ref_colliders = _mechanism(expected)
    if (config.model in ('rg2', 'rg6') and not choice and not qc.GetVariantNames() and
            expected.GetVariantSet('RobotSideQC').GetVariantNames()):
        # The pre-split RG X assets use the same finger assembly and one
        # combined base collider. It remains usable with its normal mount.
        base = Sdf.Path('Geometry/base_link')
        ref_colliders = {p for p in ref_colliders if not p.HasPrefix(base)}
        legacy = {'rg2': 'base_link/geo_10_1', 'rg6': 'base_link_1/base_link_1'}
        ref_colliders.add(base.AppendPath(legacy[config.model]))
    if bodies.keys() != ref_bodies.keys() or joints.keys() != ref_joints.keys() or colliders != ref_colliders:
        raise ValueError('RG X-tip bodies, colliders or joints differ from the canonical assembly')
    base_path = Sdf.Path('Geometry/base_link')
    for collider in colliders:
        if (collider.HasPrefix(base_path) and
                _static(root.GetPrimAtPath(collider).GetAttribute('physics:collisionEnabled')) is not True):
            raise ValueError(f'Expected an enabled Quick Changer/base collider at {collider}')

    for path, joint in joints.items():
        standard = ref_joints[path]
        attrs = ('physics:localPos1', 'physics:localRot1')
        rels = ('physics:body1',)
        # The scene owns the world-side mount frame and can disable its anchor.
        if joint.GetName() != 'root_joint':
            attrs += ('physics:jointEnabled', 'physics:localPos0', 'physics:localRot0',
                      'physics:axis', 'physics:lowerLimit', 'physics:upperLimit',
                      'physics:excludeFromArticulation', 'physics:collisionEnabled',
                      'physics:breakForce', 'physics:breakTorque')
            rels += ('physics:body0',)
        if (joint.GetTypeName() != standard.GetTypeName() or
                _mimic(joint, root) != _mimic(standard, expected) or
                _drives(joint) != _drives(standard) or
                any(_static(joint.GetAttribute(a)) != _static(standard.GetAttribute(a)) for a in attrs) or
                any(_relative_targets(joint, r, root) != _relative_targets(standard, r, expected)
                    for r in rels)):
            raise ValueError(f'Incompatible RG joint {path}')

    checked = set()
    for path, body in bodies.items():
        node = body
        while not node.IsPseudoRoot() and node not in checked:
            _rigid_ops(node)
            checked.add(node)
            node = node.GetParent()
        if (body.GetTypeName() != ref_bodies[path].GetTypeName() or
                not _static(body.GetAttribute('physics:rigidBodyEnabled')) or
                _static(body.GetAttribute('physics:kinematicEnabled')) is not False):
            raise ValueError(f'Expected an enabled dynamic body at {path}')
        if body.GetName() not in ('left_finger_tip_link', 'right_finger_tip_link'):
            continue
        standard = ref_bodies[path]
        settings,reference_settings = _body_settings(body),_body_settings(standard)
        if settings != reference_settings:
            raise ValueError(f'Incompatible fingertip body settings at {path}: '
                             f'{settings!r}; expected {reference_settings!r}')
        if any(p.GetName().startswith('fingertip_standard_link') for p in body.GetChildren()):
            raise ValueError(f'Standard fingertip is active alongside the X tip at {path}')
        if (not body.HasAPI(UsdPhysics.MassAPI) or any(
                _static(body.GetAttribute(a)) != _static(standard.GetAttribute(a)) for a in
                ('physics:mass', 'physics:centerOfMass', 'physics:diagonalInertia',
                 'physics:principalAxes', 'physics:density'))):
            raise ValueError(f'Incompatible fingertip mass properties at {path}')
        if (_relative_targets(body, 'physics:filteredPairs', root) !=
                _relative_targets(standard, 'physics:filteredPairs', expected) or
                body.HasAPI(UsdPhysics.FilteredPairsAPI) != standard.HasAPI(UsdPhysics.FilteredPairsAPI)):
            raise ValueError(f'Incompatible fingertip collision filtering at {path}')
        if _contact_mesh(body.GetChild('assembly_tip')) != _contact_mesh(standard.GetChild('assembly_tip')):
            raise ValueError(f'Incompatible fingertip collision geometry or material at {path}')
