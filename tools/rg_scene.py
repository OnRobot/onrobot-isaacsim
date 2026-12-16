"""Local scene used by the RG controller demonstration."""
from pathlib import Path
import math

if __package__:
    from .quick_changer import select_robot_side_qc
else:
    from quick_changer import select_robot_side_qc


def scene_config(asset, model='rg2', fingertip='standard_rubber', *, robot_side_qc=True):
    """Check local input without replacing a scene or starting physics."""
    from pxr import Usd, UsdGeom
    if __package__:
        from .rg_controller import Config
    else:
        from rg_controller import Config
    asset=Path(asset).resolve()
    if model not in ('rg2', 'rg6') or not asset.is_file():
        raise ValueError('Choose a local RG2 or RG6 asset')
    if fingertip not in ('standard_rubber', 'x_shape'):
        raise ValueError('Choose standard_rubber or x_shape fingertips')
    source=Usd.Stage.Open(str(asset))
    root=source.GetDefaultPrim()
    if not root or source.GetCompositionErrors():
        raise ValueError('Could not compose the selected RG asset')
    with Usd.EditContext(source, source.GetSessionLayer()):
        select_robot_side_qc(root, robot_side_qc)
    def check_unplaced_root():
        # Even an unused op can conflict with the fixture's type/precision.
        if (UsdGeom.Xformable(root).GetOrderedXformOps() or
                any(a.GetName().startswith('xformOp:') for a in root.GetAttributes())):
            raise ValueError('The standalone RG scene requires an unplaced asset root; '
                             'use IsaacRgController directly for a mounted or placed gripper')
    if fingertip == 'x_shape':
        check_unplaced_root()
        if __package__:
            from .rg_configuration import config_for_assembly, validate_configuration
        else:
            from rg_configuration import config_for_assembly, validate_configuration
        config=config_for_assembly(model, fingertip)
        validate_configuration(source, root.GetPath(), config)
        return config
    if (root.GetAssetInfo().get('name') != 'onrobot_'+model or
            root.GetAttribute('onrobot:assembly').Get()):
        raise ValueError('Select the matching standard RG asset, without fingertip or extension assemblies')
    # A wrapper can select Physics=none. Inspect the demo's intended variant in
    # this disposable session layer, never by modifying the input asset.
    with Usd.EditContext(source, source.GetSessionLayer()):
        root.GetVariantSet('Physics').SetVariantSelection('physx_parallel_grip')
    check_unplaced_root()
    joint=root.GetChild('Physics').GetChild('finger_joint')
    upper=joint.GetAttribute('physics:upperLimit').Get() if joint else None
    if upper is None or source.GetCompositionErrors():
        raise ValueError('The RG leader joint is missing')
    return Config(model=model, joint_upper_rad=math.radians(upper))


def _place_newton_fingers(stage, root):
    """Isaac Newton initializes hinges from the USD body transforms, not joint state."""
    from pxr import Gf, UsdGeom, UsdPhysics
    geometry = stage.GetPrimAtPath(root+'/Geometry')
    trunk = geometry.GetChild('body_link')
    by_parent = {}
    for prim in stage.GetPrimAtPath(root+'/Physics').GetChildren():
        joint = UsdPhysics.Joint(prim)
        if joint:
            parents = joint.GetBody0Rel().GetTargets()
            if len(parents) == 1:
                by_parent.setdefault(parents[0], []).append(joint)

    def frame(pos, rot):
        t = Gf.Matrix4d().SetRotate(Gf.Quatd(rot.Get()).GetNormalized())
        t.SetTranslateOnly(Gf.Vec3d(pos.Get()))
        return t

    # All stock RG link transforms are relative to the same Geometry prim.
    # Start at the fixed body; leave its placement and the mount unchanged.
    pending = [(trunk.GetPath(), UsdGeom.Xformable(trunk).GetLocalTransformation())]
    seen = {trunk.GetPath()}
    while pending:
        parent, pose = pending.pop()
        for joint in by_parent.get(parent, ()):
            targets = joint.GetBody1Rel().GetTargets()
            if len(targets) != 1 or targets[0].GetParentPath() != geometry.GetPath() or targets[0] in seen:
                raise ValueError('Expected the stock RG finger linkage tree')
            seen.add(targets[0])
            if joint.GetPrim().IsA(UsdPhysics.RevoluteJoint) and joint.GetPrim().GetAttribute('physics:axis').Get() == 'Z':
                angle = joint.GetPrim().GetAttribute('state:angular:physics:position').Get()
            elif joint.GetPrim().IsA(UsdPhysics.FixedJoint):
                angle = 0.
            else:
                raise ValueError('Expected fixed joints and Z hinges in the stock RG linkage')
            turn = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d.ZAxis(), angle))
            child_pose = (frame(joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()).GetInverse()
                          * turn * frame(joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()) * pose)
            UsdGeom.Xformable(stage.GetPrimAtPath(targets[0])).MakeMatrixXform().Set(child_pose)
            pending.append((targets[0], child_pose))


def set_initial_opening(stage, gripper_path, config, aperture_m, *, engine='physx'):
    """Set the leader and every mimic rest angle before starting physics."""
    from pxr import Sdf
    root = str(gripper_path).rstrip('/')
    leader = stage.GetPrimAtPath(root+'/Physics/finger_joint')
    if not leader:
        raise ValueError('The standard RG leader joint is missing')
    angle = math.degrees(config.angle(aperture_m))
    for joint in stage.GetPrimAtPath(root+'/Physics').GetChildren():
        if joint == leader:
            position = angle
        elif engine == 'newton':
            if joint.GetRelationship('newton:mimicJoint').GetTargets() != [leader.GetPath()]:
                continue
            position = (joint.GetAttribute('newton:mimicCoef0').Get()
                        + joint.GetAttribute('newton:mimicCoef1').Get()*angle)
        else:
            axes = [axis for axis in ('rotX','rotY','rotZ') if
                    joint.GetRelationship(f'physxMimicJoint:{axis}:referenceJoint').GetTargets()
                    == [leader.GetPath()]]
            if not axes:
                continue
            if len(axes) != 1:
                raise ValueError('Expected one angular mimic relation per RG joint')
            # PhysX uses follower + gearing * leader + offset = 0.
            prefix = f'physxMimicJoint:{axes[0]}'
            gearing = joint.GetAttribute(prefix+':gearing').Get()
            offset = joint.GetAttribute(prefix+':offset').Get()
            position = -float(gearing)*angle-float(offset)
        joint.CreateAttribute('state:angular:physics:position', Sdf.ValueTypeNames.Float).Set(position)
        joint.CreateAttribute('state:angular:physics:velocity', Sdf.ValueTypeNames.Float).Set(0.)
    leader.CreateAttribute('drive:angular:physics:targetPosition', Sdf.ValueTypeNames.Float).Set(angle)
    if engine == 'newton':
        _place_newton_fingers(stage, root)


def _set_contact_options(scene, model, engine):
    if (model, engine) == ('rg6', 'newton'):
        if __package__:
            from .newton_control import set_grasp_contact_options
        else:
            from newton_control import set_grasp_contact_options
        set_grasp_contact_options(scene)


async def create_scene(asset, *, model='rg2', dt=1/240, with_block=True,
                       fingertip='standard_rubber', robot_side_qc=True, engine='physx'):
    """Create a caller-owned stage. The workpiece starts beside the gripper."""
    if engine not in ('physx', 'newton') or (engine == 'newton' and fingertip != 'standard_rubber'):
        raise ValueError('Select PhysX, or Newton with standard rubber tips')
    config=scene_config(asset, model, fingertip, robot_side_qc=robot_side_qc)
    import omni.usd
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.physics import Contact
    from omni.kit.viewport.utility import get_active_viewport
    if __package__:
        from .preview_lighting import add_preview_lighting
    else:
        from preview_lighting import add_preview_lighting

    asset=Path(asset).resolve()
    context=omni.usd.get_context()
    await context.new_stage_async()
    stage=context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,'Z')
    stage.SetTimeCodesPerSecond(1/dt);stage.SetEndTimeCode(1e8)
    tool=stage.DefinePrim('/Gripper','Xform')
    tool.GetReferences().AddReference(str(asset))
    # An explicit scene selection prevents Isaac's automatic variant switcher
    # from replacing the parallel-grip constraints after physics starts.
    tool.GetVariantSet('Physics').SetVariantSelection('none' if engine == 'newton' else config.physics_variant)
    if engine == 'newton':
        tool.GetVariantSet('Newton').SetVariantSelection('Enabled')
    select_robot_side_qc(tool, robot_side_qc)
    if stage.GetCompositionErrors():raise RuntimeError('Could not load all gripper layers')
    xf=UsdGeom.Xformable(tool)
    xf.AddTranslateOp().Set((0.,0.,.4));xf.AddRotateXOp().Set(180.)
    anchor=stage.GetPrimAtPath('/Gripper/Physics/root_joint')
    anchor.GetAttribute('physics:localPos0').Set(Gf.Vec3f(0,0,.4))
    anchor.GetAttribute('physics:localRot0').Set(Gf.Quatf(0.,1.,0.,0.))
    # The stored RG6 rest pose is below rubber contact. Begin at a valid
    # unloaded pose for the whole linkage, before physics is initialized.
    set_initial_opening(stage, tool.GetPath(), config, min(.08,config.maximum_aperture_m), engine=engine)
    scene=UsdPhysics.Scene.Define(stage,'/PhysicsScene')
    scene.CreateGravityDirectionAttr((0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
    _set_contact_options(scene, model, engine)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(round(1/dt))
    table=UsdGeom.Xform.Define(stage,'/Table')
    table.AddTranslateOp().Set((0.,0.,.02))
    body=UsdPhysics.RigidBodyAPI.Apply(table.GetPrim())
    body.CreateKinematicEnabledAttr(True)
    mesh=UsdGeom.Cube.Define(stage,'/Table/Shape')
    mesh.CreateSizeAttr(1.);mesh.AddScaleOp().Set((.5,.5,.02))
    mesh.CreateDisplayColorAttr([(.25,.28,.32)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    if engine == 'physx':
        Contact.create('/Gripper/Geometry/left_finger_tip_link/ControllerContact',
                       min_threshold=0.,max_threshold=1e6,radius=-1.)
    block_path=None
    if with_block:
        block_path='/Workpiece'
        cube=UsdGeom.Cube.Define(stage,block_path)
        cube.CreateSizeAttr(1.);cube.AddTranslateOp().Set((.18,0.,.066))
        cube.AddScaleOp().Set((.062,.062,.072))
        cube.CreateDisplayColorAttr([(.6,.6,.6)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim());UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(.712)
        material=UsdShade.Material.Define(stage,'/WorkpieceMaterial')
        pm=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        pm.CreateStaticFrictionAttr(.6);pm.CreateDynamicFrictionAttr(.5);pm.CreateRestitutionAttr(0.)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material,materialPurpose='physics')
    center=Gf.Vec3d(0,0,.24)
    add_preview_lighting(stage,center,.2)
    camera=UsdGeom.Camera.Define(stage,'/Viewer/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001,100.));camera.CreateFocalLengthAttr(40.)
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(.38,.65,.38),center,Gf.Vec3d(0,0,1)).GetInverse())
    view=get_active_viewport()
    if view is not None:
        view.camera_path=str(camera.GetPath());view.fill_frame=False;view.resolution=(1024,900)
    if SimulationManager.get_active_physics_engine()!=engine:
        if not SimulationManager.switch_physics_engine(engine):raise RuntimeError('Could not start '+engine)
    if engine == 'newton':
        SimulationManager.set_default_physics_scene('/PhysicsScene')
    SimulationManager.setup_simulation(dt=dt,device='cpu')
    if engine == 'newton':
        from isaacsim.physics.newton import NewtonConfig, MuJoCoSolverConfig, configure_newton
        solver = MuJoCoSolverConfig(use_mujoco_cpu=True, use_mujoco_contacts=True)
        solver.enable_multiccd = True
        configure_newton(NewtonConfig(num_substeps=4, use_cuda_graph=False, time_step_app=True,
                                      physics_frequency=1/dt, solver_cfg=solver))
    return config,block_path
