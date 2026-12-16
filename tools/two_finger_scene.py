"""Small, local-only scene for the conventional two-finger controller example."""
from pathlib import Path

if __package__:
    from .two_finger_configuration import validate_configuration, assembly_asset
    from .two_finger_controller import _finite
    from .quick_changer import select_robot_side_qc
else:
    from two_finger_configuration import validate_configuration, assembly_asset
    from two_finger_controller import _finite
    from quick_changer import select_robot_side_qc


def workpiece_position(stage):
    """Return the initial block center above the example table, in metres."""
    z = stage.GetPrimAtPath('/Table').GetAttribute('xformOp:translate').Get()[2]
    return [0., 0., float(z)+.046]


def _place_gripper(stage, asset, *, robot_side_qc=True, engine='physx'):
    from pxr import Gf, UsdGeom

    tool=stage.DefinePrim('/Gripper','Xform')
    tool.GetReferences().AddReference(str(asset))
    tool.GetVariantSet('Physics').SetVariantSelection('mujoco' if engine == 'newton' else 'physx')
    if engine == 'newton':
        tool.GetVariantSet('Newton').SetVariantSelection('Enabled')
    select_robot_side_qc(tool, robot_side_qc)
    if stage.GetCompositionErrors():raise ValueError('Could not load all gripper layers')
    anchor=stage.GetPrimAtPath('/Gripper/Physics/root_joint')
    authored=[tool,anchor,*(stage.GetPrimAtPath(f'/Gripper/Geometry/{side}_fingertip_link')
                           for side in ('left','right'))]
    if any(prim.IsInstance() or prim.IsInstanceProxy() for prim in authored):
        raise ValueError('The example requires non-instanceable root, anchor and contact bodies')
    # Replace only the root transform stack; physics owns the child bodies.
    pose=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0),180.))
    pose.SetTranslateOnly(Gf.Vec3d(0,0,.30))
    UsdGeom.Xformable(tool).MakeMatrixXform().Set(pose)
    anchor.GetAttribute('physics:localPos0').Set(Gf.Vec3f(0,0,.30))
    anchor.GetAttribute('physics:localRot0').Set(Gf.Quatf(0.,1.,0.,0.))


def _workpiece_height(stage, model):
    if model != '2fg14':return .129
    from pxr import Usd, UsdGeom, UsdPhysics

    # Place the block below the metal mounts and across the composed rubber pad.
    pad=stage.GetPrimAtPath('/Gripper/Geometry/left_fingertip_link/reference_collisions/upper_contact')
    if not pad or not pad.HasAPI(UsdPhysics.CollisionAPI):
        raise ValueError('Standard 2FG14 contact pad is missing')
    bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default','proxy','guide'], False, True)
    box=bounds.ComputeWorldBound(pad).ComputeAlignedBox()
    block_z=float(box.GetMax()[2])-.003-.036
    if not _finite(block_z) or not .05 < block_z < .25:
        raise ValueError('Invalid standard contact-pad geometry')
    return block_z


def set_initial_aperture(stage, root_path, config, gap):
    """Place the joint states and both stock jaws before Play, on either engine."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics
    stroke = config.aperture_to_stroke(gap)
    root = stage.GetPrimAtPath(root_path)
    geometry, physics = root.GetChild('Geometry'), root.GetChild('Physics')
    base = geometry.GetChild('base_link')
    def frame(pos, rot):
        mat = Gf.Matrix4d().SetRotate(Gf.Quatd(rot.Get()).GetNormalized())
        mat.SetTranslateOnly(Gf.Vec3d(pos.Get()))
        return mat
    for side, name in (('right','finger_stroke'), ('left','left_finger_base_joint')):
        slider = UsdPhysics.PrismaticJoint(physics.GetChild(name))
        if not slider or slider.GetAxisAttr().Get() != 'Z':
            raise ValueError('Expected the stock two-finger jaw slide')
        prim = slider.GetPrim()
        prim.CreateAttribute('state:linear:physics:position', Sdf.ValueTypeNames.Float).Set(stroke)
        prim.CreateAttribute('state:linear:physics:velocity', Sdf.ValueTypeNames.Float).Set(0.)
        if side == 'right':
            UsdPhysics.DriveAPI(prim,'linear').GetTargetPositionAttr().Set(stroke)
        # Newton derives joint coordinates from the initial rigid body poses.
        parent = base
        pose = UsdGeom.Xformable(base).GetLocalTransformation()
        tip_joint = UsdPhysics.FixedJoint(physics.GetChild(side+'_fingertip_joint'))
        for joint, child, offset in ((slider, side+'_finger_base_link', stroke),
                                     (tip_joint, side+'_fingertip_link', 0.)):
            link = geometry.GetChild(child)
            if (not joint or not link or joint.GetBody0Rel().GetTargets() != [parent.GetPath()] or
                    joint.GetBody1Rel().GetTargets() != [link.GetPath()]):
                raise ValueError('Expected the stock slide and fixed fingertip')
            pose = (frame(joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()).GetInverse()
                    * Gf.Matrix4d().SetTranslate(Gf.Vec3d(0,0,offset))
                    * frame(joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()) * pose)
            UsdGeom.Xformable(link).MakeMatrixXform().Set(pose)
            parent = link


def validate_scene_asset(asset, *, model='2fg7', assembly='outward_standard_silicone',
                         robot_side_qc=True, engine='physx'):
    """Check the composed source before stopping or replacing the caller's scene."""
    assembly_asset(model, assembly)
    from pxr import Usd, UsdGeom

    asset=Path(asset).resolve()
    if not asset.is_file():raise ValueError('Choose an existing local gripper asset')
    source = Usd.Stage.Open(str(asset))
    prim = source.GetDefaultPrim()
    if not prim:
        raise ValueError('Asset has no default gripper prim')
    if engine == 'physx':
        validate_configuration(source, prim.GetPath(), model, assembly=assembly)
    # Rehearse the scene-owned authoring before the caller's stage, timeline or
    # output changes. Live adapter validation still permits moving body poses.
    trial=Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(trial,1.)
    _place_gripper(trial,asset,robot_side_qc=robot_side_qc,engine=engine)
    if engine != 'physx':
        validate_configuration(trial, '/Gripper', model, assembly=assembly, engine=engine)
    _workpiece_height(trial,model)
    return asset


async def create_scene(asset, *, model="2fg7", dt=1/240, with_block=True,
                       assembly='outward_standard_silicone', robot_side_qc=True, engine='physx'):
    """Replace the caller-owned stage and return the optional workpiece path.

    The block starts beside the gripper. Move it onto the table between the
    fingers only after opening the gripper, before the grip begins.
    """
    if not _finite(dt) or not 0. < dt <= .1:
        raise ValueError('Physics step must be finite, positive and at most 0.1 s')
    if engine not in ('physx', 'newton') or (engine == 'newton' and assembly != 'outward_standard_silicone'):
        raise ValueError('Select PhysX, or Newton with the stock outward silicone assembly')
    asset = validate_scene_asset(asset, model=model, assembly=assembly, robot_side_qc=robot_side_qc, engine=engine)
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.kit.viewport.utility import get_active_viewport
    if __package__:
        from .preview_lighting import add_preview_lighting
    else:
        from preview_lighting import add_preview_lighting

    context=omni.usd.get_context()
    await context.new_stage_async()
    stage=context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,'Z')
    stage.SetTimeCodesPerSecond(1/dt);stage.SetEndTimeCode(1e8)
    _place_gripper(stage,asset,robot_side_qc=robot_side_qc,engine=engine)
    scene=UsdPhysics.Scene.Define(stage,'/PhysicsScene')
    scene.CreateGravityDirectionAttr((0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
    if engine == 'newton' and with_block:
        if __package__:
            from .newton_control import set_grasp_contact_options
        else:
            from newton_control import set_grasp_contact_options
        set_grasp_contact_options(scene)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(round(1/dt))
    block_z = _workpiece_height(stage,model)
    table=UsdGeom.Xform.Define(stage,'/Table')
    table.AddTranslateOp().Set((0.,0.,block_z-.046))
    mesh=UsdGeom.Cube.Define(stage,'/Table/Shape')
    mesh.CreateSizeAttr(1.);mesh.AddScaleOp().Set((.5,.5,.02))
    mesh.CreateDisplayColorAttr([(.25,.28,.32)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    if engine == 'physx':
        from isaacsim.sensors.experimental.physics import Contact
        for side in ('left','right'):
            Contact.create(f'/Gripper/Geometry/{side}_fingertip_link/ControllerContact',
                           min_threshold=0.,max_threshold=1e6,radius=-1.)
    block_path=None
    if with_block:
        block_path='/Workpiece'
        cube=UsdGeom.Cube.Define(stage,block_path)
        cube.CreateSizeAttr(1.)
        cube.AddTranslateOp().Set((.18,0.,block_z))
        inward = assembly.startswith('inward_')
        cube.AddScaleOp().Set((.020,.030,.072) if inward else (.062,.062,.072))
        cube.CreateDisplayColorAttr([(.6,.6,.6)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(.200 if inward else .712)
        material=UsdShade.Material.Define(stage,'/WorkpieceMaterial')
        pm=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        pm.CreateStaticFrictionAttr(.6);pm.CreateDynamicFrictionAttr(.5);pm.CreateRestitutionAttr(0.)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material,materialPurpose='physics')
    center=Gf.Vec3d(0,0,.20)
    add_preview_lighting(stage,center,.18)
    camera=UsdGeom.Camera.Define(stage,'/Viewer/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001,100.));camera.CreateFocalLengthAttr(52.)
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(.36,-.61,.33),center,Gf.Vec3d(0,0,1)).GetInverse())
    view=get_active_viewport()
    if view is not None:
        view.camera_path=str(camera.GetPath());view.fill_frame=False;view.resolution=(1024,900)
    if SimulationManager.get_active_physics_engine()!=engine:
        if not SimulationManager.switch_physics_engine(engine):
            raise RuntimeError('Could not start '+engine)
    if engine == 'newton':
        SimulationManager.set_default_physics_scene('/PhysicsScene')
    SimulationManager.setup_simulation(dt=dt,device='cpu')
    if engine == 'newton':
        from isaacsim.physics.newton import NewtonConfig, MuJoCoSolverConfig, configure_newton
        solver = MuJoCoSolverConfig(use_mujoco_cpu=True, use_mujoco_contacts=True)
        # Isaac 6.2 forwards solver settings to SolverMuJoCo. A flat pad needs
        # a contact patch, not one alternating contact point on the block.
        solver.enable_multiccd = True
        configure_newton(NewtonConfig(num_substeps=4, use_cuda_graph=False, time_step_app=True,
            physics_frequency=1/dt, solver_cfg=solver))
    return block_path
