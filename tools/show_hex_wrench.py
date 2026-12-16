"""Measure the weight and moment of a test load attached to a HEX-QC v3."""
import argparse
import asyncio
from contextlib import nullcontext
import math
from pathlib import Path


def build_reference(stage, asset, variant, mass_kg, offset_x_m):
    """Create an upright, fixed-base HEX and one rigid load in an empty scene."""
    from pxr import Gf, UsdGeom, UsdPhysics
    if variant not in ('E', 'H') or not asset.is_file():
        raise ValueError('Choose the E or H variant of the canonical HEX asset')
    if not (math.isfinite(mass_kg) and mass_kg > 0 and math.isfinite(offset_x_m)):
        raise ValueError('Specify a positive finite mass and a finite offset')
    if stage.GetPrimAtPath('/Fixture') or stage.GetPrimAtPath('/PhysicsScene'):
        raise ValueError('Use an empty stage for the HEX load example')
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    scene = UsdPhysics.Scene.Define(stage, '/PhysicsScene')
    scene.CreateGravityDirectionAttr((0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    rig = UsdGeom.Xform.Define(stage, '/Fixture')
    UsdPhysics.ArticulationRootAPI.Apply(rig.GetPrim())
    hex_prim = UsdGeom.Xform.Define(stage, '/Fixture/Hex').GetPrim()
    hex_prim.GetReferences().AddReference(str(asset.resolve()))
    for key, selection in [('Physics', 'physx'), ('Sensor', variant)]:
        if not hex_prim.GetVariantSets().SetSelection(key, selection):
            raise RuntimeError(f'Cannot select HEX {key}={selection}')
    body = '/Fixture/Hex/Geometry/hex_body'
    anchor = UsdPhysics.FixedJoint.Define(stage, '/Fixture/Base')
    anchor.CreateBody1Rel().SetTargets([body])
    socket = UsdGeom.Xformable(stage.GetPrimAtPath(body + '/hex_tool')).GetLocalTransformation()
    load = UsdGeom.Xform.Define(stage, '/Fixture/Load')
    load.AddTransformOp().Set(socket)
    UsdPhysics.RigidBodyAPI.Apply(load.GetPrim())
    mass = UsdPhysics.MassAPI.Apply(load.GetPrim())
    com = Gf.Vec3f(offset_x_m, 0., .045)
    mass.CreateMassAttr(mass_kg)
    mass.CreateCenterOfMassAttr(com)
    # The illustrative 50 mm test weight and its rigid offset arm are one load.
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(mass_kg * .05**2 / 6))
    shape = UsdGeom.Cube.Define(stage, '/Fixture/Load/Weight')
    shape.CreateSizeAttr(.05)
    shape.AddTranslateOp().Set(Gf.Vec3d(com))
    shape.CreateDisplayColorAttr([(.08, .37, .55)])
    arm = UsdGeom.Cube.Define(stage, '/Fixture/Load/Arm')
    arm.CreateSizeAttr(1.)
    arm.AddTranslateOp().Set((offset_x_m/2., 0, .011))
    arm.AddScaleOp().Set((abs(offset_x_m)+.022, .022, .022))
    arm.CreateDisplayColorAttr([(.45, .47, .48)])
    joint = UsdPhysics.FixedJoint.Define(stage, '/Fixture/SocketJoint')
    joint.CreateBody0Rel().SetTargets([body])
    joint.CreateBody1Rel().SetTargets([load.GetPath()])
    joint.CreateLocalPos0Attr(Gf.Vec3f(socket.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(socket.ExtractRotationQuat()))
    if stage.GetCompositionErrors():
        raise RuntimeError('Cannot compose the HEX and its test load')
    return str(joint.GetPath())


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--variant', choices=('E', 'H'), default='E')
    parser.add_argument('--mass-kg', type=float, default=.5)
    parser.add_argument('--offset-x-m', type=float, default=.05)
    parser.add_argument('--duration', type=float, default=30., help='Duration in simulated seconds')
    parser.add_argument('--headless', action='store_true')
    return parser


async def run_reference(stage, args, emit=None):
    """Run on a caller-owned fresh stage. Return the last measured sample."""
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager as sim
    from pxr import Gf, UsdGeom
    from omni.kit.viewport.utility import get_active_viewport
    if __package__:
        from .hex_wrench import HexWrenchReader
        from .preview_lighting import add_preview_lighting
    else:
        from hex_wrench import HexWrenchReader
        from preview_lighting import add_preview_lighting

    if not math.isfinite(args.duration) or args.duration <= 0:
        raise ValueError('Specify a positive duration in simulation seconds')
    if stage != omni.usd.get_context().get_stage() or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError('Start the HEX example on the active, stopped stage')
    asset = Path(__file__).resolve().parents[1] / 'assets/onrobot_hex/simready_usd/onrobot_hex.usda'
    joint = build_reference(stage, asset, args.variant, args.mass_kg, args.offset_x_m)
    center = Gf.Vec3d(args.offset_x_m/2, 0, .062)
    add_preview_lighting(stage, center, .13)
    camera = UsdGeom.Camera.Define(stage, '/Viewer/Camera')
    camera.CreateFocalLengthAttr(32.)
    camera.CreateClippingRangeAttr((.001, 100.))
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        center + Gf.Vec3d(.18, -.28, .17), center, Gf.Vec3d(0,0,1)).GetInverse())
    vp = get_active_viewport()
    if vp is not None:
        vp.camera_path = str(camera.GetPath())
    if sim.get_active_physics_engine() != 'physx' and not sim.switch_physics_engine('physx'):
        raise RuntimeError('The HEX load example requires PhysX')
    sim.setup_simulation(dt=1/120, device='cpu')
    timeline = omni.timeline.get_timeline_interface()
    tick = omni.kit.app.get_app().next_update_async
    art = Articulation('/Fixture')
    sensor = last = None
    timeline.play()
    try:
        for _ in range(4):
            await tick()
        sensor = HexWrenchReader(stage, art, joint)
        start = sim.get_simulation_time()
        first = True
        while sim.get_simulation_time() - start < args.duration:
            await tick()
            if timeline.is_stopped():
                raise RuntimeError('Timeline stopped before the HEX demonstration finished')
            sample = sensor.sample()
            if sample is not None:
                last = sample
                if emit:
                    emit(sample)
                if first:
                    print(f'HEX-{args.variant} at hex_sensing: {sample.force_n} N, '
                          f'{sample.torque_nm} N m', flush=True)
                    first = False
    finally:
        if sensor is not None:
            sensor.close()
        timeline.stop()
    if last is None:
        raise RuntimeError('No advancing HEX sample was measured')
    return last


def run_application(args, open_output=None):
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})
    try:
        import omni.usd
        with (open_output(app, args) if open_output else nullcontext(None)) as emit:
            async def demo():
                ctx = omni.usd.get_context()
                await ctx.new_stage_async()
                return await run_reference(ctx.get_stage(), args, emit)
            task = asyncio.ensure_future(demo())
            try:
                while app.is_running() and not task.done():
                    app.update()
                if not task.done():
                    raise InterruptedError('Application closed before the HEX demonstration finished')
                task.result()
            finally:
                if not task.done():
                    task.cancel()
                    task.get_loop().run_until_complete(asyncio.gather(task, return_exceptions=True))
    finally:
        app.close()


if __name__ == '__main__':
    run_application(arguments().parse_args())
