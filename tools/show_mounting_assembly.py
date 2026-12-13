"""Open and close 2FG7s on a HEX, a Dual Quick Changer or an outward bracket."""
import argparse
import asyncio
import json
import math
from pathlib import Path


MOUNTS = ('dual', 'bracket45', 'bracket90', 'hex')


async def run(stage, kind='dual', frames=None):
    """Run on an empty, caller-owned stage. Return measured results, not command echoes."""
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import RigidPrim
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import SimulationManager as sim
    from isaacsim.sensors.experimental.physics import Contact
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
    if __package__:
        from .isaac_two_finger_controller import IsaacTwoFingerController
        from .preview_lighting import add_preview_lighting
    else:
        from isaac_two_finger_controller import IsaacTwoFingerController
        from preview_lighting import add_preview_lighting

    if kind not in MOUNTS:
        raise ValueError('Choose one of: ' + ', '.join(MOUNTS))
    ctx = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    if not stage or ctx.get_stage() != stage or not timeline.is_stopped() or stage.GetPrimAtPath('/Assembly'):
        raise RuntimeError('The demo needs its own stopped stage')
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, 'Z')
    source = Path(__file__).resolve().parents[1] / 'assets/assemblies/mounting' / (kind + '.usda')
    assembly = UsdGeom.Xform.Define(stage, '/Assembly')
    assembly.GetPrim().GetReferences().AddReference(str(source))
    if stage.GetCompositionErrors():
        raise ValueError(stage.GetCompositionErrors())
    assembly.AddTranslateOp().Set((0, 0, .30))
    assembly.AddRotateXOp().Set(180.)
    stage.SetTimeCodesPerSecond(60)
    stage.SetEndTimeCode(1e8)
    scene = UsdPhysics.Scene.Define(stage, '/Physics')
    scene.CreateGravityDirectionAttr((0., 0., -1.))
    scene.CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(240)
    sides = ['Left', 'Right'] if kind == 'dual' else ['Left']
    expected = {}
    for side in sides:
        base = stage.GetPrimAtPath(f'/Assembly/{side}/Geometry/base_link')
        mat = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        quat = mat.ExtractRotationQuat()
        expected[side] = (np.array(mat.ExtractTranslation()), np.array([quat.GetReal(), *quat.GetImaginary()]))
        for finger in ('left', 'right'):
            Contact.create(f'/Assembly/{side}/Geometry/{finger}_fingertip_link/ControllerContact',
                           min_threshold=0., max_threshold=1e6, radius=-1.)
    bound = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(
        assembly.GetPrim()).ComputeAlignedBox()
    center = bound.GetMidpoint()
    camera = UsdGeom.Camera.Define(stage, '/Viewer/Camera')
    camera.CreateClippingRangeAttr((.005, 5.))
    camera.CreateProjectionAttr('orthographic')
    if kind == 'hex':
        direction = Gf.Vec3d(.26, -.90, .30)  # Show the black sensing band and the gap between the jaws.
    elif kind == 'dual':
        direction = Gf.Vec3d(.12, -.44, -.89)
    else:
        direction = Gf.Vec3d(.80, -.36, .47)
    view = Gf.Matrix4d().SetLookAt(center + direction.GetNormalized(), center, Gf.Vec3d(0, 0, 1))
    # Fit the whole assembly, including the bracket. Leave room for moving fingertips.
    corners = np.array([view.Transform(bound.GetCorner(i)) for i in range(8)])
    span = np.ptp(corners, axis=0)
    width = 1.14 * max(span[0], 1.5 * span[1])
    camera.CreateHorizontalApertureAttr(width * 10.)
    camera.CreateVerticalApertureAttr(width * 10. / 1.5)
    camera.AddTransformOp().Set(view.GetInverse())
    add_preview_lighting(stage, center, .26, path='/Viewer/Lighting')
    viewport = get_active_viewport()
    if viewport:
        viewport.camera_path = str(camera.GetPath())
    if sim.get_active_physics_engine() != 'physx' and not sim.switch_physics_engine('physx'):
        raise RuntimeError('Could not start PhysX')
    sim.setup_simulation(dt=1 / 240, device='cpu')
    controllers, bodies, readings = {}, {}, {}
    rgb = product = None
    samples, phases = [], []
    max_base_error = max_angle_error = max_idle_error = 0.
    app = omni.kit.app.get_app()

    async def tick():
        await app.next_update_async()
        if ctx.get_stage() != stage or not timeline.is_playing():
            raise RuntimeError('The demo stage changed or playback stopped')
        for ctrl in controllers.values():
            if ctrl.last_error:
                raise RuntimeError(ctrl.last_error)

    def observe():
        nonlocal max_base_error, max_angle_error
        for side, body in bodies.items():
            if not body.is_physics_tensor_entity_valid():
                raise RuntimeError(f'{side}: no physical base pose')
            with use_backend('tensor', raise_on_unsupported=True, raise_on_fallback=True):
                pos, quat = body.get_world_poses()
            p, q = expected[side]
            measured_pos = pos.numpy()[0]
            measured = quat.numpy()[0].astype(float)
            if not np.isfinite(measured_pos).all() or not np.isfinite(measured).all() or np.linalg.norm(measured) < .5:
                raise RuntimeError(f'{side}: invalid physical base pose')
            max_base_error = max(max_base_error, float(np.linalg.norm(measured_pos - p)))
            cosine = np.clip(abs(np.dot(q, measured)) / (np.linalg.norm(q) * np.linalg.norm(measured)), 0., 1.)
            max_angle_error = max(max_angle_error, math.degrees(2 * math.acos(cosine)))
        if max_base_error > .001 or max_angle_error > 1.:
            raise RuntimeError(f'Gripper moved off its mount: {max_base_error*1000:.2f} mm, {max_angle_error:.2f} deg')
        # Both finger joints come from PhysX. An idle controller has no drive output.
        return [ctrl.config.closed_aperture_m + sum(readings[side]['finger_positions'])
                - 2 * ctrl.config.stroke_min_m for side, ctrl in controllers.items()]

    try:
        if frames:
            import omni.replicator.core as rep
            from PIL import Image
            frames = Path(frames)
            frames.mkdir(parents=True, exist_ok=False)
            product = rep.create.render_product(str(camera.GetPath()), (768, 512))
            rgb = rep.AnnotatorRegistry.get_annotator('rgb')
            rgb.attach(product)
        timeline.play()
        for _ in range(8):
            await tick()
        for side in sides:
            path = '/Assembly/' + side
            ctrl = IsaacTwoFingerController(path, path + '/Geometry/left_fingertip_link/ControllerContact',
                                            mount_joint_path=path + 'Joint',
                                            on_observation=lambda row, s=side: readings.update({s: row}))
            controllers[side] = ctrl
            ctrl.start()
            bodies[side] = RigidPrim(path + '/Geometry/base_link')
        for _ in range(120):
            await tick()
            if len(readings) == len(sides) and all(c.ready for c in controllers.values()):
                break
        else:
            raise RuntimeError('No measured feedback from every articulation')
        opened, closed = .069, .035
        sequence = [('Open', [opened] * len(sides))]
        for index, side in enumerate(sides):
            targets = [opened] * len(sides)
            targets[index] = closed
            sequence += [(side + ' closes', targets), (side + ' opens', [opened] * len(sides))]
        previous = None
        next_frame = 0.
        start = sim.get_simulation_time()
        for name, targets in sequence:
            t0 = sim.get_simulation_time()
            settled = None
            for index, ctrl in enumerate(controllers.values()):
                if previous is None or targets[index] != previous[index]:
                    ctrl.command(targets[index], 40., .065)
            for _ in range(2400):
                await tick()
                now = sim.get_simulation_time()
                values = observe()
                for j, value in enumerate(values):
                    if previous and previous[j] == targets[j]:
                        max_idle_error = max(max_idle_error, abs(value - targets[j]))
                if max_idle_error > .001:
                    raise RuntimeError('The other gripper did not hold its opening')
                if frames and now - start >= next_frame:
                    pixels = np.asarray(rgb.get_data())
                    if pixels.ndim == 3 and pixels.shape[:2] == (512, 768) and pixels[:, :, :3].std() > 5:
                        Image.fromarray(pixels[:, :, :3]).save(frames / f'{len(samples):04d}.jpg', quality=88)
                        samples.append({'t': now - start, 'phase': name, 'aperture_m': values})
                        next_frame = now - start + 1 / 20 - .001
                if all(abs(a - b) < .00065 for a, b in zip(targets, values)):
                    settled = now if settled is None else settled
                    if now - settled >= .45:
                        break
                else:
                    settled = None
                if now - t0 > 4.:
                    raise RuntimeError(f'{name}: expected {targets}, measured {values}')
            else:
                raise RuntimeError('Simulation time did not advance')
            phases.append({'phase': name, 'target_m': targets, 'measured_m': values})
            previous = targets
        if frames:
            if len({s['phase'] for s in samples}) != len(sequence):
                raise RuntimeError('No rendered frame for one or more phases')
            (frames / 'samples.json').write_text(json.dumps(samples))
        return dict(mount=kind, phases=phases, max_mount_error_mm=1000 * max_base_error,
                    max_mount_error_deg=max_angle_error, max_idle_error_mm=1000 * max_idle_error)
    finally:
        if ctx.get_stage() == stage:
            for ctrl in reversed(list(controllers.values())):
                ctrl.close()
            timeline.stop()
            await app.next_update_async()
            if rgb is not None:
                rgb.detach()
            if product is not None:
                product.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mount', choices=MOUNTS, default='dual')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--keep-open', action='store_true', help='Leave the GUI open to inspect the assembly after the motion')
    parser.add_argument('--frames', type=Path, help='New directory for rendered frames and jaw measurements')
    args = parser.parse_args()
    if args.keep_open and args.headless:
        parser.error('--keep-open requires the GUI')
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})
    try:
        import omni.usd
        async def standalone():
            ctx = omni.usd.get_context()
            await ctx.new_stage_async()
            return await run(ctx.get_stage(), args.mount, args.frames)
        task = asyncio.ensure_future(standalone())
        while app.is_running() and not task.done():
            app.update()
        if task.done():
            print(json.dumps(task.result(), indent=2))
            while args.keep_open and app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == '__main__':
    main()
