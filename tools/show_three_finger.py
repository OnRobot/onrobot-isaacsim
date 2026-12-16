#!/usr/bin/env python3
"""Show a 3FG15 or 3FG25 opening and closing in Isaac Sim 6.2, without ROS.

Run with Isaac Sim's python.sh. Unloaded motion uses measured startup, speed and
braking estimates. This demo does not model object detection or grip force.
"""
import argparse
import asyncio
import json
import math
import sys
from pathlib import Path
try:
    from .isaac_three_finger_controller import IsaacThreeFingerController, prepare_newton_move
    from .preview_lighting import add_preview_lighting
except ImportError:
    from isaac_three_finger_controller import IsaacThreeFingerController, prepare_newton_move
    from preview_lighting import add_preview_lighting


def select_fingers(prim, position=None, fingertip=None):
    """Select a stock assembly before physics starts, without editing its files."""
    selections = [('FingerPosition', None if position is None else str(position)),
                  ('Fingertips', fingertip)]
    for name, value in selections:
        variants = prim.GetVariantSets().GetVariantSet(name)
        if value is not None and value not in variants.GetVariantNames():
            raise ValueError(f'Unsupported {name} {value!r}; choose '
                             + ', '.join(variants.GetVariantNames()))
    for name, value in selections:
        if value is not None:
            prim.GetVariantSets().GetVariantSet(name).SetVariantSelection(value)


def select_physics(tool, engine):
    """Choose one authored runtime variant before compiling the articulation."""
    if engine not in ('physx', 'newton'):
        raise ValueError('Choose physx or newton')
    selections = [('Physics', 'physx')] if engine == 'physx' else [('Physics', 'mujoco'), ('Newton', 'Enabled')]
    for name, value in selections:
        variants = tool.GetVariantSet(name)
        if value not in variants.GetVariantNames() or not variants.SetVariantSelection(value):
            raise ValueError(f'Asset has no {name}={value}')


def setup_physics(engine, *, auto_step=True, contact_substeps=4):
    from isaacsim.core.simulation_manager import SimulationManager as sm
    if sm.get_active_physics_engine() != engine and not sm.switch_physics_engine(engine):
        raise RuntimeError('Could not start '+engine)
    if engine == 'newton':
        sm.set_default_physics_scene('/PhysicsScene')
    sm.setup_simulation(dt=1/120, device='cpu')
    if engine == 'newton':
        from isaacsim.physics.newton import NewtonConfig, MuJoCoSolverConfig, configure_newton
        configure_newton(NewtonConfig(num_substeps=contact_substeps, physics_frequency=120., use_cuda_graph=False,
                        time_step_app=auto_step, solver_cfg=MuJoCoSolverConfig(use_mujoco_cpu=True,
                                                                              use_mujoco_contacts=True)))


def _newton_contacts():
    """Return pairs with a positive native contact force, not broadphase candidates."""
    import mujoco
    import numpy as np
    from isaacsim.physics.newton import acquire_stage
    native = acquire_stage()
    solver = native.solver
    data = solver.mj_data
    shape_ids = solver.mjc_geom_to_newton_shape.numpy()[0]
    labels = native.builder.shape_label
    pairs, wrench = set(), np.zeros(6)
    for i in np.flatnonzero(data.contact.efc_address[:data.ncon] >= 0):
        contact = data.contact[i]
        mujoco.mj_contactForce(solver.mj_model, data, int(i), wrench)
        if wrench[0] > 0.:
            ids = [shape_ids[g] for g in (contact.geom1, contact.geom2)]
            pairs.add(tuple(sorted(str(labels[s]) if s >= 0 else '<world>' for s in ids)))
    return pairs


async def run(model, asset, cycles, output=None, *, position=None, fingertip=None, motion='unloaded', engine='physx'):
    """Create a demo scene in an owned Isaac application."""
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from pxr import Gf, PhysxSchema, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.version import get_version
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    from omni.physics.core import ContactEventType, get_physics_simulation_interface

    if engine not in ('physx', 'newton'):
        raise ValueError('Choose physx or newton')
    if motion not in ('unloaded', 'drive'):
        raise ValueError('Choose unloaded or drive motion')
    if output is not None:
        output = Path(output).resolve()
        output.mkdir(parents=True, exist_ok=False)
    app, context = omni.kit.app.get_app(), omni.usd.get_context()
    if engine == 'newton':
        for ext in ('isaacsim.physics.newton', 'isaacsim.physics.newton.tensors'):
            if not app.get_extension_manager().set_extension_enabled_immediate(ext, True):
                raise RuntimeError('Could not enable '+ext)
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await context.new_stage_async()
    stage = context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, 'Z')
    stage.SetTimeCodesPerSecond(120.)
    stage.SetEndTimeCode(1000000.)
    tool = stage.DefinePrim('/Gripper', 'Xform')
    tool.GetReferences().AddReference(str(Path(asset).resolve()))
    select_physics(tool, engine)
    select_fingers(tool, position, fingertip)
    if engine=='newton' and motion=='unloaded':
        prepare_newton_move(tool,model)
    if stage.GetCompositionErrors():
        raise RuntimeError('Gripper layers could not be loaded')
    joint = UsdPhysics.RevoluteJoint.Get(stage, '/Gripper/Physics/finger_angle')
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not joint or len(roots) != 1:
        raise RuntimeError('Expected one 3FG articulation with a finger_angle joint')
    minimum = math.radians(joint.GetLowerLimitAttr().Get())
    maximum = math.radians(joint.GetUpperLimitAttr().Get())
    UsdPhysics.Scene.Define(stage, '/PhysicsScene').CreateGravityMagnitudeAttr(9.81)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(tool).ComputeAlignedRange()
    center, radius = bounds.GetMidpoint(), bounds.GetSize().GetLength()*.5
    add_preview_lighting(stage, center, radius)
    camera = UsdGeom.Camera.Define(stage, '/Viewer/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001, 100.))
    camera.CreateFocalLengthAttr(50.)
    eye = center + Gf.Vec3d(1.4, -2., -.9).GetNormalized()*radius*5.4
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(
        Gf.Matrix4d().SetLookAt(eye, center, Gf.Vec3d(0, 0, -1)).GetInverse())
    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError('A rendering viewport is required')
    viewport.camera_path = str(camera.GetPath())
    viewport.fill_frame, viewport.resolution = False, (960, 800)
    setup_physics(engine)
    contacts = set()
    def at_finger_contact():
        pairs = _newton_contacts() if engine == 'newton' else contacts
        return len(pairs) >= 2 and all(all('fingertip_link/' in path for path in pair) for pair in pairs)

    def on_contact(headers, data, anchors):
        for header in headers:
            pair = tuple(sorted((str(PhysicsSchemaTools.intToSdfPath(header.collider0)),
                                 str(PhysicsSchemaTools.intToSdfPath(header.collider1)))))
            if header.type == ContactEventType.CONTACT_LOST:
                contacts.discard(pair)
            else:
                contacts.add(pair)

    for prim in stage.Traverse():
        if engine == 'physx' and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
    controller, contact_subscription, arm = None, None, None
    trace = []
    report = {'model': model, 'status': 'failed', 'poses': [], 'motion': motion}
    try:
        if engine == 'physx':
            contact_subscription = get_physics_simulation_interface().subscribe_physics_contact_report_events(on_contact)
        timeline.play()
        for _ in range(2):
            await app.next_update_async()
        phase = 'initial'
        stopped_at_finger_contact = False
        if motion == 'unloaded':
            def sample(value):
                nonlocal stopped_at_finger_contact
                if value['status'] == 'obstructed' and at_finger_contact():
                    stopped_at_finger_contact = True
                if output is not None:
                    trace.append(dict(value, phase=phase))

            controller = IsaacThreeFingerController(str(roots[0].GetPath()), model=model, engine=engine, on_sample=sample)
            controller.start()
            await app.next_update_async()
            if not controller.ready:
                raise RuntimeError(controller.last_error or 'Motion physics is not ready')
            arm = controller.arm
        else:
            arm = Articulation(str(roots[0].GetPath()))
        leader = arm.dof_names.index('finger_angle')
        report = {'model': model, 'engine': engine, 'status': 'running', 'runtime': list(get_version()), 'poses': [], 'motion': motion,
                  'finger_position': tool.GetVariantSets().GetVariantSet('FingerPosition').GetVariantSelection(),
                  'fingertip': tool.GetVariantSets().GetVariantSet('Fingertips').GetVariantSelection()}
        for cycle in range(cycles):
            for name, target in [('open', maximum), ('middle', (minimum+maximum)/2), ('closed', minimum)]:
                phase = name
                stopped_at_finger_contact = False
                print(f'{model.upper()}: {name}', flush=True)
                if controller is not None:
                    controller.move(target)
                else:
                    arm.set_dof_position_targets(target, dof_indices=[leader])
                for _ in range(600):
                    await app.next_update_async()
                    if controller is not None and controller.last_error:
                        raise RuntimeError(controller.last_error)
                    if (engine=='newton' and controller is not None and controller.all_fingers_stopped
                            and controller.status in ('reached','obstructed')):
                        break
                with use_backend('tensor', raise_on_unsupported=True, raise_on_fallback=True):
                    positions = arm.get_dof_positions().numpy()[0]
                finger_contact = (name == 'closed' and model == '3fg15' and
                                  (stopped_at_finger_contact or at_finger_contact()))
                if (not np.isfinite(positions).all() or
                        (controller is not None and controller.status == 'fault') or
                        (not finger_contact and abs(float(positions[leader])-target) > .002) or
                        (finger_contact and not minimum-.002 <= float(positions[leader]) <= maximum+.002) or
                        np.max(np.abs(positions-positions[leader])) > .002):
                    raise RuntimeError(f'{name}: the fingers did not reach the target together')
                report['poses'].append({'cycle': cycle+1, 'pose': name, 'target_rad': target,
                                        'stopped_at_finger_contact': finger_contact,
                                        'motion_status': controller.status if controller else 'drive',
                                        'measured_joints_rad': dict(zip(arm.dof_names, map(float, positions)))})
                if output is not None:
                    path = output/f'{cycle+1}-{name}.png'
                    await asyncio.wait_for(capture_viewport_to_file(viewport, str(path)).wait_for_result(), 90.)
                    from PIL import Image
                    deadline = asyncio.get_running_loop().time()+20.
                    while True:
                        try:
                            with Image.open(path) as image:
                                image.load()
                            break
                        except OSError:
                            if asyncio.get_running_loop().time() > deadline:
                                raise RuntimeError('Screenshot did not finish: '+path.name)
                            await app.next_update_async()
                    if controller is not None and controller.last_error:
                        raise RuntimeError(controller.last_error)
        if controller is not None and controller.last_error:
            raise RuntimeError(controller.last_error)
        report['status'] = 'passed'
    except Exception as error:
        report.update(status='failed', error=str(error))
        raise
    finally:
        cleanup_errors = []
        # Pause first: a failed cleanup write must not leave simulation running.
        try:
            timeline.pause()
        finally:
            if controller is not None:
                cleanup_errors.extend(controller.close())
            contact_subscription = None
            if controller is None and arm is not None:
                try:
                    arm.set_dof_velocity_targets(0., dof_indices=[leader])
                except Exception as error:
                    cleanup_errors.append(str(error))
        if cleanup_errors:
            report.update(status='failed', cleanup_errors=cleanup_errors)
        if output is not None:
            (output/'result.json').write_text(json.dumps(report, indent=2)+'\n')
            if trace:
                (output/'motion.json').write_text(json.dumps(trace)+'\n')
        if cleanup_errors and not sys.exc_info()[0]:
            raise RuntimeError('Demo cleanup failed: '+'; '.join(cleanup_errors))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=('3fg15', '3fg25'), default='3fg15')
    parser.add_argument('--engine', choices=('physx','newton'), default='physx')
    parser.add_argument('--finger-position', type=int, choices=(1, 2, 3),
                        help='Mounting position; omitted keeps the asset default (2)')
    parser.add_argument('--fingertip', help='Stock tip name; omitted keeps the silicone default. See README.')
    parser.add_argument('--cycles', type=int, default=2, help='Number of open/middle/closed cycles (1-20)')
    parser.add_argument('--motion', choices=('unloaded', 'drive'), default='unloaded',
                        help='Measured unloaded timing, or direct drives for inspecting geometry')
    parser.add_argument('--headless', action='store_true', help='Run without a window and exit after the cycles')
    parser.add_argument('--output', type=Path, help='New directory for pose screenshots and measured joint positions')
    args = parser.parse_args()
    asset = Path(__file__).resolve().parents[1]/f'assets/onrobot_{args.model}/simready_usd/onrobot_{args.model}.usda'
    if not asset.is_file() or not 1 <= args.cycles <= 20:
        parser.error('The asset must exist and cycles must be in 1-20')
    if args.output is not None and args.output.exists():
        parser.error('--output must be a new directory')
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})
    try:
        app.run_coroutine(run(args.model, asset, args.cycles, args.output,
                              position=args.finger_position, fingertip=args.fingertip, motion=args.motion,
                              engine=args.engine))
        if not args.headless:
            print('Motion finished. Inspect the scene or close the window to exit.', flush=True)
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == '__main__':
    main()
