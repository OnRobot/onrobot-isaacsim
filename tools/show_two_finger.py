#!/usr/bin/env python3
"""Show conventional 2FG7 or 2FG14 position and force control in Isaac Sim, without ROS."""
import argparse
import asyncio
import csv
import math
from pathlib import Path

if __package__:
    from .isaac_two_finger_controller import IsaacTwoFingerController, peak_aperture_speed
    from .two_finger_controller import Mode
    from .two_finger_scene import create_scene, workpiece_position, validate_scene_asset
    from .two_finger_configuration import assembly_asset
else:
    from isaac_two_finger_controller import IsaacTwoFingerController, peak_aperture_speed
    from two_finger_controller import Mode
    from two_finger_scene import create_scene, workpiece_position, validate_scene_asset
    from two_finger_configuration import assembly_asset


def require_workpiece_contacts(block_path):
    """Reject empty-tip contact or a missed block as a successful demo grip."""
    from pxr import PhysicsSchemaTools
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.physics import ContactSensor

    now = SimulationManager.get_simulation_time()
    dt = SimulationManager.get_physics_dt()
    # Allow clock representation roundoff, not a contact from a later step.
    # Isaac contact timestamps are float32, while the simulation clock is double.
    time_roundoff_s = max(1e-8, dt*1e-4, abs(now)*2**-24)
    for side in ('left', 'right'):
        body = f'/Gripper/Geometry/{side}_fingertip_link'
        sensor = ContactSensor(body+'/ControllerContact')
        reading = sensor.get_sensor_reading()
        if (not reading.is_valid or not reading.in_contact or
                not all(math.isfinite(v) for v in (reading.time, reading.value, now, dt)) or
                dt <= 0. or reading.value <= 0. or
                not -time_roundoff_s <= now-reading.time <= 2.5*dt):
            raise RuntimeError(f'{side} fingertip has no fresh workpiece contact reading')
        raw = sensor.get_raw_data()
        if any(not math.isfinite(row['time']) or
               not -time_roundoff_s <= now-row['time'] <= 2.5*dt for row in raw):
            raise RuntimeError(f'{side} fingertip has stale or invalid raw contact records')
        pairs = [{str(PhysicsSchemaTools.intToSdfPath(int(row[key])))
                  for key in ('body0', 'body1')} for row in raw]
        if not pairs or any(pair != {body, block_path} for pair in pairs):
            raise RuntimeError(f'{side} fingertip contact is not with the workpiece only')


async def wait_for_open(controller, advance):
    """Wait for measured opening within 0.5 mm, bounded by the motion timeout."""
    target=controller.config.stroke_to_aperture(controller.config.stroke_max_m)
    for _ in range(math.ceil((controller.config.motion_timeout_s+.5)/.05)):
        await advance(.05)
        measured=controller.last_output
        if (controller.core.mode == Mode.POSITION_DONE and measured is not None and
                measured.mode == Mode.POSITION_DONE and math.isfinite(measured.aperture_m) and
                abs(measured.aperture_m-target) <= .0005):
            return
    raise RuntimeError('The gripper did not reach its open position before the demo timeout')


async def run(asset, *, model="2fg7", cycles=3, force_n=40., speed_m_s=.08, output=None,
              assembly='outward_standard_silicone', robot_side_qc=True, engine='physx'):
    assembly_asset(model, assembly)
    peak_aperture_speed(speed_m_s, force_n, model)
    if isinstance(cycles, bool) or not isinstance(cycles, int) or not 1 <= cycles <= 20:
        raise ValueError('cycles must be an integer in 1-20')
    if engine not in ('physx', 'newton') or (engine == 'newton' and assembly != 'outward_standard_silicone'):
        raise ValueError('Select PhysX, or Newton with the stock outward silicone assembly')
    asset = validate_scene_asset(asset, model=model, assembly=assembly, robot_side_qc=robot_side_qc, engine=engine)
    import omni.usd
    import omni.kit.app
    import omni.timeline
    from isaacsim.core.experimental.prims import RigidPrim
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import SimulationManager

    app=omni.kit.app.get_app()
    if engine == 'newton':
        if __package__:
            from .newton_two_finger import NewtonTwoFingerController
        else:
            from newton_two_finger import NewtonTwoFingerController
        for name in ('isaacsim.physics.newton', 'isaacsim.physics.newton.tensors'):
            if not app.get_extension_manager().set_extension_enabled_immediate(name, True):
                raise RuntimeError('Could not enable '+name)
    timeline=omni.timeline.get_timeline_interface()
    controller=None
    rows=[]
    phase='starting'
    if output is not None:
        output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    def record(row):
        if output is not None:rows.append(dict(row,phase=phase))
    async def advance(seconds):
        end=SimulationManager.get_simulation_time()+seconds
        while SimulationManager.get_simulation_time()<end:
            await app.next_update_async()
            if controller and controller.last_error:raise RuntimeError(controller.last_error)
            if not timeline.is_playing():raise RuntimeError('Demo stopped; run it again to restart')
    try:
        timeline.stop()
        block=await create_scene(asset, model=model, assembly=assembly, robot_side_qc=robot_side_qc,
                                 engine=engine)
        timeline.play()
        for _ in range(5):await app.next_update_async()
        if engine == 'newton':
            controller=NewtonTwoFingerController(model=model,on_sample=record)
        else:
            controller=IsaacTwoFingerController('/Gripper/Physics/root_joint',
                '/Gripper/Geometry/left_fingertip_link/ControllerContact',model=model,
                on_sample=record,assembly=assembly)
        controller.start()
        await advance(.15)
        phase='opening';controller.open(force_n,speed_m_s);await wait_for_open(controller,advance)
        piece=RigidPrim(block)
        # Initial placement on the table. Physics owns the workpiece afterwards.
        with use_backend('tensor',raise_on_unsupported=True,raise_on_fallback=True):
            piece.set_world_poses(positions=[workpiece_position(omni.usd.get_context().get_stage())])
            piece.set_velocities(linear_velocities=[[0.,0.,0.]], angular_velocities=[[0.,0.,0.]])
        await advance(.3)
        for cycle in range(cycles):
            phase=f'grip-{cycle+1}'
            print(f'Grip at {force_n:g} N, aperture speed {speed_m_s:g} m/s',flush=True)
            controller.close_grip(force_n,speed_m_s)
            await advance(3.)
            if controller.core.mode!=Mode.BRAKE_HOLD:
                raise RuntimeError('The gripper did not reach a stable grip')
            if engine == 'newton':
                if any(set(controller.pad_contacts[side]) != {block} for side in ('left','right')):
                    raise RuntimeError('Both fingertips must contact the workpiece')
            else:
                require_workpiece_contacts(block)
            if output is not None:
                from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
                await capture_viewport_to_file(get_active_viewport(),
                    str(output/f'{phase}.png')).wait_for_result()
            await advance(1.)
            phase=f'release-{cycle+1}';print('Release and open',flush=True)
            controller.open(force_n,speed_m_s);await wait_for_open(controller,advance)
    finally:
        errors=controller.close() if controller else []
        timeline.stop()
        if output is not None and rows:
            with (output/'motion.csv').open('w') as stream:
                writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
                writer.writeheader();writer.writerows(rows)
        if errors:raise RuntimeError('Drive cleanup failed: '+'; '.join(errors))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',choices=['2fg7','2fg14'],default='2fg7')
    parser.add_argument('--engine', choices=['physx','newton'], default='physx',
                        help='Newton uses MuJoCo CPU and stock outward silicone fingers')
    parser.add_argument('--assembly', choices=['outward_standard_silicone','inward_standard_silicone',
                                               'outward_standard_aluminum','inward_standard_aluminum'],
                        default='outward_standard_silicone', help='Finger mounting and tips; aluminum is 2FG7 only')
    parser.add_argument('--asset',type=Path,help='Local asset matching the selected model and assembly')
    parser.add_argument('--cycles',type=int,default=3)
    parser.add_argument('--force',type=float,default=40.,help='Conventional closing force, 2FG7: 20-140 N; 2FG14: 40-280 N')
    parser.add_argument('--speed',type=float,default=.08,help='Aperture speed in m/s')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--no-robot-side-qc',action='store_true',
                        help='Remove only the robot-side Quick Changer; keep the tool-side half')
    parser.add_argument('--output',type=Path,help='New directory for motion.csv and grip images')
    args=parser.parse_args()
    if args.engine=='newton' and args.assembly!='outward_standard_silicone':
        parser.error('Newton requires the stock outward silicone assembly')
    if not 1<=args.cycles<=20:parser.error('--cycles must be 1-20')
    try:
        peak_aperture_speed(args.speed,args.force,args.model)
        selected_asset = assembly_asset(args.model, args.assembly)
    except ValueError as error:parser.error(str(error))
    if args.asset is None:
        args.asset = selected_asset
    from isaacsim import SimulationApp
    simulation=SimulationApp({'headless':args.headless})
    try:
        task=asyncio.ensure_future(run(args.asset,model=args.model,cycles=args.cycles,force_n=args.force,
            speed_m_s=args.speed,output=args.output,assembly=args.assembly,
            robot_side_qc=not args.no_robot_side_qc,engine=args.engine))
        while simulation.is_running() and not task.done():simulation.update()
        if not task.done():
            task.cancel()
            for _ in range(10):simulation.update()
        task.result()
    finally:
        simulation.close()


if __name__=='__main__':main()
