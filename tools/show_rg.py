#!/usr/bin/env python3
"""Show gradual RG motion, grip and release in Isaac Sim 6.2, without ROS."""
import argparse
import asyncio
import csv
from pathlib import Path

if __package__:
    from .isaac_rg_controller import IsaacRgController
    from .rg_controller import Mode
    from .rg_scene import create_scene, scene_config
    from .rg_configuration import assembly_asset
else:
    from isaac_rg_controller import IsaacRgController
    from rg_controller import Mode
    from rg_scene import create_scene, scene_config
    from rg_configuration import assembly_asset


def require_newton_grip(contacts, block):
    """Contact hold can also mean that one finger met an obstruction."""
    if not all(contacts[side].get(block, 0.) > .05 for side in ('left', 'right')):
        raise RuntimeError('Both fingertips must contact the workpiece')


async def run(asset, *, model='rg2',cycles=3,force_n=20.,output=None,
              fingertip='standard_rubber', robot_side_qc=True, engine='physx'):
    if engine not in ('physx','newton') or (engine == 'newton' and fingertip != 'standard_rubber'):
        raise ValueError('Select PhysX, or Newton with standard rubber tips')
    scene_config(asset, model, fingertip, robot_side_qc=robot_side_qc).validate_force(force_n)
    import omni.kit.app
    import omni.timeline
    from isaacsim.core.experimental.prims import RigidPrim
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import SimulationManager
    app,timeline=omni.kit.app.get_app(),omni.timeline.get_timeline_interface()
    if engine=='newton':
        for name in ('isaacsim.physics.newton','isaacsim.physics.newton.tensors'):
            if not app.get_extension_manager().set_extension_enabled_immediate(name,True):
                raise RuntimeError('Could not enable '+name)
    controller=None;rows=[];phase='starting'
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
    async def command(gap,expected):
        controller.command(gap,force_n)
        end=SimulationManager.get_simulation_time()+15.
        while SimulationManager.get_simulation_time()<end:
            await advance(.02)
            if controller.core.mode==expected:return
        raise RuntimeError('The gripper did not finish the requested motion')
    try:
        timeline.stop()
        cfg,block=await create_scene(asset,model=model,fingertip=fingertip,
                                     robot_side_qc=robot_side_qc,engine=engine)
        if engine == 'newton':
            # Place the free workpiece on a stationary pedestal. A wide table
            # at this height can contact the moving linkage beside the block.
            import omni.usd
            from pxr import Gf, UsdGeom, UsdPhysics
            stage=omni.usd.get_context().get_stage()
            z={'rg2':.17857,'rg6':.14}[model]
            for path,height in ((block,z),('/Table',z-.046)):
                pose=UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()[0]
                pose.Set(Gf.Vec3d(0.,0.,height))
            stage.GetPrimAtPath('/Table').RemoveAPI(UsdPhysics.RigidBodyAPI)
            UsdGeom.Xformable(stage.GetPrimAtPath('/Table/Shape')).GetOrderedXformOps()[0].Set(Gf.Vec3f(.038,.038,.02))
        else:
            # Construct physics wrappers before Play, not while measuring a grip.
            tip=RigidPrim('/Gripper/Geometry/left_finger_tip_link')
            table,piece=RigidPrim('/Table'),RigidPrim(block)
        timeline.play()
        for _ in range(5):await app.next_update_async()
        if engine == 'newton':
            if __package__:
                from .newton_rg_controller import NewtonRgController
            else:
                from newton_rg_controller import NewtonRgController
            controller=NewtonRgController('/Gripper',config=cfg,on_sample=record)
        else:
            controller=IsaacRgController('/Gripper','/Gripper/Geometry/left_finger_tip_link/ControllerContact',
                                        config=cfg,on_sample=record)
        controller.start();await advance(.15)
        if engine == 'physx':
            await command(.062,Mode.POSITION_DONE)
            with use_backend('tensor',raise_on_unsupported=True,raise_on_fallback=True):
                # Keep the block's top below the metal fingertip mounting bracket.
                height=float(tip.get_world_poses()[0].numpy()[0,2])-.026
        phase='opening';await command(.08,Mode.POSITION_DONE)
        # Place the resting workpiece once, before closing. Contact physics owns
        # it throughout every grip and release.
        if engine == 'physx':
            with use_backend('tensor',raise_on_unsupported=True,raise_on_fallback=True):
                table.set_world_poses(positions=[[0.,0.,height-.046]])
                piece.set_world_poses(positions=[[0.,0.,height]])
                piece.set_velocities(linear_velocities=[[0.,0.,0.]],angular_velocities=[[0.,0.,0.]])
        await advance(.3)
        for cycle in range(cycles):
            phase=f'grip-{cycle+1}'
            print(f'{model.upper()}: close with {force_n:g} N target',flush=True)
            await command(0.,Mode.CONTACT_HOLD);await advance(1.)
            if engine == 'newton':
                require_newton_grip(controller.pad_contacts, block)
            if output is not None:
                from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
                await capture_viewport_to_file(get_active_viewport(),str(output/f'{phase}.png')).wait_for_result()
            phase=f'release-{cycle+1}';print('Release and open',flush=True)
            await command(.08,Mode.POSITION_DONE);await advance(.7)
    finally:
        errors=controller.close() if controller else []
        timeline.stop()
        if output is not None and rows:
            with (output/'motion.csv').open('w') as stream:
                writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        if errors:raise RuntimeError('Drive cleanup failed: '+'; '.join(errors))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',choices=['rg2','rg6'],default='rg2')
    parser.add_argument('--engine',choices=['physx','newton'],default='physx')
    parser.add_argument('--fingertip',choices=['standard_rubber','x_shape'],default='standard_rubber',
                        help='Inward-mounted tip configuration; X-tip control is experimental')
    parser.add_argument('--asset',type=Path,help='Local matching assembly; defaults to this repository')
    parser.add_argument('--force',type=float,default=20.,help='Force target in N; also selects unloaded speed')
    parser.add_argument('--cycles',type=int,default=3)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--no-robot-side-qc', action='store_true',
                        help='Remove the robot-side Quick Changer')
    parser.add_argument('--output',type=Path,help='New directory for motion.csv and grip images')
    args=parser.parse_args()
    if not 1<=args.cycles<=20:parser.error('--cycles must be 1-20')
    asset=args.asset or assembly_asset(args.model,args.fingertip)
    try:scene_config(asset,args.model,args.fingertip,
                     robot_side_qc=not args.no_robot_side_qc).validate_force(args.force)
    except ValueError as error:parser.error(str(error))
    from isaacsim import SimulationApp
    simulation=SimulationApp({'headless':args.headless})
    try:
        task=asyncio.ensure_future(run(asset,model=args.model,cycles=args.cycles,force_n=args.force,
                                      output=args.output,fingertip=args.fingertip,
                                      robot_side_qc=not args.no_robot_side_qc,engine=args.engine))
        while simulation.is_running() and not task.done():simulation.update()
        if not task.done():
            task.cancel()
            for _ in range(10):simulation.update()
        task.result()
    finally:simulation.close()


if __name__=='__main__':main()
