#!/usr/bin/env python3
"""Show a configured vacuum gripper in Isaac Sim 6.2, without ROS.

The scene holds the tool at its mount for inspection. Vacuum, seal and payload
behavior are not simulated. Close the window to exit.
"""
import argparse
import asyncio
import json
from pathlib import Path
from preview_lighting import add_preview_lighting


def _mount_articulation(body, mount):
    """Make the scene's world joint the fixed articulation root."""
    from pxr import Sdf, UsdPhysics
    body.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    UsdPhysics.ArticulationRootAPI.Apply(mount)
    mount.SetMetadata('apiSchemas', Sdf.TokenListOp.Create(
        prependedItems=list(mount.GetAppliedSchemas()) + ['PhysxArticulationAPI']))
    for attr in body.GetAuthoredAttributes():
        if attr.GetName().startswith('physxArticulation:'):
            mount.CreateAttribute(attr.GetName(), attr.GetTypeName()).Set(attr.Get())


async def run(asset, layout=None, output=None, *, model='vgc10'):
    """Create a preview in the caller's owned application."""
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    from isaacsim.core.version import get_version

    if model not in ('vgc10', 'vg10'):
        raise ValueError('Choose vgc10 or vg10')
    if output is not None:
        output = Path(output).resolve()
        output.mkdir(parents=True, exist_ok=False)
    context, app = omni.usd.get_context(), omni.kit.app.get_app()
    omni.timeline.get_timeline_interface().stop()
    await context.new_stage_async()
    stage = context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, 'Z')
    tool = stage.DefinePrim('/Gripper', 'Xform')
    tool.GetReferences().AddReference(str(Path(asset).resolve()))
    if stage.GetCompositionErrors():
        raise RuntimeError('The vacuum gripper asset could not be loaded')
    selection = tool.GetVariantSet('CupLayout' if model == 'vgc10' else 'Configuration')
    if layout is not None:
        if layout not in selection.GetVariantNames():
            raise ValueError('Unknown configuration; choose ' + ', '.join(selection.GetVariantNames()))
        selection.SetVariantSelection(layout)
    tool.GetVariantSet('Physics').SetVariantSelection('physx')
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    body_path = f'/Gripper/Geometry/{model}_body'
    if len(bodies) != (1 if model == 'vgc10' else 5) or not stage.GetPrimAtPath(body_path):
        raise ValueError('The preview has unexpected rigid bodies')
    # This scene mount is separate from the portable tool asset. It represents
    # fastening the Quick Changer to a stationary support, not a suction grip.
    joint = UsdPhysics.FixedJoint.Define(stage, '/PreviewMount')
    joint.CreateBody1Rel().SetTargets([body_path])
    if model == 'vg10':
        _mount_articulation(stage.GetPrimAtPath(body_path), joint.GetPrim())
    UsdPhysics.Scene.Define(stage, '/PhysicsScene').CreateGravityMagnitudeAttr(9.81)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(tool).ComputeAlignedRange()
    center, radius = bounds.GetMidpoint(), bounds.GetSize().GetLength() * .5
    add_preview_lighting(stage, center, radius)
    camera = UsdGeom.Camera.Define(stage, '/Viewer/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001, 100.))
    camera.CreateFocalLengthAttr(50.)
    eye = center + Gf.Vec3d(1.4, -2., -1.4).GetNormalized() * radius * 5.4
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(
        Gf.Matrix4d().SetLookAt(eye, center, Gf.Vec3d(0, 0, -1)).GetInverse())
    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError('A rendering viewport is required')
    viewport.camera_path = str(camera.GetPath())
    viewport.fill_frame, viewport.resolution = False, (1000, 900)
    for _ in range(60):
        await app.next_update_async()
    report = {'status': 'passed', 'model': model, 'runtime': list(get_version()),
              'layout': selection.GetVariantSelection(), 'vacuum_behavior': 'not_modeled'}
    if output is not None:
        await asyncio.wait_for(capture_viewport_to_file(viewport, str(output / 'preview.png')).wait_for_result(), 90.)
        (output / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=('vgc10', 'vg10'), default='vgc10')
    parser.add_argument('--layout', help='Named cup/arm configuration; use the asset default when omitted')
    parser.add_argument('--asset', type=Path, help='Custom asset; otherwise use the selected model')
    parser.add_argument('--output', type=Path, help='New directory for a screenshot and result')
    parser.add_argument('--headless', action='store_true', help='Render without a window, then exit')
    args = parser.parse_args()
    if args.asset is None:
        args.asset = Path(__file__).resolve().parents[1] / (
            f'assets/onrobot_{args.model}/simready_usd/onrobot_{args.model}.usda')
    if not args.asset.is_file():
        parser.error('Asset entry point does not exist: ' + str(args.asset))
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})
    try:
        job = asyncio.ensure_future(run(args.asset, args.layout, args.output, model=args.model))
        while app.is_running() and not job.done():
            app.update()
        if not job.done():
            raise RuntimeError('The application closed before the preview was ready')
        print(json.dumps(job.result(), indent=2))
        if not args.headless:
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == '__main__':
    main()
