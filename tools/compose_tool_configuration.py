#!/usr/bin/env python3
"""Compose a resolved gripper assembly without ROS or hardware I/O.

Run with Isaac Sim's Python. Input is the YAML emitted by the offline
resolve_tool_configuration CLI, not an unvalidated customer configuration.
This does not grant custom fingers a payload rating.
"""
from pathlib import Path
import math


def compose(resolved, repository, output):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
    repository, output = Path(repository).resolve(), Path(output).resolve()
    if output.exists():
        raise ValueError('Output already exists; choose a new assembly filename')
    model = resolved.get('model')
    if model in ('rg2', 'rg6'):
        if 'attachments' in resolved:
            return _compose_rg_boxes(resolved, repository, output)
        extension=resolved.get('extension','none')
        tip=resolved.get('fingertip')
        if (resolved.get('kind') != 'standard' or
                resolved.get('mounting') != 'inward' or
                extension not in ('none','50mm','100mm') or
                tip not in ('standard_rubber','x_rubber') or
                (extension=='none' and tip!='x_rubber') or
                'contact_material' in resolved):
            raise ValueError('RG composition requires a supported inward X-tip or extension selection')
        name=model+('_'+extension if extension!='none' else '')+('_x' if tip=='x_rubber' else '_standard')+'_inward'
        entry = repository / f'assets/assemblies/{name}.usda'
        if not entry.is_file():
            raise ValueError(f'Missing canonical {model} X-tip assembly')
        source = Usd.Stage.Open(str(entry))
        if (not source or source.GetCompositionErrors() or
                source.GetDefaultPrim().GetAttribute('onrobot:assemblyHash').Get() !=
                resolved.get('assembly_hash')):
            raise ValueError('RG assembly content does not match the resolved configuration')
        output.parent.mkdir(parents=True, exist_ok=True)
        stage = Usd.Stage.CreateNew(str(output))
        UsdGeom.SetStageMetersPerUnit(stage, 1.); UsdGeom.SetStageUpAxis(stage, 'Z')
        root = stage.DefinePrim(f'/onrobot_{model}', 'Xform')
        root.GetReferences().AddReference(str(entry)); stage.SetDefaultPrim(root)
        stage.GetRootLayer().customLayerData = {
            'assembly_hash': resolved['assembly_hash'],
            'planning_profile_hash': resolved['planning_profile']['profile_hash'],
            'physical_verification': 'not_established'}
        if stage.GetCompositionErrors():
            raise ValueError('RG assembly composition failed')
        stage.GetRootLayer().Save()
        return stage
    model_geometry = {
        '2fg7': {'stroke': .019, 'base_x': .0115, 'base_z': .11299},
        '2fg14': {'stroke': .025, 'base_x': .017995, 'base_z': .117},
    }
    if model not in model_geometry or not resolved.get('assembly_hash'):
        raise ValueError('A resolved 2FG7 or 2FG14 configuration is required')
    geometry = model_geometry[model]
    root_path = f'/onrobot_{model}'
    aluminum = resolved.get('fingertip') == 'standard_aluminum' and model == '2fg7'
    stock = resolved.get('fingertip') == 'standard_silicone' or aluminum
    if stock and (resolved.get('kind') != 'standard' or 'contact_material' in resolved):
        raise ValueError('Canonical USD fingertips require a standard selection; '
                         'custom USD fingers need explicit box attachments')
    if not stock and not resolved.get('capabilities', {}).get('custom_dynamics'):
        raise ValueError('Custom physics requires a map, two box masses and contact material')
    p = resolved['consumer_parameters']
    lo, hi = p['physical_min'], p['physical_max']
    if not all(math.isfinite(v) for v in (lo, hi)) or not 0 <= lo < hi <= geometry['stroke']:
        raise ValueError('Invalid physical travel interval')
    inward = resolved['mounting'] == 'inward'
    inward_entries = {
        '2fg7': 'assets/assemblies/2fg7_inward.usda',
        '2fg14': 'assets/assemblies/2fg14_inward.usda',
    }
    entry = repository / (f'assets/assemblies/{model}_aluminum_{resolved["mounting"]}.usda'
                          if aluminum else inward_entries[model] if stock and inward
                          else f'assets/onrobot_{model}/simready_usd/onrobot_{model}.usda')
    if not entry.is_file():
        raise ValueError(f'Missing canonical {model} asset')
    if stock:
        source = Usd.Stage.Open(str(entry))
        if (not source or source.GetCompositionErrors() or
                source.GetDefaultPrim().GetAttribute('onrobot:assemblyHash').Get() !=
                resolved['assembly_hash']):
            raise ValueError(f'{model} assembly content does not match the resolved configuration')
    if not stock:
        from pxr import PhysxSchema
        for a in resolved['attachments'].values():
            if a['shape'] != 'box' or any(a['rpy_rad']):
                raise ValueError('Custom physics currently supports axis-aligned boxes only')
    output.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(output))
    UsdGeom.SetStageMetersPerUnit(stage, 1.); UsdGeom.SetStageUpAxis(stage, 'Z')
    root = stage.DefinePrim(root_path, 'Xform')
    root.GetReferences().AddReference(str(entry)); stage.SetDefaultPrim(root)
    if not stock:
        # A custom pad does not share the stock contact center or opening.
        stage.OverridePrim(root_path + '/Geometry/base_link/grasp_site').SetActive(False)
    stage.GetRootLayer().customLayerData = {'assembly_hash': resolved['assembly_hash'],
        'planning_profile_hash': resolved['planning_profile']['profile_hash'],
        'physical_verification': 'not_established'}
    def set_link_position(path, sign):
        prim = stage.GetPrimAtPath(path)
        position = Gf.Vec3d(sign * (geometry['base_x'] + hi), 0, geometry['base_z'])
        translate = prim.GetAttribute('xformOp:translate')
        if translate:
            translate.Set(position)
            return
        matrix_attr = prim.GetAttribute('xformOp:transform')
        if not matrix_attr:
            raise ValueError(f'Cannot position configured link {path}')
        matrix = Gf.Matrix4d(matrix_attr.Get())
        matrix.SetTranslateOnly(position)
        matrix_attr.Set(matrix)

    for side, sign, joint_name in [('right', 1, 'finger_stroke'), ('left', -1, 'left_finger_base_joint')]:
        base_path = f'{root_path}/Geometry/{side}_finger_base_link'
        base = stage.GetPrimAtPath(base_path)
        set_link_position(base_path, sign)
        joint = stage.GetPrimAtPath(f'{root_path}/Physics/{joint_name}')
        joint.GetAttribute('physics:lowerLimit').Set(lo)
        joint.GetAttribute('physics:upperLimit').Set(hi)
        joint.CreateAttribute('state:linear:physics:position', Sdf.ValueTypeNames.Float,
                              custom=False).Set(hi)
        if side == 'right':
            joint.GetAttribute('drive:linear:physics:targetPosition').Set(hi)
        # A named frame is stable whether the selected fingers are stock/custom.
        UsdGeom.Xform.Define(stage, base_path + '/' + side + '_finger_mount')
        if stock:
            set_link_position(f'{root_path}/Geometry/{side}_fingertip_link', sign)
            continue
        stage.GetPrimAtPath(f'{root_path}/Geometry/{side}_fingertip_link').SetActive(False)
        stage.GetPrimAtPath(f'{root_path}/Physics/{side}_fingertip_joint').SetActive(False)
        a = resolved['attachments'][side]
        tf = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        path = f'{root_path}/Geometry/{side}_custom_finger'
        body = UsdGeom.Xform.Define(stage, path)
        body.AddTranslateOp().Set(tf.Transform(Gf.Vec3d(*a['xyz_m'])))
        body.AddOrientOp().Set(Gf.Quatf(tf.ExtractRotationQuat()))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim()); mass.CreateMassAttr(a['mass_kg'])
        x, y, z = a['size_m']; m = a['mass_kg']
        mass.CreateCenterOfMassAttr(Gf.Vec3f(0))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(m*(y*y+z*z)/12, m*(x*x+z*z)/12, m*(x*x+y*y)/12))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(1))
        UsdPhysics.FilteredPairsAPI.Apply(body.GetPrim()).CreateFilteredPairsRel().SetTargets([base.GetPath()])
        box = UsdGeom.Cube.Define(stage, path+'/shape'); box.CreateSizeAttr(1.)
        box.AddScaleOp().Set(Gf.Vec3d(*a['size_m'])); box.CreateDisplayColorAttr([(.49, .53, .56)])
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
        fixed = UsdPhysics.FixedJoint.Define(stage, f'{root_path}/Physics/{side}_custom_finger_joint')
        fixed.CreateBody0Rel().SetTargets([base.GetPath()]); fixed.CreateBody1Rel().SetTargets([body.GetPath()])
        fixed.CreateLocalPos0Attr(Gf.Vec3f(*a['xyz_m'])); fixed.CreateLocalRot0Attr(Gf.Quatf(1))
        fixed.CreateLocalPos1Attr(Gf.Vec3f(0)); fixed.CreateLocalRot1Attr(Gf.Quatf(1))
        material = UsdShade.Material.Define(
            stage, f'{root_path}/Physics/custom_contact_material')
        physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        values = resolved['contact_material']
        physics.CreateStaticFrictionAttr(values['static_friction'])
        physics.CreateDynamicFrictionAttr(values['dynamic_friction'])
        physics.CreateRestitutionAttr(values['restitution'])
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('average')
        UsdShade.MaterialBindingAPI.Apply(body.GetPrim()).Bind(material, materialPurpose='physics')
    if stage.GetCompositionErrors():
        raise ValueError('Assembly composition failed')
    stage.GetRootLayer().Save()
    return stage


def _compose_rg_boxes(resolved, repository, output):
    """Replace the fixed tip bodies' geometry; never replace the RG mechanism."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
    model=resolved['model']; attachments=resolved['attachments']
    if (resolved.get('kind')!='custom' or not resolved.get('assembly_hash') or
            not resolved.get('capabilities',{}).get('custom_dynamics') or
            set(attachments)!={'left','right'}):
        raise ValueError('Custom RG physics requires two mapped box masses and contact material')
    for a in attachments.values():
        if (a['shape']!='box' or any(a['rpy_rad']) or len(a['size_m'])!=3 or
                any(not math.isfinite(v) or v<=0 for v in a['size_m']) or
                not math.isfinite(a['mass_kg']) or a['mass_kg']<=0):
            raise ValueError('Custom RG physics requires finite axis-aligned box attachments')
    p=resolved['consumer_parameters'];lo,hi=p['physical_min'],p['physical_max']
    maximum=1.2978487644385668 if model=='rg6' else 1.3136012652574625
    if not all(math.isfinite(v) for v in (lo,hi)) or not 0<=lo<hi<=maximum:
        raise ValueError('Invalid RG physical travel interval')
    entry=repository/f'assets/onrobot_{model}/simready_usd/onrobot_{model}.usda'
    if not entry.is_file():
        raise ValueError(f'Missing canonical {model} asset')
    output.parent.mkdir(parents=True,exist_ok=True)
    stage=Usd.Stage.CreateNew(str(output));path=f'/onrobot_{model}'
    UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
    root=stage.DefinePrim(path,'Xform');root.GetReferences().AddReference(str(entry))
    stage.SetDefaultPrim(root)
    stage.OverridePrim(path+'/Geometry/base_link/grasp_site').SetActive(False)
    root.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx_parallel_grip_tip_contact')
    if root.GetAttribute('extentsHint'):root.GetAttribute('extentsHint').Block()
    stage.GetRootLayer().customLayerData={'assembly_hash':resolved['assembly_hash'],
        'planning_profile_hash':resolved['planning_profile']['profile_hash'],
        'physical_verification':'not_established'}
    for name in ('finger_joint','left_outer_proximal_finger_joint'):
        joint=stage.GetPrimAtPath(path+'/Physics/'+name)
        joint.GetAttribute('physics:lowerLimit').Set(math.degrees(lo))
        joint.GetAttribute('physics:upperLimit').Set(math.degrees(hi))
    # Canonical tip frames are the stable mounts rotated +90 deg around X.
    # Custom box coordinates belong to the mounts, not to a stock tip frame.
    rotation=Gf.Rotation(Gf.Vec3d(1,0,0),-90)
    material=UsdShade.Material.Define(stage,path+'/Physics/custom_contact_material')
    physics=UsdPhysics.MaterialAPI.Apply(material.GetPrim());values=resolved['contact_material']
    physics.CreateStaticFrictionAttr(values['static_friction'])
    physics.CreateDynamicFrictionAttr(values['dynamic_friction'])
    physics.CreateRestitutionAttr(values['restitution'])
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('average')
    for side,a in attachments.items():
        link=stage.GetPrimAtPath(path+f'/Geometry/{side}_finger_tip_link')
        for child in list(link.GetChildren()):child.SetActive(False)
        center=rotation.TransformDir(Gf.Vec3d(*a['xyz_m']))
        m=a['mass_kg'];x,y,z=a['size_m']
        mass=UsdPhysics.MassAPI(link);mass.CreateMassAttr(m)
        mass.CreateCenterOfMassAttr(Gf.Vec3f(center))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(m*(y*y+z*z)/12,m*(x*x+z*z)/12,m*(x*x+y*y)/12))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(rotation.GetQuat()))
        mount=UsdGeom.Xform.Define(stage,str(link.GetPath())+'/'+side+'_finger_mount')
        mount.AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        box=UsdGeom.Cube.Define(stage,str(mount.GetPath())+'/custom_finger')
        box.CreateSizeAttr(1.);box.AddTranslateOp().Set(Gf.Vec3d(*a['xyz_m']))
        box.AddScaleOp().Set(Gf.Vec3d(*a['size_m']))
        box.CreateDisplayColorAttr([(.49,.53,.56)])
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
        collision=PhysxSchema.PhysxCollisionAPI.Apply(box.GetPrim())
        collision.CreateContactOffsetAttr(.0001);collision.CreateRestOffsetAttr(0.)
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material,materialPurpose='physics')
    if stage.GetCompositionErrors():raise ValueError('Custom RG composition failed')
    stage.GetRootLayer().Save()
    return stage


if __name__ == '__main__':
    import argparse
    import subprocess
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resolved', type=Path, required=True, help='Validated resolver YAML')
    parser.add_argument('--resolver', type=Path, required=True, help='Standalone resolve_tool_configuration executable')
    parser.add_argument('--output', type=Path, required=True, help='New USD file; references the asset repository')
    parser.add_argument('--repository', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    verified = subprocess.run([str(args.resolver), '--resolved-file', str(args.resolved)],
                              check=True, capture_output=True, text=True, timeout=30)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    try:
        compose(yaml.safe_load(verified.stdout), args.repository, args.output)
        print(f'Created {args.output}')
    finally:
        app.close()
