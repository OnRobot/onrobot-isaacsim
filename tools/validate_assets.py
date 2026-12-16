#!/usr/bin/env python3
"""Check a portable OnRobot asset tree, optionally composing its USD stages."""

import argparse
import hashlib
import json
from pathlib import Path
import re
from datetime import date


def verify_interfaces(manifest):
    """Check the public consumer contract and its existing package identity."""
    for model, info in manifest.get('models', {}).items():
        # Legacy inventories can still be checked during catalog migration.
        # Canonical SimReady inventories must carry the consumer interface.
        if 'catalog_packages' not in manifest:
            if model in ('hex', 'vgp20'):
                raise ValueError(f'{model}: expected an explicit evaluation entry')
            continue
        revision = info.get('interface_revision')
        if type(revision) is not int or revision < 1:
            raise ValueError(f'{model}: missing or invalid interface revision')
        physics_kind = info.get('physics_kind', 'actuated')
        if model in ('hex', 'vgp20') and (
                physics_kind != 'rigid' or model in manifest['catalog_packages'] or
                info.get('default_prim') != f'/onrobot_{model}' or
                info.get('rigid_body_path') != f'/onrobot_{model}/Geometry/{model}_body' or
                any(key in info for key in ('passive_joint_paths', 'package_id'))):
            raise ValueError(f'{model}: expected the rigid evaluation interface')
        if physics_kind == 'rigid':
            if (model not in ('vgc10', 'hex', 'vgp20') or not info.get('rigid_body_path') or
                    any(key in info for key in ('coordinate_dimension', 'coordinate_unit',
                                                'driven_joint_path', 'articulation_root'))):
                raise ValueError(f'{model}: invalid rigid-tool interface')
        elif physics_kind == 'passive':
            joints = info.get('passive_joint_paths', [])
            if (model != 'vg10' or not info.get('articulation_root') or
                    not isinstance(joints, list) or len(joints) != 4 or
                    not all(isinstance(path, str) and path.startswith('/onrobot_vg10/Physics/') for path in joints) or
                    len(set(joints)) != 4 or
                    any(key in info for key in ('coordinate_dimension', 'coordinate_unit', 'driven_joint_path'))):
                raise ValueError(f'{model}: invalid passive-tool interface')
        elif physics_kind != 'actuated' or (info.get('coordinate_dimension'), info.get('coordinate_unit')) not in (
                ('linear', 'm'), ('angular', 'rad')):
            raise ValueError(f'{model}: invalid physical coordinate units')
        catalog = manifest['catalog_packages'].get(model)
        if catalog is None:
            # A product can be supported before NVIDIA lists a version. Accept
            # the evaluation label when validating earlier RG2-FT asset packages.
            statuses = ('supported', 'evaluation') if model == 'rg2_ft' else ('evaluation',)
            if (model not in ('3fg15', '3fg25', 'vgc10', 'vg10', 'rg2_ft', 'hex', 'vgp20') or
                    info.get('support_status') not in statuses or
                    info.get('entrypoint') !=
                    f'assets/onrobot_{model}/simready_usd/onrobot_{model}.usda' or
                    info['entrypoint'] not in manifest['files']):
                raise ValueError(f'{model}: missing catalog identity or explicit evaluation entry')
            if info.get('assemblies'):
                raise ValueError(f'{model}: evaluation assemblies are not supported')
            continue
        if model not in ('2fg7', '2fg14', 'rg2', 'rg6', 'rg2_ft'):
            raise ValueError(f'{model}: evaluation model must not claim catalog identity')
        match = re.fullmatch(
            rf'simready\.hf\.[^.]+\.[^.]+\.onrobot_{re.escape(model)}\.'
            r'(\d{4})\.(\d{2})\.(\d{2})_(\d+)', catalog['package_id'])
        if not match or int(match[4]) < 1:
            raise ValueError(f'{model}: invalid SimReady package version')
        date(*map(int, match.groups()[:3]))
        if catalog['entrypoint'] != info['entrypoint']:
            raise ValueError(f'{model}: catalog/model entry points differ')
        if not info['entrypoint'].startswith(catalog['directory'] + '/simready_usd/'):
            raise ValueError(f'{model}: entry point is outside its catalog package')
        assemblies = info.get('assemblies', {})
        if not isinstance(assemblies, dict):
            raise ValueError(f'{model}: assemblies must map names to entry points')
        for name, entry in assemblies.items():
            if (not isinstance(name, str) or not name or not isinstance(entry, str)
                    or not entry.startswith('assets/assemblies/')
                    or entry not in manifest['files']):
                raise ValueError(f'{model}: missing or invalid assembly entry: {name!r}')


def verify_manifest(root):
    root = Path(root).resolve()
    if (root / 'assets').is_symlink() or (root / 'asset_manifest.json').is_symlink():
        raise ValueError('asset directory and manifest must not be symlinks')
    manifest = json.loads((root / 'asset_manifest.json').read_text(encoding='utf-8'))
    if manifest.get('schema_version') != 1 or not manifest.get('files'):
        raise ValueError('unsupported or empty asset manifest')
    actual = set()
    for path in (root / 'assets').rglob('*'):
        if path.is_symlink():
            raise ValueError(f'asset symlinks are not portable: {path}')
        if path.is_file():
            actual.add(path.relative_to(root).as_posix())
    if actual != set(manifest['files']):
        raise ValueError('asset file set differs from the manifest')
    for relative, expected in manifest['files'].items():
        path = root / relative
        content = path.read_bytes()
        if content.startswith(b'version https://git-lfs.github.com/spec/v1'):
            raise ValueError(f'unresolved Git LFS pointer: {relative}')
        if hashlib.sha256(content).hexdigest() != expected:
            raise ValueError(f'asset checksum mismatch: {relative}')
    verify_interfaces(manifest)
    for model, catalog in manifest.get('catalog_packages', {}).items():
        metadata = catalog['directory'] + '/com.nvidia.simready.packaging.json'
        if metadata not in manifest['files']:
            raise ValueError(f'{model}: missing catalog package metadata')
        if json.loads((root / metadata).read_text())['package_id'] != catalog['package_id']:
            raise ValueError(f'{model}: package metadata identity differs from manifest')
    return manifest


def verify_articulation_roots(stage, expected):
    """Require one root, including roots inherited from engine schemas."""
    from pxr import UsdPhysics
    # NewtonArticulationRootAPI includes PhysicsArticulationRootAPI in Isaac.
    # Check its token as well, so plain OpenUSD catches misplaced Newton roots
    # even when that optional schema plugin is not installed.
    declared = [str(prim.GetPath()) for prim in stage.Traverse()
                if {'PhysicsArticulationRootAPI', 'NewtonArticulationRootAPI'} &
                set(prim.GetPrimTypeInfo().GetAppliedAPISchemas())]
    composed = [str(prim.GetPath()) for prim in stage.Traverse()
                if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if declared != [expected] or composed != [expected]:
        raise ValueError(f'unexpected articulation roots: declared={declared}, composed={composed}')
    return composed


def runtime_material_dependencies(stage):
    """Recognize only Isaac's bundled cup shader with a portable fallback.

    Plain OpenUSD cannot resolve Isaac's MDL library. This exception does not
    cover textures, paths to MDL files, or arbitrary external dependencies.
    """
    from pxr import Usd, UsdShade
    dependencies = set()
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        for attr in prim.GetAuthoredAttributes():
            value = attr.Get()
            if getattr(value, 'path', None) != 'OmniSurface.mdl':
                continue
            shader = UsdShade.Shader(prim)
            material = UsdShade.Material(prim.GetParent())
            surface = material.GetSurfaceOutput() if material else None
            mdl_surface = material.GetSurfaceOutput('mdl') if material else None
            source = surface.GetConnectedSource() if surface else None
            mdl_source = mdl_surface.GetConnectedSource() if mdl_surface else None
            if (attr.GetName() != 'info:mdl:sourceAsset' or not shader or not material or
                    shader.GetSourceAssetSubIdentifier('mdl') != 'OmniSurface' or
                    not source or UsdShade.Shader(source[0]).GetIdAttr().Get() != 'UsdPreviewSurface' or
                    not mdl_source or mdl_source[0].GetPrim() != prim):
                raise ValueError('Built-in cup material needs an MDL surface and a USD Preview Surface fallback')
            dependencies.add('OmniSurface.mdl')
            if value.resolvedPath:
                dependencies.add(value.resolvedPath)
    return dependencies


def validate(root, *, manifest_only=False):
    root = Path(root).resolve()
    manifest = verify_manifest(root)
    report = {'status': 'passed', 'file_count': len(manifest['files']),
              'composition_checked': not manifest_only, 'models': {}}
    if manifest_only:
        return report
    if not {'2fg7', '2fg14', 'rg2', 'rg6'}.issubset(manifest.get('models', {})):
        raise ValueError('the composed-stage check requires all four model entries')
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils
    def check_stage(model, info, entrypoint):
        entry = root / entrypoint
        stage = Usd.Stage.Open(str(entry), load=Usd.Stage.LoadAll)
        if not stage or stage.GetCompositionErrors():
            raise ValueError(f'{model}: USD composition failed')
        runtime_dependencies = runtime_material_dependencies(stage)
        layers, dependencies, unresolved = UsdUtils.ComputeAllDependencies(str(entry))
        unresolved = [path for path in unresolved if path not in runtime_dependencies]
        if unresolved:
            raise ValueError(f'{model}: unresolved dependencies: {unresolved}')
        for dependency in [layer.realPath for layer in layers] + list(dependencies):
            if (dependency and dependency not in runtime_dependencies and
                    not Path(dependency).resolve().is_relative_to(root)):
                raise ValueError(f'{model}: external dependency: {dependency}')
        if str(stage.GetDefaultPrim().GetPath()) != info['default_prim']:
            raise ValueError(f'{model}: unexpected default prim')
        if UsdGeom.GetStageMetersPerUnit(stage) != 1.0:
            raise ValueError(f'{model}: expected metre units')
        if info.get('physics_kind') == 'rigid':
            if any(p.HasAPI(UsdPhysics.ArticulationRootAPI) or
                   'NewtonArticulationRootAPI' in p.GetAppliedSchemas() or
                   p.IsA(UsdPhysics.Joint) for p in stage.Traverse()):
                raise ValueError(f'{model}: rigid tool must not contain joints or an articulation')
            bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
            if [str(p.GetPath()) for p in bodies] != [info['rigid_body_path']]:
                raise ValueError(f'{model}: expected one declared rigid body')
            mass = UsdPhysics.MassAPI(bodies[0]).GetMassAttr().Get()
            import math
            if mass is None or not math.isfinite(mass) or mass <= 0:
                raise ValueError(f'{model}: rigid body has no valid mass')
            return {'default_prim': info['default_prim'], 'rigid_body': info['rigid_body_path'],
                    'composed_articulation_roots': [], 'layers': len(layers)}
        composed_roots = verify_articulation_roots(stage, info['articulation_root'])
        if info.get('physics_kind') == 'passive':
            joints = [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
            if sorted(joints) != sorted(info['passive_joint_paths']):
                raise ValueError(f'{model}: passive joint list differs from the asset')
            if any('PhysicsDriveAPI' in schema for prim in stage.Traverse() for schema in prim.GetAppliedSchemas()):
                raise ValueError(f'{model}: passive joints must not have motor drives')
            for path in joints:
                prim = stage.GetPrimAtPath(path)
                if not prim.IsA(UsdPhysics.RevoluteJoint):
                    raise ValueError(f'{model}: expected passive revolute joints')
                joint = UsdPhysics.RevoluteJoint(prim)
                if joint.GetLowerLimitAttr().Get() != 0 or joint.GetUpperLimitAttr().Get() != 270:
                    raise ValueError(f'{model}: passive joint limits must be 0-270 degrees')
            return {'default_prim': info['default_prim'], 'articulation_root': composed_roots[0],
                    'composed_articulation_roots': composed_roots, 'passive_joints': joints, 'layers': len(layers)}
        joint = stage.GetPrimAtPath(info['driven_joint_path'])
        if not joint or not joint.IsA(UsdPhysics.Joint):
            raise ValueError(f'{model}: driven joint is missing')
        if 'coordinate_dimension' in info:
            joint_type = (UsdPhysics.PrismaticJoint if info['coordinate_dimension'] == 'linear'
                          else UsdPhysics.RevoluteJoint)
            if not joint.IsA(joint_type):
                raise ValueError(f'{model}: driven joint type differs from its coordinate units')
        return {'default_prim': info['default_prim'],
                'articulation_root': composed_roots[0],
                'composed_articulation_roots': composed_roots,
                'layers': len(layers)}

    for model, info in manifest['models'].items():
        report['models'][model] = check_stage(model, info, info['entrypoint'])
        for name, entry in info.get('assemblies', {}).items():
            report.setdefault('assemblies', {})[f'{model}/{name}'] = check_stage(
                f'{model}/{name}', info, entry)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--manifest-only', action='store_true',
                        help='Check file integrity without importing USD or Isaac Sim')
    args = parser.parse_args()
    app = None
    try:
        if not args.manifest_only:
            from isaacsim import SimulationApp
            app = SimulationApp({'headless': True})
        print(json.dumps(validate(args.root, manifest_only=args.manifest_only), indent=2))
    finally:
        if app is not None:
            app.close()


if __name__ == '__main__':
    main()
