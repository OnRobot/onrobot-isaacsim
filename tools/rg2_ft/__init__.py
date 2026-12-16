"""Standalone RG2-FT simulation tools; importing this package starts no simulation."""


def driven_finger(stage, root):
    """Find the leader by its drive, not a CAD or finger label."""
    from pxr import UsdPhysics

    joints = [stage.GetPrimAtPath(f'{root}/Physics/{side}_outer_proximal_finger_joint')
              for side in ('left', 'right')]
    drives = [j for j in joints if j and j.HasAPI(UsdPhysics.DriveAPI, 'angular')]
    if not all(j and j.IsActive() and j.IsA(UsdPhysics.RevoluteJoint) for j in joints) or len(drives) != 1:
        raise ValueError(f'Expected two RG2-FT outer joints with one angular drive under {root}')
    return drives[0]


def check_single_mount(stage, root, mount):
    """Reject any second attachment to the world or another rigid body."""
    from pxr import UsdPhysics

    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.Joint) or prim == mount.GetPrim():
            continue
        joint = UsdPhysics.Joint(prim)
        if not joint.GetJointEnabledAttr().Get():
            continue
        bodies = joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets()
        internal = [p.HasPrefix(root.GetPath()) for p in bodies]
        if any(internal) and (len(bodies) != 2 or not all(internal)):
            raise RuntimeError(f"Additional external attachment: {prim.GetPath()}")


def wrist_mounted(stage, root, mount, engine):
    """A fixed wrist owns the base pose. Never fight it with the floating mover."""
    from pxr import Sdf, UsdPhysics

    if not mount or not mount.GetBody0Rel().GetTargets():
        return False
    targets = mount.GetBody0Rel().GetTargets()
    wrist = UsdPhysics.RigidBodyAPI.Get(stage, targets[0]) if len(targets) == 1 else None
    base = stage.GetPrimAtPath(root + '/Geometry/base_link')
    if (engine != 'physx' or not mount.GetJointEnabledAttr().Get() or
            not mount.GetExcludeFromArticulationAttr().Get() or
            not base or not base.HasAPI(UsdPhysics.ArticulationRootAPI) or
            mount.GetPrim().HasAPI(UsdPhysics.ArticulationRootAPI) or
            mount.GetBody1Rel().GetTargets() != [base.GetPath()] or
            not wrist or not wrist.GetPrim().IsActive() or not wrist.GetRigidBodyEnabledAttr().Get() or
            targets[0].HasPrefix(Sdf.Path(root))):
        raise ValueError('A wrist mount requires a separate PhysX gripper articulation '
                         'and an excluded fixed joint to an external rigid body.')
    check_single_mount(stage, stage.GetPrimAtPath(root), mount)
    return True
