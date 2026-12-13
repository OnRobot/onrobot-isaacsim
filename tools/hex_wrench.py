"""Read the tool load on a fixed-base HEX-QC v3 in a PhysX articulation."""
import math
from typing import NamedTuple
import weakref


class WrenchSample(NamedTuple):
    time_s: float
    force_n: tuple
    torque_nm: tuple


class HexWrenchReader:
    """Measure an included fixed joint from the HEX body to the tool.

    The caller must fix the HEX body to the world as the root of one PhysX
    articulation. The reader does not create or verify that anchor. Wrenches
    describe the load on the sensor, in model axes at the black band. They
    are not calibrated device readings. Bind after Play and recreate after Stop.
    """

    def __init__(self, stage, articulation, joint_path):
        import omni.timeline
        import omni.usd
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import Gf, UsdGeom, UsdPhysics

        if (SimulationManager.get_active_physics_engine() != 'physx'
                or not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.)
                or not math.isclose(UsdPhysics.GetStageKilogramsPerUnit(stage), 1.)):
            raise ValueError('HEX wrench measurement requires a PhysX stage in meters and kilograms')
        joint = UsdPhysics.FixedJoint.Get(stage, joint_path)
        if not joint or not joint.GetJointEnabledAttr().Get() or joint.GetExcludeFromArticulationAttr().Get():
            raise ValueError('The HEX measurement joint must be an enabled fixed joint inside the articulation')
        parent, child = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
        links = articulation.link_paths
        if (len(parent) != 1 or len(child) != 1 or len(links) != 1 or not links[0]
                or links[0][0] != str(parent[0]) or str(child[0]) not in links[0][1:]
                or str(joint.GetPath()) not in articulation.joint_paths[0]):
            raise ValueError('Expected one articulation rooted at the HEX body, with the tool downstream')
        band = UsdGeom.Xformable(stage.GetPrimAtPath(parent[0].AppendChild('hex_sensing')))
        if not band:
            raise ValueError('The HEX body must contain its hex_sensing frame')
        world_rotation = UsdGeom.XformCache().GetLocalToWorldTransform(band.GetPrim()).ExtractRotationMatrix()
        if (not Gf.IsClose(world_rotation * world_rotation.GetTranspose(), Gf.Matrix3d(1), 1e-6)
                or not math.isclose(world_rotation.GetDeterminant(), 1., abs_tol=1e-6)):
            raise ValueError('The HEX sensing frame must be rigid and unscaled')
        # USD uses row vectors. Map joint-local axes and origin into band coordinates.
        joint_in_body = Gf.Matrix4d(1).SetRotate(Gf.Rotation(joint.GetLocalRot0Attr().Get()))
        joint_in_body.SetTranslateOnly(Gf.Vec3d(joint.GetLocalPos0Attr().Get()))
        self._joint_in_band = joint_in_body * band.GetLocalTransformation().GetInverse()
        self._index = links[0].index(str(child[0]))
        self._arm, self._stage = articulation, stage
        self._context = omni.usd.get_context()
        self._timeline = omni.timeline.get_timeline_interface()
        self._simulation_time = SimulationManager.get_simulation_time
        self._last_time = float(self._simulation_time())
        self._closed = False
        ref = weakref.ref(self)
        def timeline_event(event):
            obj = ref()
            if obj is not None and event.type == int(omni.timeline.TimelineEventType.STOP):
                obj._closed = True
        self._subscription = self._timeline.get_timeline_event_stream().create_subscription_to_pop(
            timeline_event, name='HEX wrench view lifetime')

    def close(self):
        self._closed = True
        if self._subscription is not None:
            self._subscription.unsubscribe()
            self._subscription = None

    def sample(self):
        """Return one new sample, or None while paused or at the same physics time."""
        from isaacsim.core.experimental.utils.backend import use_backend
        from pxr import Gf

        if (self._closed or self._context.get_stage() != self._stage or self._timeline.is_stopped()
                or not self._arm.is_physics_tensor_entity_valid()):
            self._closed = True
            raise RuntimeError('HEX physics view is no longer live; bind a new reader after Play')
        if not self._timeline.is_playing():
            return None
        now = float(self._simulation_time())
        if not math.isfinite(now) or now < self._last_time:
            self._closed = True
            raise RuntimeError('HEX simulation time reset; bind a new reader')
        if now == self._last_time:
            return None
        with use_backend('tensor', raise_on_unsupported=True, raise_on_fallback=True):
            force, moment = self._arm.get_link_incoming_joint_force(link_indices=[self._index])
            # PhysX reports support on the child. The tool applies the opposite
            # wrench to the sensor. Move its moment from the joint to the band.
            f = self._joint_in_band.TransformDir(Gf.Vec3d(*map(float, -force.numpy()[0, 0])))
            m = self._joint_in_band.TransformDir(Gf.Vec3d(*map(float, -moment.numpy()[0, 0])))
        m += Gf.Cross(self._joint_in_band.ExtractTranslation(), f)
        if not all(map(math.isfinite, (*f, *m))):
            raise RuntimeError('PhysX returned a nonfinite HEX wrench')
        self._last_time = now
        return WrenchSample(now, tuple(f), tuple(m))
