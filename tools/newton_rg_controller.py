"""Use the conventional RG motion profile with Isaac-hosted Newton, MuJoCo CPU."""
import math

if __package__:
    from .newton_control import NativeLeaderDrive, NewtonOwnedController
    from .rg_controller import Config, ConventionalController, Mode, Observation
else:
    from newton_control import NativeLeaderDrive, NewtonOwnedController
    from rg_controller import Config, ConventionalController, Mode, Observation


_RG2 = dict(left_outer_proximal_finger_joint=1., right_finger_cover_joint=1.,
            left_finger_cover_joint=1., left_finger_base_joint=-1., right_finger_base_joint=-1.,
            right_finger_cover_arm_joint=-1., left_finger_cover_arm_joint=-1.,
            right_inner_proximal_finger_joint=1., left_inner_proximal_finger_joint=1.)
_RG6 = dict(left_outer_proximal_finger_joint=1., right_finger_cover_joint=1.,
            left_finger_cover_joint=1., left_finger_base_joint=-1., right_finger_base_link=-1.,
            right_inner_proximal_finger_joint=1., left_inner_proximal_joint=1.)


class _RgDrive(NativeLeaderDrive):
    leader_armature = .03
    passive_armature = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # Snapshot before publishing this owner or writing a drive setting.
        self._capture_settings()

    def _capture_settings(self):
        m = self.model
        self.axis = int(m.jnt_dofadr[self.joint])
        # The raw joint-drive speed preset is not the measured conventional
        # controller. Its reflected motor inertia and passive damping delay
        # short moves; the controlled servo already applies its own damping.
        self.bare_damping = float(m.dof_damping[self.axis])
        self.bare_coupling = (m.eq_solref[self.equalities].copy(), m.eq_solimp[self.equalities].copy())
        self.axes = [self.axis]
        if self.passive_armature is not None:
            self.axes.extend(m.jnt_dofadr[m.eq_obj1id[self.equalities]])
        self.bare_armatures = m.dof_armature[self.axes].copy()

    def activate(self):
        m = self.model
        m.dof_damping[self.axis] = 0.
        m.dof_armature[self.axis] = self.leader_armature
        if self.passive_armature is not None:
            m.dof_armature[self.axes[1:]] = self.passive_armature
        # Keep the passive linkage coupled under load. No follower is actuated.
        m.eq_solref[self.equalities] = (.00834, 1.)
        m.eq_solimp[self.equalities, :2] = .9999
        self.mujoco.mj_setConst(m, self.mujoco.MjData(m))

    def restore(self):
        super().restore()
        m = self.model
        m.dof_damping[self.axis] = self.bare_damping
        m.dof_armature[self.axes] = self.bare_armatures
        m.eq_solref[self.equalities], m.eq_solimp[self.equalities] = self.bare_coupling
        self.mujoco.mj_setConst(m, self.mujoco.MjData(m))


class _Rg6Drive(_RgDrive):
    # The PhysX RG6 has seven nearly unloaded passive hinges. The native
    # Newton default adds reflected inertia to each of those unactuated joints.
    passive_armature = .0001


class NewtonRgController(NewtonOwnedController):
    """Control stock RG rubber tips. Start after Play; close before replacing the stage."""

    def __init__(self, root='/Gripper', *, config=None, on_sample=None):
        config = config or Config()
        if config.model not in ('rg2','rg6') or config.fingertip!='standard_rubber':
            raise ValueError('Newton RG control requires standard rubber tips')
        super().__init__(root, config, ConventionalController(config), on_sample=on_sample)
        self.owner_path = root  # Match the PhysX RG articulation owner.
        self.followers = _RG2 if config.model=='rg2' else _RG6

    def _check_stage(self, stage):
        from pxr import Usd, UsdGeom, UsdPhysics
        root = stage.GetPrimAtPath(self.root)
        if (not root or not root.IsActive() or root.GetAssetInfo().get('name') != 'onrobot_'+self.config.model
                or root.GetAttribute('onrobot:assembly').Get()
                or root.GetVariantSet('Physics').GetVariantSelection() != 'none'
                or root.GetVariantSet('Newton').GetVariantSelection() != 'Enabled'
                or UsdGeom.GetStageMetersPerUnit(stage) != 1. or UsdPhysics.GetStageKilogramsPerUnit(stage) != 1.):
            raise ValueError('Select the stock RG asset and its Newton layer in a metre/kilogram scene')
        physics = root.GetChild('Physics')
        leader = physics.GetChild('finger_joint')
        moving = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.Joint) and not p.IsA(UsdPhysics.FixedJoint)]
        if ({p.GetName() for p in moving} != {'finger_joint', *self.followers} or
                len(moving) != 1+len(self.followers)):
            raise ValueError('Expected the complete stock RG linkage')
        for joint in moving:
            if (joint.GetParent() != physics or not joint.IsA(UsdPhysics.RevoluteJoint)
                    or joint.GetAttribute('physics:axis').Get() != 'Z'):
                raise ValueError('Expected stock RG hinge locations and axes')
            if joint != leader and (joint.GetRelationship('newton:mimicJoint').GetTargets() != [leader.GetPath()]
                    or joint.GetAttribute('newton:mimicCoef0').Get() != 0.
                    or joint.GetAttribute('newton:mimicCoef1').Get() != self.followers[joint.GetName()]):
                raise ValueError(f'Unexpected passive coupling on {joint.GetName()}')
        for attr, expected in [('lowerLimit', self.config.joint_lower_rad), ('upperLimit', self.config.joint_upper_rad)]:
            if not math.isclose(math.radians(leader.GetAttribute('physics:'+attr).Get()), expected, abs_tol=1e-5):
                raise ValueError('The selected joint limits do not match the RG configuration')

    def _make_binding(self, ns):
        drive = _RgDrive if self.config.model=='rg2' else _Rg6Drive
        return drive(ns, self.root, leader='finger_joint', followers=self.followers,
                     pad_links={s:s+'_finger_tip_link' for s in ('left','right')})

    def _validate_positions(self, q):
        if len(q) != 1+len(self.followers):
            raise ValueError('Missing RG linkage feedback')
        self.config.validate_position(q[0])
        for actual, ratio in zip(q[1:], self.followers.values()):
            self.config.validate_position(ratio*actual)
            if abs(ratio*actual-q[0]) > .01:
                raise ValueError('RG linkage feedback violates standard mimic coherence')

    def _hold_drive(self, q):
        c = self.config
        force = self.core.force or min(20.,c.maximum_force_n)
        self.binding.drive(c.motion_stiffness, c.motion_damping, c.torque_limit(force,q[0]), q[0])

    def command(self, aperture_m, force_n=20.):
        self._require_ready()
        self.config.angle(aperture_m)
        self.config.validate_force(force_n)
        try:
            q, _ = self.binding.read()
            self._validate_positions(q)
            self.core.command(aperture_m, force_n, q[0])
            # Match the PhysX command handover: do not leave the old velocity
            # or contact target active until the next physics callback.
            self._hold_drive(q)
        except Exception as error:
            self._fault(error)
            raise

    def open(self, force_n=20.):
        self.command(self.config.maximum_aperture_m, force_n)

    def close_grip(self, force_n=20.):
        self.command(0., force_n)

    def _advance(self, dt, now, q, v, velocity, contacts):
        if self.config.model=='rg6' and dt>1/120+1e-9:
            raise RuntimeError('RG6 control requires at least 120 Hz physics; use 240 Hz for the example')
        if self.core.mode == Mode.IDLE:
            return
        left, right = contacts['left'], contacts['right']
        common = {b for b in left.keys() & right.keys() if min(left[b],right[b]) > .05}
        body = next(iter(common)) if len(common) == 1 else None
        # Slow at a real obstruction even before both pads touch. Only a
        # two-sided contact with the same body qualifies as grip evidence.
        force = max(sum(left.values()),sum(right.values()))
        out = self.core.update(dt, Observation(q[0], velocity, force, True, force > .05))
        self.last_output = out
        if out.mode == Mode.FAULT:
            raise RuntimeError(out.reason)
        c = self.config
        kp,kd = ((c.contact_stiffness,c.contact_damping) if out.mode in (Mode.APPLY_CONTACT,Mode.CONTACT_HOLD)
                 else (c.motion_stiffness,c.motion_damping))
        self.binding.drive(kp,kd,out.torque_limit_nm,out.position_rad,out.velocity_rad_s)
        if self.on_sample:
            self.on_sample(dict(time_s=now, aperture_m=c.aperture(q[0]), angle_rad=q[0], velocity_rad_s=velocity,
                reported_velocity_rad_s=v[0], reference_rad=out.position_rad,reference_velocity_rad_s=out.velocity_rad_s,
                torque_limit_nm=out.torque_limit_nm,contact_force_n=sum(left.values()),right_contact_force_n=sum(right.values()),
                grip_body=body,mode=out.mode.value,reason=out.reason))
