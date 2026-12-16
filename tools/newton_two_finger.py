"""Stock two-finger conventional controllers for Isaac-hosted Newton, MuJoCo CPU."""

from dataclasses import replace

if __package__:
    from .newton_control import NativeLeaderDrive, NewtonOwnedController
    from .isaac_two_finger_controller import peak_aperture_speed
    from .two_finger_configuration import config_for_assembly, validate_configuration
    from .two_finger_controller import ConventionalController, Mode, Observation
else:
    from newton_control import NativeLeaderDrive, NewtonOwnedController
    from isaac_two_finger_controller import peak_aperture_speed
    from two_finger_configuration import config_for_assembly, validate_configuration
    from two_finger_controller import ConventionalController, Mode, Observation


class _Drive(NativeLeaderDrive):
    def __init__(self, ns, root):
        super().__init__(ns, root, leader='finger_stroke', followers={'left_finger_base_joint': 1.},
                         pad_links={s:s+'_fingertip_link' for s in ('left','right')})
        self.coupling = self.equalities[0]
        self.original_ref = self.model.eq_solref[self.coupling].copy()
        self.original_imp = self.model.eq_solimp[self.coupling].copy()

    def activate(self):
        # The generated equality lets the idle jaw yield almost 10 mm at 20 N.
        # Stiffen this instance's coupling, not its contact materials or follower drive.
        self.model.eq_solref[self.coupling] = (.00834, 1.)
        self.model.eq_solimp[self.coupling, :2] = .9999

    def restore(self):
        try:
            super().restore()
        finally:
            self.model.eq_solref[self.coupling] = self.original_ref
            self.model.eq_solimp[self.coupling] = self.original_imp


class NewtonTwoFingerController(NewtonOwnedController):
    """Drive stock outward silicone tips after Play. Close before replacing the stage."""

    def __init__(self, root='/Gripper', *, model='2fg7', on_sample=None, mount_joint_path=None):
        config = config_for_assembly(model)
        super().__init__(root, config, ConventionalController(config), on_sample=on_sample)
        self.mount_joint_path = mount_joint_path

    def _check_stage(self, stage):
        validate_configuration(stage, self.root, self.config.model, engine='newton', mount_joint_path=self.mount_joint_path)

    def _make_binding(self, ns):
        return _Drive(ns, self.root)

    def command(self, aperture_m, force_n=40., speed_m_s=.08):
        self._require_ready()
        cap = peak_aperture_speed(speed_m_s, force_n, self.config.model)
        self.config.aperture_to_stroke(aperture_m)
        try:
            q, _ = self.binding.read()
            self._validate_positions(q)
            self.core.command(aperture_m, cap, force_n, q[0])
            if self.preload is not None:
                # The callback runs after the solve. Release the old closing
                # preload before the next solve, not one physics step later.
                self._hold_drive(q)
            self.preload = None
            self.last_output = None
        except Exception as error:
            self._fault(error)
            raise

    def open(self, force_n=40., speed_m_s=.08):
        self.command(self.config.stroke_to_aperture(self.config.stroke_max_m), force_n, speed_m_s)

    def close_grip(self, force_n=40., speed_m_s=.08):
        self.command(self.config.closed_aperture_m, force_n, speed_m_s)

    def _validate_positions(self, q):
        if len(q) != 2:
            raise ValueError('Expected independent measurements from both jaws')
        for position in q:
            self.config.validate_stroke(position)

    def _hold_drive(self, q):
        c = self.config
        self.binding.drive(c.position_kp_n_m, c.position_kd_n_s_m, c.max_position_effort_n, q[0])

    def _advance(self, dt, now, q, v, velocity, contacts):
        left, right = self.pad_contacts['left'], self.pad_contacts['right']
        common = {body for body in left.keys() & right.keys() if min(left[body],right[body])>0.}
        # A one-sided collision is a real reading, but not a two-jaw grasp.
        body = next(iter(common)) if len(common) == 1 else None
        force = left[body] if body is not None else 0.
        c = self.config
        if self.core.mode == Mode.IDLE:
            return
        out = self.core.update(float(dt), Observation(q[0], velocity, force, True, force > 0.,
                                                      right[body] if body is not None else 0.))
        # The drive follows the leader, but measured aperture includes both jaws.
        self.last_output = replace(out, aperture_m=c.closed_aperture_m + sum(q))
        if out.mode == Mode.FAULT:
            raise RuntimeError(out.reason)
        if out.mode in (Mode.APPLY_FORCE, Mode.BRAKE_HOLD):
            if out.mode == Mode.APPLY_FORCE or self.preload is None:
                self.preload = c.force_drive_target_m(q[0], out.effort_n)
            self.binding.drive(c.force_drive_stiffness_n_m, c.force_drive_damping_n_s_m,
                               c.max_joint_effort_n, self.preload)
        elif out.velocity_target_m_s is not None:
            limit = self._travel_limit(c.max_motion_effort_n, velocity, out.velocity_target_m_s-velocity)
            self.binding.drive(0., c.motion_kp_n_s_m, limit, q[0], out.velocity_target_m_s)
        elif out.position_target_m is not None:
            effort = c.position_kp_n_m*(out.position_target_m-q[0])-c.position_kd_n_s_m*velocity
            limit = self._travel_limit(c.max_position_effort_n, velocity, effort)
            self.binding.drive(c.position_kp_n_m, c.position_kd_n_s_m, limit, out.position_target_m)
        else:
            self.binding.drive(0., 0., c.max_joint_effort_n, q[0], effort=out.effort_n)
        if self.on_sample is not None:
            self.on_sample(dict(time_s=now, aperture_m=self.last_output.aperture_m, velocity_m_s=sum(v),
                               reported_velocity_m_s=sum(v), contact_force_n=sum(left.values()),
                               right_contact_force_n=sum(right.values()), grip_body=body,
                               grip_left_force_n=left.get(body), grip_right_force_n=right.get(body),
                               mode=out.mode.value,
                               requested_effort_n=out.effort_n, reason=out.reason))

    def _travel_limit(self, ordinary, velocity, correction):
        # The bare Newton drive has reflected armature. Brake that extra inertia
        # during travel, without increasing the closing effort against a workpiece.
        if abs(velocity) > .002 and velocity*correction < 0.:
            return min(self.config.max_joint_effort_n, ordinary+self.binding.armature*self.config.deceleration_m_s2)
        return ordinary


class Newton2FG7Controller(NewtonTwoFingerController):
    """The stock 2FG7 entry point."""

    def __init__(self, root='/Gripper', *, on_sample=None, mount_joint_path=None):
        super().__init__(root, model='2fg7', on_sample=on_sample, mount_joint_path=mount_joint_path)
