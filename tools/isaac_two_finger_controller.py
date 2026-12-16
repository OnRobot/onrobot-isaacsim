"""Conventional 2FG7 and 2FG14 motion and contact control for Isaac Sim 6.2 / PhysX.

Start after physics is playing and the articulation is initialized. Use one
controller per articulation. All distances and velocities are in SI units.
The controller changes live drive settings only; it does not save asset files.
"""
if __package__:
    from .two_finger_configuration import validate_articulation, config_for_assembly
    from .two_finger_controller import Config, ConventionalController, Mode, Observation, _finite
    from .isaac_gripper_runtime import IsaacGripperRuntime, _runtime
else:
    from two_finger_configuration import validate_articulation, config_for_assembly
    from two_finger_controller import Config, ConventionalController, Mode, Observation, _finite
    from isaac_gripper_runtime import IsaacGripperRuntime, _runtime

def peak_aperture_speed(request_m_s, force_n, model="2fg7"):
    """Approximate the unloaded peak for the selected model at the selected conventional force.

    Low requests use the minimum measured motion speed. Higher requests stop
    increasing when the force-dependent motion limit is reached. This is an
    approximation for the standard mechanism, not a certified velocity limit.
    """
    config = Config.for_model(model)
    if not _finite(request_m_s) or request_m_s <= 0:
        raise ValueError('Aperture speed must be finite and greater than zero')
    config.validate_force(force_n)
    # Rounded endpoints of the Tool API's measured full-travel speed estimate.
    # The private validation compares these bounds with the current SDK and
    # physical traces. This module does not need the SDK at runtime.
    if model == "2fg14":
        # Physical speed curves only. Take the faster of the independently
        # measured opening and closing limits, rounded to 0.001 mm/s.
        maximum = max(min(.338846, .0930034+(force_n-40.)*.00280963),
                      min(.339334, .0927371+(force_n-40.)*.00281825))
        return min(maximum, max(.0160855, request_m_s))
    maximum = min(.346631, .0863128 + (force_n - 20) * .00609767)
    return min(maximum, max(.0403599, request_m_s))


class IsaacTwoFingerController(IsaacGripperRuntime):
    """Apply one controller to a physical finger_stroke joint.

    Outward silicone is the default. For a canonical inward 2FG7 or 2FG14 assembly,
    pass ``assembly='inward_standard_silicone'``. For 2FG7 aluminum tips, use
    ``outward_standard_aluminum`` or ``inward_standard_aluminum``.
    All selections use external closing grip.

    ``contact_sensor_path`` must identify a sensor under the left contact body.
    Its reading is the simulated normal-force magnitude at one jaw. It is not
    the signed force measurement published by a real gripper.

    ``stop()`` cancels motion and holds the current joint position. ``close()``
    also removes callbacks and restores prior drive limits and sleep settings.
    Neither operation promises to retain a supported object. Opening releases
    a grasp. For a mounted articulation, pass its root prim and the excluded
    fixed joint path as ``mount_joint_path``. A timeline Stop/reset closes this
    instance; construct a new one after Play. Pause cancels the current goal, so Play does not repeat it.
    """


    def __init__(self, articulation_path, contact_sensor_path, *, model="2fg7", config=None,
                 on_sample=None, on_observation=None, mount_joint_path=None,
                 assembly='outward_standard_silicone'):
        standard = config_for_assembly(model, assembly)
        self.config = standard if config is None else config
        if not isinstance(self.config, Config):
            raise TypeError("config must be Config")
        if (self.config.model != model or
                self.config.closed_aperture_m != standard.closed_aperture_m or
                self.config.stroke_min_m != standard.stroke_min_m or
                self.config.stroke_max_m != standard.stroke_max_m):
            raise ValueError("Configuration does not match the selected standard model geometry")
        self.on_observation = on_observation
        self.all_fingers_stopped = False
        self.model = model
        self.assembly = assembly
        self._command_velocity_limit_m_s = None
        super().__init__(articulation_path, contact_sensor_path,
                         core=ConventionalController(self.config),
                         joint_name='finger_stroke',
                         joint_limits=(self.config.stroke_min_m, self.config.stroke_max_m),
                         max_effort=self.config.max_joint_effort_n,
                         validate_position=self.config.validate_stroke,
                         runtime_factory=lambda: _runtime(), on_sample=on_sample,
                         contact_body_path=articulation_path.removesuffix('/Physics/root_joint')+
                         '/Geometry/left_fingertip_link',
                         preflight=lambda stage: validate_articulation(
                             stage, articulation_path, model, mount_joint_path=mount_joint_path,
                             assembly=assembly))

    def _observation(self, q, v, force, in_contact):
        return Observation(q, v, force if in_contact else 0., True, in_contact)

    def _update_drive(self, dt, obs, reported_v, now):
        if self.on_observation is not None:
            # Observe every physical jaw before the sole physics owner admits
            # commands. This hook also runs while idle, without writing a drive.
            import math
            with self.runtime.tensor():
                indices = [self.arm.dof_names.index(name) for name in
                           ('finger_stroke', 'left_finger_base_joint')]
                positions = self.arm.get_dof_positions(dof_indices=indices).numpy().reshape(-1)
                velocities = self.arm.get_dof_velocities(dof_indices=indices).numpy().reshape(-1)
            if len(positions) != 2 or len(velocities) != 2 or not all(
                    math.isfinite(float(v)) for v in (*positions, *velocities)):
                raise RuntimeError('Complete measured finger feedback is required')
            for q in positions:
                self.config.validate_stroke(float(q))
            self.all_fingers_stopped = all(abs(float(v)) <= .001 for v in velocities)
            self.on_observation(dict(time_s=now, dt_s=dt,
                position=float(positions[0]), velocity=float(velocities[0]),
                finger_positions=[float(v) for v in positions],
                finger_velocities=[float(v) for v in velocities],
                force_n=obs.contact_force_n, in_contact=obs.contact_detected,
                mode=self.core.mode.value))
        if self.core.mode == Mode.IDLE:
            return
        out = self.core.update(dt, obs)
        self.last_output = out
        if out.mode == Mode.FAULT:
            raise RuntimeError(out.reason)
        with self.runtime.tensor():
            # A travel ceiling can constrain the implicit contact drive even
            # when measured jaw speed is below it. Use the existing physical
            # bound only while this sample establishes force contact.
            contact = (obs.contact_valid and obs.contact_detected and
                       obs.contact_force_n >= self.config.contact_detection_force_n)
            limit = (self.config.physical_joint_speed_limit_m_s
                     if out.mode in (Mode.APPLY_FORCE, Mode.BRAKE_HOLD) and contact
                     else self._command_velocity_limit_m_s)
            self.arm.set_dof_max_velocities(limit, dof_indices=[self.joint])
            self._apply_output(out, obs.stroke_m)
        if self.on_sample is not None:
            self.on_sample({'time_s': now, 'aperture_m': out.aperture_m,
                            'velocity_m_s': 2*obs.velocity_m_s,
                            'reported_velocity_m_s': 2*reported_v,
                            'contact_force_n': obs.contact_force_n,
                            'mode': out.mode.value,
                            'requested_effort_n': out.effort_n, 'reason': out.reason})


    def command(self, aperture_m, force_n=40., speed_m_s=.08):
        """Start an external conventional move using aperture metres, N and m/s."""
        if self.last_error is not None:
            raise RuntimeError('Reset the fault before commanding the gripper: ' + self.last_error)
        if not self.ready or self.closing or self.closed or not self.runtime.timeline.is_playing():
            raise RuntimeError('Wait for valid playing physics before commanding the gripper')
        # Invalid user inputs do not cancel an existing valid command. Invalid
        # feedback or a failed drive operation must cancel it and latch a fault.
        cap = peak_aperture_speed(speed_m_s, force_n, self.model)
        self.config.aperture_to_stroke(aperture_m)
        try:
            with self.runtime.tensor():
                q, _ = self._read_joint()
                self.core.command(aperture_m, cap, force_n, q)
                self._command_velocity_limit_m_s = min(
                    cap/2, self.config.physical_joint_speed_limit_m_s)
                self.arm.set_dof_max_velocities(self._command_velocity_limit_m_s,
                                                dof_indices=[self.joint])
                self._effort(0.)
                self._velocity_target(0.)
                self._position_target(q)
                self._gains(self.config.position_kp_n_m, self.config.position_kd_n_s_m)
                self.arm.set_dof_max_efforts(self.config.max_position_effort_n, dof_indices=[self.joint])
                self.force_drive_target = None
                self.drive_mode = 'position'
        except Exception as error:
            self._fail(str(error))
            raise


    def open(self, force_n=40., speed_m_s=.08):
        self.command(self.config.stroke_to_aperture(self.config.stroke_max_m), force_n, speed_m_s)


    def close_grip(self, force_n=40., speed_m_s=.08):
        self.command(self.config.closed_aperture_m, force_n, speed_m_s)


    def _stop_drive_operations(self):
        # Close owns restoration of the original velocity setting, including
        # partial-cleanup retries. Do not overwrite it with a command limit.
        if self.closing or self._command_velocity_limit_m_s is None:
            return ()
        return (('velocity limit', lambda: self.arm.set_dof_max_velocities(
            self._command_velocity_limit_m_s, dof_indices=[self.joint])),)


    def _apply_output(self, out, q):
        if out.mode in (Mode.APPLY_FORCE, Mode.BRAKE_HOLD):
            if self.drive_mode != 'contact':
                self._effort(0.)
                self._position_target(q)
                self._velocity_target(0.)
                self._gains(self.config.force_drive_stiffness_n_m,
                            self.config.force_drive_damping_n_s_m)
                self.arm.set_dof_max_efforts(self.config.max_joint_effort_n,dof_indices=[self.joint])
                self.force_drive_target = q
                self.drive_mode = 'contact'
            if out.mode == Mode.APPLY_FORCE:
                self.force_drive_target = self.config.force_drive_target_m(q, out.effort_n)
            # Retain contact preload while holding. A target set to the measured
            # contact position would remove the spring compression and the grip.
            self._position_target(self.force_drive_target)
        elif out.velocity_target_m_s is not None:
            if self.drive_mode != 'velocity':
                self._effort(0.)
                self._gains(0., self.config.motion_kp_n_s_m)
                self.arm.set_dof_max_efforts(self.config.max_motion_effort_n,dof_indices=[self.joint])
                self.drive_mode='velocity'
            self._velocity_target(out.velocity_target_m_s)
        elif out.position_target_m is not None:
            if self.drive_mode != 'position':
                self._effort(0.)
                self._velocity_target(0.)
                self._gains(self.config.position_kp_n_m,self.config.position_kd_n_s_m)
                self.arm.set_dof_max_efforts(self.config.max_position_effort_n,dof_indices=[self.joint])
                self.drive_mode='position'
            self._position_target(out.position_target_m)
        else:
            if self.drive_mode != 'effort':
                self._gains(0., 0.)
                self._velocity_target(0.)
                self.force_drive_target = None
                self.arm.set_dof_max_efforts(self.config.max_joint_effort_n,dof_indices=[self.joint])
                self.drive_mode = 'effort'
            self._effort(out.effort_n)
