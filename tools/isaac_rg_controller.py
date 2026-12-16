"""Conventional RG control for Isaac Sim 6.2 PhysX, without ROS."""
from collections import deque
import math

# Finite solver bound from a ceiling-insensitive contact bracket on standard RGs.
# This is not a motion command or a physical joint-speed rating.
_CONTACT_SOLVER_VELOCITY_RAD_S = 4.246422945
if __package__:
    from .rg_controller import Config, ConventionalController, Mode, Observation
    from .isaac_gripper_runtime import IsaacGripperRuntime, _runtime
else:
    from rg_controller import Config, ConventionalController, Mode, Observation
    from isaac_gripper_runtime import IsaacGripperRuntime, _runtime


class IsaacRgController(IsaacGripperRuntime):
    """Drive the leader joint only; PhysX mimic constraints move the followers.

    Configure the canonical assembly's upper angle and fingertip selection.
    Its geometry determines closed contact. Contact force is available for logging
    and contact detection, but does not regulate the drive torque. The estimated
    torque limit is not a measurement of the force applied by a physical RG.
    """
    def __init__(self, articulation_path, contact_sensor_path, *, config=None,
                 on_sample=None, on_observation=None):
        self.config = config or Config()
        self.model = self.config.model
        self.on_observation = on_observation
        self.all_fingers_stopped = False
        self._observed_joints = None
        self._linkage_positions = None
        self._linkage_time = None
        self._linkage_history = deque(maxlen=32)
        self._original_velocity_limits = None
        self._changed_velocity_limits = set()
        super().__init__(articulation_path, contact_sensor_path,
                         core=ConventionalController(self.config), joint_name='finger_joint',
                         joint_limits=(self.config.joint_lower_rad, self.config.joint_upper_rad),
                         max_effort=self.config.maximum_force_n*2*self.config.length_m,
                         validate_position=self.config.validate_position,
                         runtime_factory=lambda: _runtime(), on_sample=on_sample, armature=0.,
                         contact_body_path=articulation_path+'/Geometry/left_finger_tip_link')

    def _observation(self, q, v, force, in_contact):
        return Observation(q, v, force if in_contact else 0., True, in_contact)

    def start(self):
        if not self.started and not self.closing and not self.closed:
            rt=_runtime()
            if rt.stage is None:raise RuntimeError('Open the gripper stage first')
            prim=rt.stage.GetPrimAtPath(self.articulation_path)
            spec=rt.stage.GetEditTarget().GetLayer().GetPrimAtPath(self.articulation_path)
            variant=self.config.physics_variant
            if (not prim or prim.GetVariantSet('Physics').GetVariantSelection()!=variant
                    or spec is None or spec.variantSelections.get('Physics')!=variant):
                raise RuntimeError("Before starting physics, explicitly select Physics="+variant+" "
                                   "on the gripper in the scene's active edit layer")
            if self.config.fingertip == 'x_shape':
                if __package__:
                    from .rg_configuration import validate_configuration
                else:
                    from rg_configuration import validate_configuration
                validate_configuration(rt.stage, self.articulation_path, self.config)
            elif (prim.GetAssetInfo().get('name') != 'onrobot_'+self.model or
                  prim.GetAttribute('onrobot:assembly').Get()):
                raise ValueError('Select the matching standard RG asset, without fingertip or extension assemblies')
        return super().start()

    def command(self, aperture_m, force_n=20.):
        """Replace the conventional target. Force selects the unloaded speed."""
        if self.last_error is not None:
            raise RuntimeError('Reset the fault before commanding the gripper: '+self.last_error)
        if not self.ready or self.closing or self.closed or not self.runtime.timeline.is_playing():
            raise RuntimeError('Wait for valid playing physics before commanding the gripper')
        self.config.angle(aperture_m)
        self.config.validate_force(force_n)
        try:
            with self.runtime.tensor():
                self._restore_velocity_limits()
                q, _ = self._read_joint()
                self.core.command(aperture_m, force_n, q)
                self._effort(0.)
                self._velocity_target(0.)
                self._position_target(q)
                self._gains(self.config.motion_stiffness, self.config.motion_damping)
                self.drive_mode = 'motion'
                self.arm.set_dof_max_efforts(self.config.torque_limit(force_n, q),
                                             dof_indices=[self.joint])
        except Exception as error:
            self._fail(str(error))
            raise

    def open(self, force_n=20.):
        self.command(self.config.maximum_aperture_m, force_n)

    def close_grip(self, force_n=20.):
        self.command(0., force_n)

    def _check_physics_rate(self, dt):
        if self.config.model == 'rg6' and not 0 < dt <= 1/120+1e-9:
            raise RuntimeError('RG6 control requires a physics rate of at least 120 Hz; use 240 Hz for the example')

    def _clear_linkage_history(self):
        self._linkage_history.clear()
        self._linkage_positions = self._linkage_time = None
        self.all_fingers_stopped = False
        # The core's instantaneous derivative must also restart from raw feedback.
        self.last_position = None

    def stop(self):
        self._clear_linkage_history()
        return super().stop()

    def _fail(self, reason):
        self._clear_linkage_history()
        return super()._fail(reason)

    def _read_contact(self, now, dt):
        try:
            return super()._read_contact(now, dt)
        except Exception:
            # Includes the sensor warmup path, which does not call _fail().
            self._clear_linkage_history()
            raise

    def _step(self, dt):
        if self.on_observation is None:
            return super()._step(dt)
        if not math.isfinite(dt) or not 0 < dt <= .1:
            raise RuntimeError('Invalid physics step duration')
        self.last_step_s = dt
        self._check_physics_rate(dt)
        now = float(self.runtime.manager.get_simulation_time())
        if not math.isfinite(now) or (self.last_time is not None and now <= self.last_time):
            raise RuntimeError('Physics time reset or stopped advancing; restart the controller')
        with self.runtime.tensor():
            q, reported_v = self._read_joint()
        try:
            sensor_time, force, in_contact = self._read_contact(now, dt)
        except RuntimeError:
            self.ready = False
            self._warmup_s += dt
            if self.last_observation is None and self._warmup_s <= .5:
                with self.runtime.tensor():
                    self._effort(0.)
                return
            raise
        v = reported_v if self.last_position is None else (q-self.last_position)/(now-self.last_time)
        obs = self._observation(q, v, force, in_contact)
        sample = self._observe_linkage(dt, obs, now)
        # The complete contact, timing and linkage sample has now passed.
        self.last_position, self.last_time = q, now
        self.last_sensor_time, self.last_observation = sensor_time, obs
        self.ready = self.last_error is None
        self.on_observation(sample)
        self._update_drive(dt, obs, reported_v, now)

    def reset(self):
        """Discard derivatives even if recovery fails; never clear a failed reset's fault."""
        self._clear_linkage_history()
        try:
            self._restore_velocity_limits()
        except Exception as error:
            self._fail(str(error))
            raise
        self._check_physics_rate(self.last_step_s)
        if self.on_observation is not None:
            now = float(self.runtime.manager.get_simulation_time())
            if (self.last_time is None or not math.isfinite(now) or
                    not 0 <= now-self.last_time <= max(.05, 2.1*self.last_step_s)):
                raise RuntimeError('Fresh RG physics feedback is required to reset')
            self._observed_joints = None
            self._read_linkage()
        super().reset()
        self._clear_linkage_history()

    def _read_joint(self):
        # Runtime startup calls this before its first drive write. A callback
        # attached after startup gets the same validation before its first sample.
        if self._observed_joints is None and not self._stopping:
            self._validate_linkage_topology()
        if self._original_velocity_limits is None and not self._stopping:
            values = tuple(map(float, self.arm.get_dof_max_velocities().numpy().reshape(-1)))
            if len(values) != len(self.arm.dof_names) or not all(
                    math.isfinite(value) and value > 0. for value in values):
                raise RuntimeError('All canonical RG velocity limits must be finite and positive')
            self._original_velocity_limits = values
        return super()._read_joint()

    def _restore_velocity_limit(self, index):
        # A setter may write and then throw. Keep that DOF pending until a
        # successful retry; independent operations still cancel the drive.
        self.arm.set_dof_max_velocities(self._original_velocity_limits[index], dof_indices=[index])
        self._changed_velocity_limits.discard(index)

    def _stop_drive_operations(self):
        return tuple(('RG velocity limit '+str(index),
                      lambda index=index: self._restore_velocity_limit(index))
                     for index in sorted(self._changed_velocity_limits))

    def _restore_velocity_limits(self):
        errors = []
        if self._changed_velocity_limits:
            with self.runtime.tensor():
                for name, operation in self._stop_drive_operations():
                    try:
                        operation()
                    except Exception as error:
                        errors.append(name+': '+str(error))
        if errors:
            raise RuntimeError('; '.join(errors))

    def _contact_velocity_limits(self, active):
        if not active:
            self._restore_velocity_limits()
        elif not self._changed_velocity_limits:
            indices = list(range(len(self._original_velocity_limits)))
            # Arm before writing, including a setter that fails after a partial
            # native write. Startup has already checked the exact gripper DOFs.
            self._changed_velocity_limits.update(indices)
            limits = [max(value, _CONTACT_SOLVER_VELOCITY_RAD_S)
                      for value in self._original_velocity_limits]
            self.arm.set_dof_max_velocities([limits], dof_indices=indices)

    def _validate_linkage_topology(self):
        """The standard assets have fixed mounts/tips and this exact moving set."""
        from pxr import Usd, UsdPhysics
        expected = {
            'finger_joint': (None, -1.),
            'left_outer_proximal_finger_joint': ('rotZ', -1.),
            'right_finger_cover_joint': ('rotZ', -1.),
            'left_finger_cover_joint': ('rotZ', -1.),
            'left_finger_base_joint': ('rotZ', 1.),
        }
        if self.model == 'rg2':
            expected.update({
                'right_finger_base_joint': ('rotZ', 1.),
                'right_finger_cover_arm_joint': ('rotZ', 1.),
                'left_finger_cover_arm_joint': ('rotZ', 1.),
                'right_inner_proximal_finger_joint': ('rotX', -1.),
                'left_inner_proximal_finger_joint': ('rotX', -1.),
            })
        else:
            expected.update({
                'right_finger_base_link': ('rotZ', 1.),
                'right_inner_proximal_finger_joint': ('rotZ', -1.),
                'left_inner_proximal_joint': ('rotZ', -1.),
            })
        root = self.runtime.stage.GetPrimAtPath(self.articulation_path)
        physics = root.GetChild('Physics')
        moving = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.Joint)
                  and not p.IsA(UsdPhysics.FixedJoint)]
        names = [p.GetName() for p in moving]
        dofs = list(self.arm.dof_names)
        if (set(names) != set(expected) or len(names) != len(expected) or
                set(dofs) != set(expected) or len(dofs) != len(expected)):
            raise RuntimeError('Complete canonical standard RG moving joint set is required')
        leader = physics.GetChild('finger_joint')
        for p in moving:
            axis, gear = expected[p.GetName()]
            # Read composed schema metadata: offline OpenUSD does not register
            # PhysX schemas, and leftover attributes alone do not enable mimic.
            schemas = p.GetMetadata('apiSchemas')
            mimic_apis = [s for s in (schemas.GetAppliedItems() if schemas else [])
                          if s.startswith('PhysxMimicJointAPI:')]
            refs = [(a, p.GetRelationship('physxMimicJoint:'+a+':referenceJoint').GetTargets())
                    for a in ('rotX', 'rotY', 'rotZ')]
            refs = [(a, targets) for a, targets in refs if targets]
            if (p.GetParent() != physics or not p.IsA(UsdPhysics.RevoluteJoint) or
                    p.GetAttribute('physics:axis').Get() != 'Z' or
                    mimic_apis != ([] if axis is None else ['PhysxMimicJointAPI:'+axis]) or
                    refs != ([] if axis is None else [(axis, [leader.GetPath()])])):
                raise RuntimeError('Unsupported standard RG joint or mimic reference')
            if axis is not None:
                key = 'physxMimicJoint:'+axis
                if (p.GetAttribute(key+':gearing').Get() != gear or
                        p.GetAttribute(key+':offset').Get() != 0.):
                    raise RuntimeError('Unsupported standard RG mimic coupling')
        self._observed_joints = [(name, gear, 0.) for name, (_, gear) in expected.items()]

    def _read_linkage(self):
        if self._observed_joints is None:
            self._validate_linkage_topology()
        indices = [self.arm.dof_names.index(name) for name, _, _ in self._observed_joints]
        with self.runtime.tensor():
            positions = list(map(float, self.arm.get_dof_positions(dof_indices=indices).numpy().reshape(-1)))
            velocities = list(map(float, self.arm.get_dof_velocities(dof_indices=indices).numpy().reshape(-1)))
        if len(positions) != len(indices) or len(velocities) != len(indices) or not all(
                math.isfinite(v) for v in (*positions, *velocities)):
            raise RuntimeError('Complete finite RG linkage feedback is required')
        for q, (_, gearing, offset) in zip(positions, self._observed_joints):
            normalized = -(q+offset)/gearing
            self.config.validate_position(normalized)
            if abs(normalized-positions[0]) > .01:
                raise RuntimeError('RG linkage feedback violates standard mimic coherence')
        return positions, velocities

    @staticmethod
    def _window_velocity(values, elapsed, raw_velocity):
        if elapsed == 0.:
            return raw_velocity
        net = values[-1]-values[0]
        excursion = max(values)-min(values)
        # Up to 20 microradians peak-to-peak position jitter (at most 3.2 um
        # full gap) retains the original signed endpoint estimate. Beyond that
        # bound, a reversal cannot cancel measured movement inside the window.
        if excursion <= .00002 or excursion <= abs(net):
            return net/elapsed
        # Use the most recent resolvable direction, not force or contact. At a
        # reversal this is an activity estimate, not instantaneous velocity.
        for end in range(len(values)-1, 0, -1):
            for start in range(end-1, -1, -1):
                delta = values[end]-values[start]
                if abs(delta) > .00002:
                    return math.copysign(excursion/elapsed, delta)
        return net/elapsed

    def _observe_linkage(self, dt, obs, now):
        """Validate the entire sample before committing bounded derivative history."""
        positions, velocities = self._read_linkage()
        elapsed = None if self._linkage_time is None else now-self._linkage_time
        if (not math.isfinite(now) or not math.isfinite(dt) or not 0 < dt <= .1 or
                (elapsed is not None and (elapsed <= 0 or abs(elapsed-dt) > max(1e-8, dt*1e-4))) or
                not obs.contact_valid or not math.isfinite(obs.contact_force_n) or
                obs.contact_force_n < 0 or not isinstance(obs.contact_detected, bool) or
                not math.isfinite(obs.angle_rad) or not math.isfinite(obs.velocity_rad_s) or
                abs(obs.angle_rad-positions[0]) > 1e-7):
            raise RuntimeError('Invalid or discontinuous RG observation')
        instant_velocities = (velocities if elapsed is None else
            [(q-old)/elapsed for q, old in zip(positions, self._linkage_positions)])
        history = list(self._linkage_history) + [(now, positions)]
        while len(history) > 2 and now-history[1][0] >= .05:
            history.pop(0)
        history = history[-32:]
        span = now-history[0][0]
        if span > .05+dt+1e-8:
            raise RuntimeError('RG observation history exceeds its time window')
        measured_velocities = [self._window_velocity([row[1][i] for row in history], span, velocities[i])
                               for i in range(len(positions))]
        # All validation precedes accepted history; failed inputs cannot seed it.
        self._linkage_positions, self._linkage_time = positions, now
        self._linkage_history.clear()
        self._linkage_history.extend(history)
        opposing = [0, 1]
        self.all_fingers_stopped = (elapsed is not None and
            all(abs(v) <= .01 for v in (*velocities, *instant_velocities)) and all(
            abs(self.config.jacobian(positions[i]) * measured_velocities[i]) <= .002
            for i in opposing))
        return dict(time_s=now, dt_s=dt,
            position=positions[0], velocity=measured_velocities[0],
            finger_positions=[positions[i] for i in opposing],
            finger_velocities=[measured_velocities[i] for i in opposing],
            force_n=obs.contact_force_n, in_contact=obs.contact_detected,
            mode=self.core.mode.value)

    def _update_drive(self, dt, obs, reported_v, now):
        self._check_physics_rate(dt)
        if self.core.mode == Mode.IDLE:
            self._restore_velocity_limits()
            return
        out = self.core.update(dt, obs)
        self.last_output = out
        if out.mode == Mode.FAULT:
            raise RuntimeError(out.reason)
        with self.runtime.tensor():
            self._contact_velocity_limits(
                obs.contact_valid and obs.contact_detected and obs.contact_force_n > .05 and
                out.mode in (Mode.APPLY_CONTACT, Mode.CONTACT_HOLD))
            if out.mode in (Mode.APPLY_CONTACT, Mode.CONTACT_HOLD) and self.drive_mode != 'contact':
                self._gains(self.config.contact_stiffness, self.config.contact_damping)
                self.drive_mode = 'contact'
            self.arm.set_dof_max_efforts(out.torque_limit_nm, dof_indices=[self.joint])
            self._position_target(out.position_rad)
            self._velocity_target(out.velocity_rad_s)
        if self.on_sample is not None:
            self.on_sample({
                'time_s': now, 'aperture_m': self.config.aperture(obs.angle_rad),
                'angle_rad': obs.angle_rad, 'velocity_rad_s': obs.velocity_rad_s,
                'reported_velocity_rad_s': reported_v,
                'reference_rad': out.position_rad,
                'reference_velocity_rad_s': out.velocity_rad_s,
                'torque_limit_nm': out.torque_limit_nm,
                'contact_force_n': obs.contact_force_n,
                'mode': out.mode.value, 'reason': out.reason})
