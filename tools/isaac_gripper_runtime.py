"""Shared live-articulation ownership, feedback validation and cleanup.

Model controllers supply their coordinate checks and motion calculation. This
helper does not interpret positions as linear or angular, and owns no scene.
"""
import math
import weakref

def _runtime():
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
    from isaacsim.sensors.experimental.physics import ContactSensor
    from types import SimpleNamespace
    return SimpleNamespace(
        stage=omni.usd.get_context().get_stage(),
        timeline=omni.timeline.get_timeline_interface(),
        Articulation=Articulation, ContactSensor=ContactSensor,
        manager=SimulationManager, events=IsaacEvents,
        tensor=lambda: use_backend('tensor', raise_on_unsupported=True,
                                   raise_on_fallback=True),
        pause_event=int(omni.timeline.TimelineEventType.PAUSE),
        stop_event=int(omni.timeline.TimelineEventType.STOP),
        play_event=int(omni.timeline.TimelineEventType.PLAY))


def _number(value):
    """Convert one selected tensor value, with no USD fallback."""
    return float(value.numpy().reshape(-1)[0])


class IsaacGripperRuntime:
    """Common lifecycle for one model controller and one articulation."""

    def __init__(self, articulation_path, contact_sensor_path, *, core, joint_name, joint_limits,
                 max_effort, validate_position, runtime_factory, contact_body_path,
                 preflight=None, on_sample=None, armature=None):
        self.preflight = preflight
        self.contact_body_path = contact_body_path
        self.core = core
        self.joint_name = joint_name
        self.joint_limits = joint_limits
        self.max_effort = max_effort
        if armature is not None and (not math.isfinite(armature) or armature < 0):
            raise ValueError('Drive armature must be finite and nonnegative')
        self.armature = armature
        self.validate_position = validate_position
        self.runtime_factory = runtime_factory
        self.articulation_path = articulation_path
        self.contact_sensor_path = contact_sensor_path
        self.on_sample = on_sample
        self.runtime = None
        self.arm = self.sensor = None
        self.callback_id = self.timeline_subscription = None
        self.original = {}
        self.key = None
        self._owners = {}
        self.stop_pending = self._stopping = False
        self.started = self.closing = self.closed = self.ready = False
        self.last_error = None
        self.last_output = self.last_observation = None
        self.last_time = self.last_sensor_time = self.last_position = None
        self.last_step_s = 0.
        self.force_drive_target = None
        self.drive_mode = None
        self._warmup_s = 0.
        self._handling_error = False


    def start(self):
        """Take ownership once. Repeated start is harmless; closed objects stay closed."""
        if self.started and not self.closing:
            return self
        if self.closed or self.closing:
            raise RuntimeError('Create a new controller after closing this instance')
        rt = self.runtime = self.runtime_factory()
        if rt.stage is None or not rt.timeline.is_playing():
            raise RuntimeError('Start physics before starting the gripper controller')
        if rt.manager.get_active_physics_engine() != 'physx':
            raise RuntimeError('This controller requires PhysX')
        # The runtime manager is shared even when callers use different Python
        # import styles. Keep one owner registry for the live application.
        if not hasattr(rt.manager, '_onrobot_gripper_controller_owners'):
            rt.manager._onrobot_gripper_controller_owners = {}
        self._owners = rt.manager._onrobot_gripper_controller_owners
        self.key = (rt.stage.GetRootLayer().identifier, self.articulation_path)
        existing = self._owners.get(self.key)
        if existing is not None and existing() is not None:
            raise RuntimeError('This articulation already has a gripper controller')
        self._owners[self.key] = weakref.ref(self)
        try:
            if self.preflight is not None:
                self.preflight(rt.stage)
            self._validate_contact_sensor()
            self.arm = rt.Articulation(self.articulation_path)
            if not self.arm.is_physics_tensor_entity_valid():
                raise RuntimeError('Articulation physics is not ready')
            self.joint = self.arm.dof_names.index(self.joint_name)
            with rt.tensor():
                lo, hi = self.arm.get_dof_limits(dof_indices=[self.joint])
                lo, hi = _number(lo), _number(hi)
                if (not math.isfinite(lo) or not math.isfinite(hi) or
                        abs(lo-self.joint_limits[0]) > 1e-5 or abs(hi-self.joint_limits[1]) > 1e-5):
                    raise ValueError('Selected joint limits do not match the controller configuration')
                q, _ = self._read_joint()
                self.core.reset(q)
                kp, kd = self.arm.get_dof_gains(dof_indices=[self.joint])
                original = {
                    'gains': (_number(kp), _number(kd)),
                    'effort': _number(self.arm.get_dof_max_efforts(dof_indices=[self.joint])),
                    'velocity': _number(self.arm.get_dof_max_velocities(dof_indices=[self.joint])),
                    'sleep': _number(self.arm.get_sleep_thresholds()),
                }
                if self.armature is not None:
                    original['armature'] = _number(self.arm.get_dof_armatures(dof_indices=[self.joint]))
                values = (*original['gains'], *(value for key, value in original.items() if key != 'gains'))
                if any(not math.isfinite(value) or value < 0. for value in values):
                    raise ValueError('Original drive settings must be finite and nonnegative')
            # Sensor construction resolves USD prims and cannot run in a
            # tensor-only context. Initialize before arming drive cleanup.
            # An invalid warmup sample is allowed; a construction/read error is
            # rejected before any drive write.
            self.sensor = rt.ContactSensor(self.contact_sensor_path)
            self.sensor.get_sensor_reading()
            self.original = original
            self.timeline_subscription = rt.timeline.get_timeline_event_stream().create_subscription_to_pop(
                self._on_timeline, name='OnRobot conventional gripper')
            with rt.tensor():
                # Per-articulation ownership avoids changing the whole scene.
                self.arm.set_sleep_thresholds(0.)
                if self.armature is not None:
                    self.arm.set_dof_armatures(self.armature, dof_indices=[self.joint])
                self.arm.set_dof_max_efforts(self.max_effort,
                                             dof_indices=[self.joint])
                self._effort(0.)
                self._velocity_target(0.)
                self._position_target(q)
            self.callback_id = rt.manager.register_callback(
                self._on_step, event=rt.events.POST_PHYSICS_STEP)
            self.started = True
            self.last_time = float(rt.manager.get_simulation_time())
        except Exception as error:
            cleanup_errors = self.close()
            if cleanup_errors:
                raise RuntimeError(f'{error}; startup cleanup failed: ' +
                                   '; '.join(cleanup_errors)) from error
            raise
        return self


    def _validate_contact_sensor(self):
        """Bind feedback to the expected body before arming drive cleanup."""
        from pxr import Sdf, UsdPhysics
        path = Sdf.Path(self.contact_sensor_path)
        if not path.IsAbsolutePath() or not path.IsPrimPath():
            raise ValueError('Use an absolute contact sensor prim path')
        sensor = self.runtime.stage.GetPrimAtPath(path)
        if not sensor or not sensor.IsActive() or sensor.GetTypeName() != 'IsaacContactSensor':
            raise ValueError('Expected an existing IsaacContactSensor prim')
        body = sensor.GetParent()
        while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):
            body = body.GetParent()
        if (not body or str(body.GetPath()) != self.contact_body_path
                or body.GetAttribute('physics:rigidBodyEnabled').Get() is False):
            raise ValueError("Contact sensor must belong to this articulation's left fingertip rigid body")


    def _read_joint(self):
        if not self.arm.is_physics_tensor_entity_valid():
            raise RuntimeError('Joint feedback is unavailable; restart after physics reset')
        q = _number(self.arm.get_dof_positions(dof_indices=[self.joint]))
        v = _number(self.arm.get_dof_velocities(dof_indices=[self.joint]))
        if not math.isfinite(q) or not math.isfinite(v):
            raise RuntimeError('Joint feedback contains a non-finite value')
        self.validate_position(q)
        return q, v


    def _gains(self, kp, kd):
        self.arm.set_dof_gains(kp, kd, dof_indices=[self.joint], update_default_gains=False)


    def _effort(self, value):
        self.arm.set_dof_efforts(value, dof_indices=[self.joint])


    def _position_target(self, value):
        self.arm.set_dof_position_targets(value, dof_indices=[self.joint])


    def _velocity_target(self, value):
        self.arm.set_dof_velocity_targets(value, dof_indices=[self.joint])


    def _on_step(self, dt, _context=None):
        if self.closed:
            return
        if self.closing:
            if self.stop_pending:
                self.close()
            return
        try:
            if self.stop_pending:
                self.stop()
            self._step(float(dt))
        except Exception as error:
            self._fail(str(error))


    def _step(self, dt):
        if not math.isfinite(dt) or not 0 < dt <= .1:
            raise RuntimeError('Invalid physics step duration')
        self.last_step_s = dt
        now = float(self.runtime.manager.get_simulation_time())
        if not math.isfinite(now) or (self.last_time is not None and now <= self.last_time):
            raise RuntimeError('Physics time reset or stopped advancing; restart the controller')
        with self.runtime.tensor():
            q, reported_v = self._read_joint()
            v = reported_v if self.last_position is None else (q-self.last_position)/(now-self.last_time)
            self.last_position, self.last_time = q, now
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
        self.last_sensor_time = sensor_time
        obs = self._observation(q, v, force, in_contact)
        self.last_observation = obs
        self.ready = self.last_error is None
        self._update_drive(dt, obs, reported_v, now)


    def _read_contact(self, now, dt):
        """Return a complete valid reading without updating accepted state."""
        reading = self.sensor.get_sensor_reading()
        sensor_time = float(reading.time)
        age = now-sensor_time
        valid = (reading.is_valid and math.isfinite(sensor_time)
                 and -dt <= age <= max(.05, 2.1*dt)
                 and (self.last_sensor_time is None or sensor_time >= self.last_sensor_time))
        if not valid:
            raise RuntimeError('Contact feedback is invalid or too old')
        force = float(reading.value)
        if not math.isfinite(force) or force < 0:
            raise RuntimeError('Contact force is invalid')
        return sensor_time, force, bool(reading.in_contact)


    def _stop_drive_operations(self):
        """Additional model drive cancellations, attempted and retried with Stop."""
        return ()


    def stop(self):
        """Cancel the goal and hold position; keep faults and failed Stop latched."""
        if self._stopping:
            return
        self._stopping = True
        self.stop_pending = True
        self.core.stop()
        self.force_drive_target = None
        errors = []
        try:
            try:
                # Startup validates the asset and saves settings before its
                # first write. A rejected asset has nothing to cancel, and may
                # not even contain the selected joint.
                if self.arm is not None and (self.started or self.original):
                    valid = self.arm.is_physics_tensor_entity_valid()
                    if (not valid and (self.started or self.original)
                            and not self.runtime.timeline.is_stopped()):
                        raise RuntimeError('Joint feedback is unavailable; Stop cannot be confirmed')
                    if valid:
                        with self.runtime.tensor():
                            operations = list(self._stop_drive_operations()) + [
                                ('zero effort', lambda: self._effort(0.)),
                                ('zero velocity target', lambda: self._velocity_target(0.)),
                                ('hold target', lambda: self._position_target(max(self.joint_limits[0], min(
                                    self.joint_limits[1], self._read_joint()[0])))),
                            ]
                            if 'gains' in self.original:
                                operations.append(('gains', lambda: self._gains(*self.original['gains'])))
                            if 'effort' in self.original:
                                operations.append(('effort limit', lambda: self.arm.set_dof_max_efforts(
                                    self.original['effort'], dof_indices=[self.joint])))
                            for name, operation in operations:
                                try:
                                    operation()
                                except Exception as error:
                                    errors.append(name + ': ' + str(error))
            except Exception as error:
                errors.append('physics access: ' + str(error))
            if errors:
                self.last_error, self.ready = 'Could not stop drive: ' + '; '.join(errors), False
                if self.runtime.timeline.is_playing():
                    self.runtime.timeline.pause()
                raise RuntimeError(self.last_error)
            self.stop_pending = False
            self.drive_mode = 'stopped'
        finally:
            self._stopping = False


    def reset(self):
        """Clear a fault with valid fresh feedback, without repeating the last goal."""
        if self.closed or self.closing or self.last_observation is None:
            raise RuntimeError('Start a new controller before resetting')
        now = float(self.runtime.manager.get_simulation_time())
        if not self.runtime.timeline.is_playing() or not math.isfinite(now):
            raise RuntimeError('Fresh playing physics is required to reset')
        # Contact timestamps can have lower precision than the physics clock.
        # Use the same bounded timing window as normal physics updates.
        sensor_time, force, in_contact = self._read_contact(now, self.last_step_s)
        with self.runtime.tensor():
            q, v = self._read_joint()
            self.validate_position(q)
        self.stop()
        self.core.reset(q)
        self.last_sensor_time = sensor_time
        self.last_observation = self._observation(q, v, force, in_contact)
        self.last_position, self.last_time = q, now
        self.last_error = None
        self.ready = True


    def _fail(self, reason):
        if self._handling_error:
            return
        self._handling_error = True
        self.last_error, self.ready = reason, False
        try:
            self.stop()
        except Exception as cleanup_error:
            self.last_error = reason + '; could not stop drive: ' + str(cleanup_error)
            self.runtime.timeline.pause()
        finally:
            self._handling_error = False


    def _on_timeline(self, event):
        if self.closed or self._stopping:
            return
        if event.type == self.runtime.play_event and self.stop_pending:
            # Neutralize a failed Stop before Play can resume the old drive.
            # Keep the original fault latched even after cancellation succeeds.
            if self.closing:
                self.close()
            else:
                try:
                    self.stop()
                except Exception as error:
                    self._fail(str(error))
        elif event.type == self.runtime.stop_event:
            self.close()
        elif event.type == self.runtime.pause_event and not self.closing:
            try:
                self.stop()
            except Exception as error:
                self._fail(str(error))


    def close(self):
        """Restore live settings and release ownership; retry any returned errors.

        Callback guards remain until drive cleanup succeeds. A failed cleanup
        pauses physics and is retried if Play resumes. Recording is owned by
        the caller and never delays this cleanup.
        """
        if self.closed:
            return []
        self.closing, self.ready = True, False
        errors = []
        try:
            self.stop()
        except Exception as error:
            errors.append(str(error))
        try:
            if self.arm is not None:
                if self.arm.is_physics_tensor_entity_valid():
                    with self.runtime.tensor():
                        for key, setter in [
                            ('gains', lambda v: self._gains(*v)),
                            ('effort', lambda v: self.arm.set_dof_max_efforts(v, dof_indices=[self.joint])),
                            ('velocity', lambda v: self.arm.set_dof_max_velocities(v, dof_indices=[self.joint])),
                            ('armature', lambda v: self.arm.set_dof_armatures(v, dof_indices=[self.joint])),
                            ('sleep', self.arm.set_sleep_thresholds),
                        ]:
                            if key in self.original:
                                try:
                                    setter(self.original[key])
                                    del self.original[key]
                                except Exception as error:
                                    errors.append(key + ': ' + str(error))
                elif self.runtime.timeline.is_stopped() or not self.original:
                    # Tensor-only changes disappear with the physics instance.
                    self.original.clear()
        except Exception as error:
            errors.append('physics access: ' + str(error))
        if not errors:
            if self.callback_id is not None:
                try:
                    self.runtime.manager.deregister_callback(self.callback_id)
                    self.callback_id = None
                except Exception as error:
                    errors.append('callback: ' + str(error))
            if self.timeline_subscription is not None:
                try:
                    self.timeline_subscription.unsubscribe()
                    self.timeline_subscription = None
                except Exception as error:
                    errors.append('timeline subscription: ' + str(error))
        if errors:
            self.stop_pending = True
            self.last_error = '; '.join(errors)
            if self.runtime is not None and self.runtime.timeline.is_playing():
                self.runtime.timeline.pause()
        else:
            if self.key is not None and self._owners.get(self.key, lambda: None)() is self:
                del self._owners[self.key]
            self.closed, self.started = True, False
            self.sensor = self.arm = None
        return errors
