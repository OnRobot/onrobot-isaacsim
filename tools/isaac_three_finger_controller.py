"""Isaac Sim adapter for unloaded 3FG Move, in physical joint radians."""
import math
import weakref

try:
    from .three_finger_motion import ThreeFingerMotion
except ImportError:
    from three_finger_motion import ThreeFingerMotion


def _runtime():
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.experimental.utils.backend import use_backend
    from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
    from types import SimpleNamespace
    return SimpleNamespace(
        stage=omni.usd.get_context().get_stage(),
        timeline=omni.timeline.get_timeline_interface(), Articulation=Articulation,
        manager=SimulationManager, events=IsaacEvents,
        tensor=lambda: use_backend('tensor', raise_on_unsupported=True, raise_on_fallback=True),
        pause_event=int(omni.timeline.TimelineEventType.PAUSE),
        stop_event=int(omni.timeline.TimelineEventType.STOP),
        play_event=int(omni.timeline.TimelineEventType.PLAY))


_JOINTS = ('finger_angle', 'right_finger_base_joint', 'middle_finger_base_joint')
_TIPS = {'3fg15': ('13_silicone', '165_silicone', '13_steel', '10_steel', 'knurled'),
         '3fg25': ('silicone', 'steel', 'knurled')}
_MOVE_ARMATURE = {'3fg15': .01, '3fg25': .01}


def _configuration(stage, path, model, engine='physx'):
    """Read the composed stock configuration, scoped to this articulation."""
    from pxr import Sdf, Usd, UsdPhysics
    p = Sdf.Path(path)
    if not p.IsAbsolutePath() or not p.IsPrimPath() or not path.endswith('/Geometry/base_link'):
        raise ValueError('Use the exact stock articulation path ending in /Geometry/base_link')
    root = stage.GetPrimAtPath(p.GetParentPath().GetParentPath())
    identities = {str(s.path.StripAllVariantSelections()) for s in root.GetPrimStack()}
    if '/onrobot_'+model not in identities or any('/onrobot_'+m in identities for m in _TIPS if m != model):
        raise ValueError('Asset model does not match the requested 3FG model')
    selections = tuple(root.GetVariantSet(n).GetVariantSelection()
                       for n in ('Physics', 'FingerPosition', 'Fingertips'))
    newton = engine == 'newton'
    if (engine not in ('physx', 'newton') or selections[0] != ('mujoco' if newton else 'physx')
            or newton and root.GetVariantSet('Newton').GetVariantSelection() != 'Enabled'
            or selections[1] not in ('1', '2', '3') or selections[2] not in _TIPS[model]):
        raise ValueError('Select the matching physics variant and stock finger configuration before starting')
    prims = list(Usd.PrimRange(root))
    if [x.GetPath() for x in prims if x.HasAPI(UsdPhysics.ArticulationRootAPI)] != [p]:
        raise ValueError('Expected exactly one stock articulation')
    hinges = [x for x in prims if x.IsA(UsdPhysics.RevoluteJoint)]
    joints = {x.GetName(): x for x in hinges}
    if len(hinges) != 3 or set(joints) != set(_JOINTS):
        raise ValueError('Expected the leader and two stock mimic joints')
    signature, limits = [], None
    for name in _JOINTS:
        joint = joints[name]
        values = tuple(math.radians(float(joint.GetAttribute(n).Get())) for n in
                       ('physics:lowerLimit', 'physics:upperLimit',
                        'newton:velocityLimit' if newton else 'physxJoint:maxJointVelocity'))
        if not all(map(math.isfinite, values)) or not (values[0] < values[1] and values[2] > 0):
            raise ValueError('Joint bounds and velocity limit must be finite and valid')
        limits = values if limits is None else limits
        schemas = tuple(joint.GetMetadata('apiSchemas').GetAppliedItems())
        mimic = 'physxMimicJoint:rotZ:'
        if values != limits or joint.GetAttribute('physics:axis').Get() != 'Z':
            raise ValueError('Stock joints must share bounds, velocity limit and axis')
        mimic_api = 'NewtonMimicAPI' if newton else 'PhysxMimicJointAPI:rotZ'
        if name == 'finger_angle':
            if not joint.HasAPI(UsdPhysics.DriveAPI, 'angular') or mimic_api in schemas:
                raise ValueError('Expected a driven leader without a mimic constraint')
        elif (joint.HasAPI(UsdPhysics.DriveAPI, 'angular') or mimic_api not in schemas
              or joint.GetRelationship('newton:mimicJoint' if newton else mimic+'referenceJoint').GetTargets()
              != [joints['finger_angle'].GetPath()]
              or joint.GetAttribute('newton:mimicCoef1' if newton else mimic+'gearing').Get() != (1 if newton else -1)
              or joint.GetAttribute('newton:mimicCoef0' if newton else mimic+'offset').Get() != 0):
            raise ValueError('Expected undriven one-to-one stock mimic followers')
        # Include composed joint settings/relationships, including drive gains.
        signature.append((str(joint.GetPath()), schemas,
                          tuple((a.GetName(), str(a.Get())) for a in joint.GetAttributes()
                                if not a.GetName().startswith('state:') and
                                not a.GetName().endswith(('targetPosition', 'targetVelocity'))),
                          tuple((r.GetName(), tuple(map(str, r.GetTargets()))) for r in joint.GetRelationships())))
    return selections, limits, tuple(signature)


def prepare_newton_move(tool, model):
    """Set stock joint inertia in this instance's session layer before Play.

    The Move calibration belongs to the controlled scene. It does not change
    the catalog USD, joint targets, drive gains or the bare-drive variant.
    """
    from pxr import Sdf, Usd
    if model not in _MOVE_ARMATURE:
        raise ValueError('No verified Newton Move preset for '+str(model))
    stage=tool.GetStage()
    _,_,joints=_configuration(stage,str(tool.GetPath())+'/Geometry/base_link',model,'newton')
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        for path,*_ in joints:
            attr=stage.GetPrimAtPath(path).CreateAttribute('newton:armature',Sdf.ValueTypeNames.Float,custom=False)
            if not attr.Set(_MOVE_ARMATURE[model]):
                raise RuntimeError('Could not prepare Newton Move joint '+path)


class IsaacThreeFingerController:
    """Own one stock articulation. Call methods on the Kit simulation thread.

    Start with playing, stopped physics after choosing variants. Move only changes
    the trajectory; physics callbacks apply its targets. Stop/close also write a
    fresh measured hold immediately. No contact sensor, Grip or force API is used.
    """

    def __init__(self, articulation_path, *, model='3fg15', engine='physx', on_sample=None):
        if model not in _TIPS:
            raise ValueError('Choose 3fg15 or 3fg25')
        if engine not in ('physx', 'newton'):
            raise ValueError('Choose physx or newton')
        self.engine = engine
        self.articulation_path, self.model, self.on_sample = articulation_path, model, on_sample
        self.runtime = self.arm = self.core = None
        self.callback_id = self.timeline_subscription = self.key = None
        self._owners = {}
        self.started = self.closed = self.closing = self.stop_pending = self._stopping = False
        self.last_error = self.last_sample = self.last_position = self.last_velocity = None
        self.last_time = self._valid_time = None
        self._stopped_s = self._dt = 0.
        self._all_stopped = False
        self._writable = False

    @property
    def status(self):
        if self.last_error:
            return 'fault'
        if self.core and self.core.status == 'stopped' and not self._all_stopped:
            return 'stopping'
        return self.core.status if self.core else 'uninitialized'

    @property
    def ready(self):
        return bool(self.started and not self.closing and not self.last_error and self._fresh())

    @property
    def all_fingers_stopped(self):
        """Whether fresh native measurements show all three fingers stopped.

        This remains observable during a latched fault, so Stop confirmation
        does not mistake a stationary leader for stationary followers.
        """
        return bool(self.started and not self.closed and self._all_stopped and self._fresh())

    def _fresh(self):
        now = float(self.runtime.manager.get_simulation_time())
        return (self.runtime.timeline.is_playing() and self._valid_time is not None
                and 0 <= now-self._valid_time <= self._dt*1.1)

    def start(self):
        """Validate without drive writes; become ready on the first physics sample."""
        if self.closing or self.closed:
            raise RuntimeError('Create a new controller after close')
        if self.started:
            return self
        rt = self.runtime = _runtime()
        if rt.stage is None or not rt.timeline.is_playing() or rt.manager.get_active_physics_engine() != self.engine:
            raise RuntimeError('Start the selected physics engine before starting the controller')
        self._config = _configuration(rt.stage, self.articulation_path, self.model, self.engine)
        self.core = ThreeFingerMotion(self.model, *self._config[1])
        self.last_time = float(rt.manager.get_simulation_time())
        if not math.isfinite(self.last_time):
            raise ValueError('Invalid physics time')
        if not hasattr(rt.manager, '_onrobot_gripper_controller_owners'):
            rt.manager._onrobot_gripper_controller_owners = {}
        self._owners = rt.manager._onrobot_gripper_controller_owners
        self.key = (rt.stage.GetRootLayer().identifier, self.articulation_path)
        if self._owners.get(self.key, lambda: None)() is not None:
            raise RuntimeError('This articulation already has a gripper controller')
        self._owners[self.key] = weakref.ref(self)
        try:
            self.arm = rt.Articulation(self.articulation_path)
            if len(self.arm.dof_names) != 3 or set(self.arm.dof_names) != set(_JOINTS):
                raise ValueError('Native joint topology does not match the stock asset')
            self.joint = self.arm.dof_names.index('finger_angle')
            with rt.tensor():
                self._check_limits()
                if self.engine == 'newton':
                    expected = _MOVE_ARMATURE.get(self.model)
                    actual = self.arm.get_dof_armatures().numpy().reshape(-1)
                    if expected is None or len(actual)!=3 or not all(math.isclose(float(x),expected,abs_tol=1e-7)
                                                                     for x in actual):
                        raise ValueError('Call prepare_newton_move with the stock tool before Play')
                q, v = self._read_joint()
                if not self._all_stopped:
                    raise ValueError('Start requires stopped physics')
                self.core.reset(q)
                self.last_position, self.last_velocity = q, v
                self._hold_position = q
            self.timeline_subscription = rt.timeline.get_timeline_event_stream().create_subscription_to_pop(
                self._on_timeline, name='OnRobot 3FG Move')
            self.callback_id = rt.manager.register_callback(self._on_step, event=rt.events.POST_PHYSICS_STEP)
            self.started = self._writable = True
        except Exception as error:
            errors = self.close()
            if errors:
                raise RuntimeError(f'{error}; startup cleanup failed: ' + '; '.join(errors)) from error
            raise
        return self

    def _check_limits(self):
        lo, hi = self.arm.get_dof_limits()
        velocity = self.arm.get_dof_max_velocities()
        for data, expected in zip((lo, hi, velocity), self._config[1]):
            values = data.numpy().reshape(-1)
            if len(values) != 3 or any(not math.isfinite(x) or abs(x-expected) > 1e-5 for x in values):
                raise ValueError('Native joint bounds or velocity limit do not match the asset')

    def _read_joint(self):
        if not self.arm.is_physics_tensor_entity_valid():
            raise RuntimeError('Joint feedback is unavailable after physics reset')
        q = self.arm.get_dof_positions().numpy()
        v = self.arm.get_dof_velocities().numpy()
        if q.shape != (1, 3) or v.shape != (1, 3):
            raise RuntimeError('Expected feedback for one three-joint articulation')
        if (any(not math.isfinite(x) or not self.core.lower-.01 <= x <= self.core.upper+.01 for x in q[0])
                or any(not math.isfinite(x) for x in v[0])):
            raise RuntimeError('Invalid joint feedback')
        self._all_stopped = all(abs(x) <= .02 for x in v[0])
        return float(q[0, self.joint]), float(v[0, self.joint])

    def _check_configuration(self):
        if _configuration(self.runtime.stage, self.articulation_path, self.model, self.engine) != self._config:
            raise RuntimeError('Configuration changed after start; restore it before reset')
        self._check_limits()

    def move(self, target_rad):
        """Start an idle Move; invalid or busy requests leave a running Move intact."""
        if not self.ready:
            raise RuntimeError('Wait for ready physics and explicitly reset any fault')
        try:
            with self.runtime.tensor():
                self._check_configuration()
        except Exception as error:
            self._fail(str(error))
            raise
        if self.core.status not in ('moving', 'settling', 'stopping') and not self._all_stopped:
            raise RuntimeError('Wait until all fingers have stopped before a new Move')
        self.core.move(target_rad)

    def stop(self):
        """Cancel immediately, zero velocity and hold fresh actual position."""
        if self.closed or self._stopping:
            return
        self._stopping = self.stop_pending = True
        if self.core:
            self.core.stop(self.last_position if self.last_position is not None else float('nan'))
        errors = []
        try:
            if self._writable and not (self.runtime.timeline.is_stopped()
                                      and not self.arm.is_physics_tensor_entity_valid()):
                with self.runtime.tensor():
                    try:
                        self.arm.set_dof_velocity_targets(0., dof_indices=[self.joint])
                    except Exception as error:
                        errors.append(str(error))
                    try:
                        q, _ = self._read_joint()
                        self.core.stop(q)
                        self._hold_position = q
                        self.arm.set_dof_position_targets(q, dof_indices=[self.joint])
                    except Exception as error:
                        errors.append(str(error))
        except Exception as error:
            errors.append(str(error))
        finally:
            self._stopping = False
        if errors:
            reason = 'Could not stop drive: ' + '; '.join(errors)
            self.last_error = self.last_error or reason
            self.core.status = 'fault'
            self._valid_time, self._stopped_s = None, 0.
            self._stopping = True
            try:
                self.runtime.timeline.pause()
            finally:
                self._stopping = False
            raise RuntimeError(reason)
        self.stop_pending = False
        if self.last_error and self.core:
            self.core.status = 'fault'

    def _fail(self, reason):
        self.last_error = self.last_error or reason
        self._valid_time, self._stopped_s = None, 0.
        try:
            self.stop()
        except Exception:
            pass  # stop retains the pending cancellation and pauses physics.

    def reset(self):
        """Clear a fault only after 0.1 s of fresh valid standstill; never replay."""
        if not self.started or self.closing:
            raise RuntimeError('Start a controller before reset')
        try:
            if not self._fresh() or self._stopped_s < .1:
                raise RuntimeError('Reset requires fresh playing physics stopped for 0.1 s')
            with self.runtime.tensor():
                self._check_configuration()
                q, v = self._read_joint()
                if not self._all_stopped:
                    raise RuntimeError('Reset requires stopped physics')
            self.stop()
            self.core.reset(q)
            self.last_error = None
        except Exception as error:
            self._fail(str(error))
            raise

    def _on_step(self, dt, _context=None):
        if self.closed:
            return
        if self.closing:
            self.close()
            return
        try:
            now = float(self.runtime.manager.get_simulation_time())
            previous, self.last_time = self.last_time, now
            if not math.isfinite(now) or now <= previous:
                raise RuntimeError('Physics time reset canceled the Move')
            if not math.isfinite(dt) or not 0 < dt <= .1:
                raise RuntimeError('Invalid physics step duration')
            if now-previous > dt*1.5+1e-6:
                raise RuntimeError('Physics samples were missed; reset before a new Move')
            with self.runtime.tensor():
                self._check_configuration()
                q, v = self._read_joint()
                if self.stop_pending:
                    self.stop()
                previous_status = self.core.status
                target = self.core.update(q, v, dt)
                if target.status == 'obstructed' and previous_status != 'obstructed':
                    self._hold_position = q
                position = (target.position if target.status in ('moving', 'settling', 'reached')
                            else self._hold_position)
                self.arm.set_dof_position_targets(position, dof_indices=[self.joint])
                self.arm.set_dof_velocity_targets(target.velocity, dof_indices=[self.joint])
            self.last_position, self.last_velocity = q, v
            self._valid_time, self._dt = now, dt
            self._stopped_s = self._stopped_s+dt if self._all_stopped else 0.
            self.last_sample = dict(time_s=now, measured_rad=q, velocity_rad_s=v,
                                    target_rad=position, target_velocity_rad_s=target.velocity,
                                    status=self.status)
            if self.on_sample is not None:
                self.on_sample(dict(self.last_sample))
        except Exception as error:
            self._fail(str(error))

    def _on_timeline(self, event):
        if self.closed or self._stopping:
            return
        if event.type == self.runtime.stop_event:
            self.close()
        elif event.type == self.runtime.pause_event and not self.closing:
            self._fail('Simulation paused; reset before a new Move')
        elif event.type == self.runtime.play_event and self.stop_pending:
            if self.closing:
                self.close()
            else:
                try:
                    self.stop()
                except Exception:
                    pass

    def close(self):
        """Hold, remove callbacks and release ownership. Retry returned errors."""
        if self.closed:
            return []
        self.closing = True
        errors = []
        try:
            self.stop()
        except Exception as error:
            errors.append(str(error))
        if not errors:
            for name, remove in (
                    ('callback_id', lambda x: self.runtime.manager.deregister_callback(x)),
                    ('timeline_subscription', lambda x: x.unsubscribe())):
                try:
                    value = getattr(self, name)
                    if value is not None:
                        remove(value)
                        setattr(self, name, None)
                except Exception as error:
                    errors.append(str(error))
        if errors:
            self.last_error, self.stop_pending = '; '.join(errors), True
        else:
            if self._owners.get(self.key, lambda: None)() is self:
                del self._owners[self.key]
            self.closed, self.started = True, False
            self.arm = None
        return errors
