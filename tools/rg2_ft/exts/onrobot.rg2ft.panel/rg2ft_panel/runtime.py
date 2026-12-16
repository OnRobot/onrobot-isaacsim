"""Scene-bound controller; physics callbacks own all solver reads and writes."""
import copy
import importlib.util
from pathlib import Path
import time
import sys

import numpy as np
import warp as wp
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager as SM
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from .control import Control, WidthKinematics, physx_velocity_ceiling

CONTROLLER_DIR = Path(__file__).resolve().parents[3]
REPOSITORY_DIR = CONTROLLER_DIR.parents[1]
ASSET_DIR = REPOSITORY_DIR / 'assets/onrobot_rg2_ft/simready_usd'
STUFF_DIR = REPOSITORY_DIR
PHYSICS_HZ = 600.
CONTROL_HZ = 120.
SENSOR_TIMEOUT_S = .1
if str(STUFF_DIR) not in sys.path:
    sys.path.insert(0, str(STUFF_DIR))
from tools.rg2_ft import plane_runtime


def load_adapter(name):
    # Unique module names keep the separate gripper test panels isolated.
    spec = importlib.util.spec_from_file_location('rg2ft_controller_' + name, CONTROLLER_DIR / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Controller:
    def __init__(self, root='/World/rg2_ft'):
        self.root = root.rstrip('/')
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.engine = SM.get_active_physics_engine()
        self.callbacks = []
        self.session_properties = {}
        self.previous_newton_config = None
        self.previous_device = None
        self.art = self.sensors = self.motion = self.imu = None
        self.sample_age_s = 0.
        self.sample_identity = None
        self.pending = None
        self.stop_pending = False
        self.ready = self.driving = self.closed = False
        self.faulted = False
        self.last_torque = 0.
        self.last_sample_wall = None
        # Optional integration hooks, called only by the physics owner.
        self.before_step = None
        self.on_observation = None
        self.on_imu = None
        self._state = {'connected': False, 'ready': False, 'width_m': None,
                       'moving': None, 'grip': None, 'sample': None, 'imu': None,
                       'message': 'Not connected', 'error': None}

    def connect(self):
        try:
            return self._connect()
        except Exception as error:
            try:
                self.disconnect()
            except Exception as cleanup_error:
                raise RuntimeError(f'{error}; connection cleanup failed: {cleanup_error}') from error
            raise

    def _connect(self):
        if self.timeline.is_playing() or not self.timeline.is_stopped():
            raise RuntimeError('Stop the timeline before Apply. Then press Play to read sensors.')
        if self.stage is None or not Sdf.Path(self.root).IsAbsoluteRootOrPrimPath() or self.root == '/':
            raise ValueError('Choose an absolute RG2-FT prim path')
        self.engine = SM.get_active_physics_engine()
        prim = self.stage.GetPrimAtPath(self.root)
        if not prim:
            raise ValueError(f'No gripper prim at {self.root}. Copy its path from the Stage tree, then Apply.')
        variant = prim.GetVariantSet('Physics').GetVariantSelection()
        required_engine = {'physx': 'physx', 'mujoco': 'newton'}.get(variant)
        if required_engine is None:
            raise ValueError(f"Asset Physics={variant!r}. Select 'physx' or 'mujoco' on {self.root} before Apply.")
        if self.engine != required_engine:
            label = 'PhysX' if required_engine == 'physx' else 'Newton'
            raise RuntimeError(
                f"Physics mismatch: asset={variant!r}; active engine={self.engine!r}. "
                f'With the timeline stopped, choose {label} in the viewport physics menu, then Apply. '
                'Opening a USD does not switch engines.')
        if not np.isclose(UsdGeom.GetStageMetersPerUnit(self.stage), 1):
            raise ValueError('The controller requires a scene in metres')
        for side in ('left', 'right'):
            path = self.root + f'/Geometry/{side}_finger_tip_link/frames/{side}_finger_tip_center_link/contact_wrench'
            if not self.stage.GetPrimAtPath(path):
                raise ValueError('Choose rg2_ft: missing ' + path)
        self.kin = WidthKinematics(self.stage, self.root)
        self.control = Control(self.kin)
        mount = UsdPhysics.FixedJoint.Get(self.stage, self.root + '/Physics/root_joint')
        from tools.rg2_ft import wrist_mounted
        mounted = wrist_mounted(self.stage, self.root, mount, self.engine)
        if self.engine == 'physx':
            ceiling = float(np.rad2deg(physx_velocity_ceiling(self.kin)))
            for joint in Usd.PrimRange(prim):
                if joint.IsA(UsdPhysics.RevoluteJoint):
                    self._session_set(joint, 'physxJoint:maxJointVelocity', Sdf.ValueTypeNames.Float,
                                      ceiling)
        scenes = [p for p in self.stage.Traverse() if p.IsA(UsdPhysics.Scene)]
        if len(scenes) != 1:
            raise RuntimeError('This controller requires one PhysicsScene; found ' + str([str(p.GetPath()) for p in scenes]))
        scene = scenes[0]
        # Session-only configuration. Never Save the user's scene or asset.
        if self.stage.GetEndTimeCode() <= self.stage.GetStartTimeCode():
            raise ValueError('Set timeline End above Start before Apply (for example, End = 1000000 frames).')
        settings = [('physxScene:timeStepsPerSecond', Sdf.ValueTypeNames.UInt, int(PHYSICS_HZ)),
                    ('physxScene:disableSleeping', Sdf.ValueTypeNames.Bool, True)]
        if self.engine == 'physx':
            settings += [('physxScene:enableGPUDynamics', Sdf.ValueTypeNames.Bool, False),
                         ('physxScene:broadphaseType', Sdf.ValueTypeNames.Token, 'MBP')]
        for name, typ, value in settings:
            self._session_set(scene, name, typ, value)
        # Explicitly register an existing scene on Kit 110 before setup. Its
        # automatic registry can still be empty immediately after an open.
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            SM.set_default_physics_scene(str(scene.GetPath()))
            self.previous_device = SM.get_physics_sim_device()
            SM.setup_simulation(dt=1/PHYSICS_HZ, device='cpu')
        # Newton imports the explicit world anchor. The PhysX asset is now a
        # genuine fixed-base articulation and preserves its placed pose itself.
        if self.engine == 'newton' and mount and not mount.GetBody0Rel().GetTargets():
            from scipy.spatial.transform import Rotation
            body = self.stage.GetPrimAtPath(mount.GetBody1Rel().GetTargets()[0])
            matrix = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(body)).T
            local_q = mount.GetLocalRot1Attr().Get()
            rotation = Rotation.from_quat([*local_q.GetImaginary(), local_q.GetReal()]).as_matrix()
            quat = Rotation.from_matrix(matrix[:3, :3] @ rotation).as_quat()
            position = matrix[:3, 3] + matrix[:3, :3] @ np.array(mount.GetLocalPos1Attr().Get())
            self._session_set(mount.GetPrim(), 'physics:localPos0', Sdf.ValueTypeNames.Point3f, Gf.Vec3f(*position))
            self._session_set(mount.GetPrim(), 'physics:localRot0', Sdf.ValueTypeNames.Quatf,
                              Gf.Quatf(float(quat[3]), Gf.Vec3f(*quat[:3])))
        if self.engine == 'newton':
            from isaacsim.physics.newton import (get_newton_config, configure_newton,
                                                NewtonConfig, MuJoCoSolverConfig)
            self.previous_newton_config = copy.deepcopy(get_newton_config())
            cfg = copy.deepcopy(self.previous_newton_config) or NewtonConfig()
            cfg.num_substeps = 1
            cfg.use_cuda_graph = False
            cfg.time_step_app = True
            cfg.physics_frequency = PHYSICS_HZ
            cfg.solver_cfg = MuJoCoSolverConfig(use_mujoco_cpu=True, use_mujoco_contacts=True)
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                configure_newton(cfg)
        if not mounted:
            plane_runtime.configure({'GRIPPER_PATH': self.root, 'PHYSICS_DT': 1/PHYSICS_HZ})
            self.motion = plane_runtime.prepare_rg2_ft_motion()
            self.motion.finger_controller_active = True
        for callback, event in ((self._setup, SimulationEvent.SIMULATION_SETUP),
                                (self._pre, SimulationEvent.PHYSICS_PRE_STEP),
                                (self._post, SimulationEvent.PHYSICS_POST_STEP),
                                (self._stopped, SimulationEvent.SIMULATION_STOPPED)):
            self.callbacks.append(SM.register_callback(callback, event))
        self._state.update(connected=True, engine=self.engine,
                           message='Connected. Press Play for live readings; motion requires a command.')
        return self

    def _session_set(self, prim, name, typ, value):
        layer = self.stage.GetSessionLayer()
        path = str(prim.GetPath()) + '.' + name
        prior = Sdf.Layer.CreateAnonymous()
        if layer.GetPropertyAtPath(path):
            Sdf.CreatePrimInLayer(prior, prim.GetPath())
            Sdf.CopySpec(layer, path, prior, path)
        self.session_properties[path] = prior
        with Usd.EditContext(self.stage, layer):
            prim.CreateAttribute(name, typ, custom=False).Set(value)

    def _setup(self, _event):
        if self.closed:
            return
        if self.faulted:
            self._pause()
            return
        try:
            if SM.get_active_physics_engine() != self.engine:
                raise RuntimeError('Backend changed. Stop and Apply again.')
            view = SM.get_physics_simulation_view()
            self.art = view.create_articulation_view(self.root + '/Geometry/base_link')
            if self.art.count != 1:
                raise RuntimeError('Expected one standalone RG2-FT articulation')
            self.driver_index = self.art.shared_metatype.dof_names.index(self.kin.driver)
            self.indices = wp.array([0], dtype=wp.int32, device=self.art.get_dof_positions().device)
            self.saved = {name: getattr(self.art, 'get_dof_' + name)().numpy().copy()
                          for name in ('stiffnesses', 'dampings', 'max_forces')}
            if self.engine == 'newton':
                import isaacsim.physics.newton as newton
                self.ns = newton.acquire_stage()
                load_adapter('mujoco_setup').configure_loop_constraints(self.ns, self.stage, self.root)
                ji = self.ns.builder.joint_label.index(self.root + '/Physics/' + self.kin.driver)
                self.q_index = self.ns.builder.joint_q_start[ji]
                self.d_index = self.ns.builder.joint_qd_start[ji]
                solver = self.ns.solver
                joint_ids = np.flatnonzero(solver.mjc_jnt_to_newton_dof.numpy()[0] == self.d_index)
                self.native_actuators = np.flatnonzero(np.isin(solver.mj_model.actuator_trnid[:, 0], joint_ids))
                if not len(self.native_actuators):
                    raise RuntimeError('Cannot identify the RG2-FT MuJoCo actuator')
            base = load_adapter('fingertip_sensors').FingertipSensors
            root = self.root
            class ExternalContactSensors(base):
                def _matches_payload(self, path):
                    return path != root and not path.startswith(root + '/')
            self.sensors = ExternalContactSensors(self.stage, self.engine, self.root, payload=None)
            self.imu = None
            self._state.update(imu=None, imu_error=None)
            try:
                self.imu = load_adapter('imu_sensor').ImuSensor(self.stage, self.root)
            except Exception as error:
                self._state['imu_error'] = str(error)
            self.control = Control(self.kin)
            self.control_elapsed = 0.
            self.sample_age_s = 0.
            self.sample_identity = None
            self._state['sample'] = None
            self.last_torque = 0.
            self.control_updates = 0
            self.native_mode = None
            self.previous_control_q = None
            self.ready, self.driving = True, False
            self._state.update(ready=True, error=None, message='Live; no motion command')
        except Exception as error:
            self._fail(error)

    def _read_joint(self):
        if self.engine == 'newton':
            values = (float(self.ns.state_0.joint_q.numpy()[self.q_index]),
                      float(self.ns.state_0.joint_qd.numpy()[self.d_index]))
        else:
            values = (float(self.art.get_dof_positions().numpy()[0, self.driver_index]),
                      float(self.art.get_dof_velocities().numpy()[0, self.driver_index]))
        if not all(np.isfinite(value) for value in values):
            raise ValueError('Joint feedback is not finite')
        return values

    def joint_positions(self):
        """Measured articulation joints; callers derive velocity over their sample window."""
        values = self.art.get_dof_positions().numpy()[0]
        names = self.art.shared_metatype.dof_names
        if len(values) != len(names) or not np.all(np.isfinite(values)):
            raise ValueError('Articulation joint feedback is incomplete or not finite')
        return dict(zip(names, map(float, values)))

    def _set_driver(self, name, value):
        if not np.isfinite(value):
            raise ValueError('Non-finite joint command: ' + name)
        if self.engine == 'newton' and name == 'position_targets':
            index = self.q_index if self.ns.model.use_coord_layout_targets else self.d_index
            wp.copy(self.ns.control.joint_target_q,
                    wp.array([value], dtype=wp.float32, device='cpu'), dest_offset=index, count=1)
            return
        values = getattr(self.art, 'get_dof_' + name)().numpy().copy()
        values[0, self.driver_index] = value
        getattr(self.art, 'set_dof_' + name)(
            wp.array(values, dtype=wp.float32, device=self.indices.device), self.indices)

    def _sync_native_drive(self):
        # Newton 1.5 updates mjw_model gains on JOINT_DOF_PROPERTIES but omits
        # their CPU copy. Synchronize only this gripper's existing actuator(s).
        if self.engine == 'newton':
            solver = self.ns.solver
            ids = self.native_actuators
            for name in ('actuator_gainprm', 'actuator_biasprm'):
                getattr(solver.mj_model, name)[ids] = getattr(solver.mjw_model, name).numpy()[0, ids]

    def _take_control(self):
        if not self.driving:
            # A failed write must still leave cleanup responsible for this joint.
            self.driving = True
            self._set_driver('stiffnesses', 0.)
            self._set_driver('dampings', 0.)
            self._set_driver('max_forces', 10.)
            self._sync_native_drive()

    def _torque(self, value):
        if not np.isfinite(value):
            raise ValueError('Non-finite joint torque command')
        if self.engine == 'newton':
            forces = self.ns.control.joint_f.numpy().copy()
            forces[self.d_index] = value
            self.ns.control.joint_f.assign(forces)
        else:
            self._set_driver('actuation_forces', value)

    def _pre(self, dt, context):
        if self.faulted and not self.closed:
            self._pause()
            return
        if not self.ready or self.closed:
            return
        try:
            if self.before_step is not None:
                self.before_step()
            if not 0 < dt <= 1/CONTROL_HZ + 1e-6:
                raise RuntimeError('Physics must run at least as fast as the 120 Hz controller')
            # Stop is applied on this physics step, even between controller
            # ticks and before any previous force/velocity output can be reused.
            stopping = self.stop_pending
            if stopping:
                self.stop_pending = False
                q, _ = self._read_joint()
                self.control.stop(q)
                self._take_control()
                self.last_torque = 0.
                self._torque(0.)
                self._set_driver('velocity_targets', 0.)
                self._set_driver('position_targets', q)
                self._set_driver('stiffnesses', 20.)
                self._set_driver('dampings', .2)
                self._set_driver('max_forces', min(10., self.kin.jacobian(q)*self.control.force))
                self._sync_native_drive()
                self.native_mode = 'position'
            self.sample_age_s += float(dt)
            # Use physics time: a slow renderer is not a missing acquisition.
            # No fresh contact sample must ever leave a force loop integrating.
            if self.sample_age_s > SENSOR_TIMEOUT_S:
                raise RuntimeError('Contact feedback did not advance within 100 ms of simulation time')
            if stopping:
                # Hold for this step even when a new target arrived after Stop.
                self.previous_control_q = q
                self.control_elapsed = 0.
                return
            self.control_elapsed += float(dt)
            if self.control_elapsed + 1e-9 >= 1/CONTROL_HZ:
                elapsed = self.control_elapsed
                self.control_elapsed = max(0., self.control_elapsed - 1/CONTROL_HZ)
                q, qd = self._read_joint()
                sample = self._state['sample']
                if sample is None:
                    if self.driving or self.pending:
                        raise RuntimeError('No contact feedback available')
                    return
                normals = self._normal_forces(sample)
                # Determine actual motion across controller ticks. Constraint
                # correction can leave a nonzero instantaneous PhysX qd even
                # when successive joint positions are stationary in contact.
                qd = 0. if self.previous_control_q is None else (q-self.previous_control_q)/elapsed
                self.previous_control_q = q
                command, self.pending = self.pending, None
                if command:
                    if command[0] == 'velocity':
                        self.control.velocity(command[1], q, bounds=command[2], force=command[3])
                    else:
                        self.control.command(command[1], command[2], q)
                torque = self.control.step(q, qd, normals, elapsed)
                self.control_updates += 1
                if torque is not None:
                    force_mode = self.control.mode == 'force'
                    max_force = min(10., self.kin.jacobian(q)*self.control.force)
                    applied_torque = torque + .05*qd if force_mode else 0.
                    outputs = (torque, applied_torque, max_force,
                               self.control.reference_q, self.control.reference_qd)
                    if not all(np.isfinite(value) for value in outputs):
                        raise ValueError('Controller produced a non-finite command')
                    self._take_control()
                    mode = 'force' if force_mode else 'position'
                    if mode != self.native_mode:
                        # The solver evaluates the fast inner PD/damping term
                        # implicitly; only the outer command/force loop is 120 Hz.
                        self._set_driver('stiffnesses', 0. if force_mode else 20.)
                        self._set_driver('dampings', .05 if force_mode else .2)
                        self._sync_native_drive()
                        self.native_mode = mode
                    if force_mode:
                        self._set_driver('velocity_targets', 0.)
                        self._set_driver('max_forces', 10.)
                        self.last_torque = applied_torque
                    else:
                        self._set_driver('position_targets', self.control.reference_q)
                        self._set_driver('velocity_targets', self.control.reference_qd)
                        self._set_driver('max_forces', max_force)
                        self.last_torque = 0.
            if self.driving:
                self._torque(self.last_torque)
        except Exception as error:
            self._fail(error)

    def _post(self, dt, context):
        if not self.ready or self.closed:
            return
        try:
            # IMU loss is independent of contact control. Never substitute a
            # commanded pose, gravity-only value or old reading for failed data.
            try:
                imu = self.imu.update(float(dt)) if self.imu is not None else None
                if imu is not None:
                    self._state.update(imu=imu, imu_error=None)
                    if self.on_imu is not None:
                        self.on_imu(imu)
            except Exception as error:
                if self.imu is not None:
                    self.imu.reset()
                self._state.update(imu=None, imu_error=str(error))
            sample = self.sensors.update(float(dt))
            if sample is None:
                return
            q, qd = self._read_joint()
            state = dict(self._state)
            if sample:
                self._normal_forces(sample)
                identity = (sample['sequence'], sample['time_s'])
                if (isinstance(identity[0], bool) or not isinstance(identity[0], int) or identity[0] < 1 or
                        not np.isfinite(identity[1]) or identity[1] <= 0 or
                        (self.sample_identity is not None and any(
                            value <= old for value, old in zip(identity, self.sample_identity)))):
                    raise ValueError('Contact acquisition sequence and time must advance')
                self.sample_identity = identity
                self.sample_age_s = 0.
                state['sample'] = sample
                self.last_sample_wall = time.monotonic()
            state.update(width_m=self.kin.width(q), joint_q=q, joint_qd=qd,
                         moving=abs(self.control.filtered_qd) > .02, grip=self.control.grip,
                         message=self.control.outcome, mode=self.control.mode)
            self._state = state
            if self.on_observation is not None:
                self.on_observation(state)
        except Exception as error:
            self._fail(error)

    @staticmethod
    def _normal_forces(sample):
        values = [sample['sensors'][side]['normal_force_n'] for side in ('left', 'right')]
        if not all(np.isfinite(value) and value >= 0 for value in values):
            raise ValueError('Pad normal forces must be finite and nonnegative')
        return values

    def _pause(self):
        self.timeline.pause()
        self.timeline.commit()

    def _disable_drive(self):
        """Clear this controller's outputs even if joint feedback cannot be read."""
        errors = []
        self.last_torque = 0.
        if self.driving and self.art is not None:
            operations = [('torque', lambda: self._torque(0.))]
            operations += [(name, lambda name=name: self._set_driver(name, 0.))
                           for name in ('velocity_targets', 'stiffnesses', 'dampings', 'max_forces')]
            operations.append(('native gains', self._sync_native_drive))
            for name, operation in operations:
                try:
                    operation()
                except Exception as error:
                    errors.append(f'{name}: {error}')
        return errors

    def _fail(self, error):
        self.ready = False
        self.faulted = True
        self.pending = None
        self.stop_pending = False
        self.last_sample_wall = None
        errors = []
        try:
            self._pause()
        except Exception as cleanup_error:
            errors.append(f'pause: {cleanup_error}')
        errors.extend(self._disable_drive())
        message = str(error) + '. Stop the timeline, then Play before sending a new command.'
        if errors:
            message += ' Cleanup failed: ' + '; '.join(errors)
        self._state = dict(self._state, ready=False, sample=None, imu=None, width_m=None, moving=None,
                           grip=None, error=message, message=message)
        return errors

    def _stopped(self, _event):
        self.ready = self.driving = False
        self.faulted = False
        self.last_torque = 0.
        self.art = self.sensors = self.imu = None
        self.pending = None
        self.stop_pending = False
        self.last_sample_wall = None
        self.sample_age_s = 0.
        self.sample_identity = None
        self._state = dict(self._state, ready=False, sample=None, imu=None, width_m=None, moving=None,
                           grip=None, message='Timeline stopped. Press Play to reconnect sensors.')

    def command(self, width, force):
        self.kin.angle(width)
        if not np.isfinite(force) or not .05 <= force <= 40:
            raise ValueError('Force target must be 0.05-40 N')
        if not self.ready or not self.timeline.is_playing():
            raise RuntimeError('Press Play and wait for live readings before sending a command')
        self.pending = ('move', float(width), float(force))

    def command_velocity(self, joint_velocity, *, bounds=None, force=0.):
        if not np.isfinite(joint_velocity) or abs(joint_velocity) > np.deg2rad(67.4):
            raise ValueError('Joint velocity must be within +/-67.4 degrees/s')
        if not np.isfinite(force) or (force != 0. and not 3. <= force <= 40.):
            raise ValueError('Velocity force target must be zero or 3-40 N')
        if not self.ready or not self.timeline.is_playing():
            raise RuntimeError('Press Play and wait for live readings before sending a command')
        bounds = (self.kin.lower, self.kin.upper) if bounds is None else tuple(bounds)
        if len(bounds) != 2 or not all(np.isfinite(v) for v in bounds) or not (
                self.kin.lower <= bounds[0] < bounds[1] <= self.kin.upper):
            raise ValueError('Velocity bounds must lie within the physical joint limits')
        self.pending = ('velocity', float(joint_velocity), bounds, float(force))

    def stop(self):
        # A later position or velocity target must not overwrite Stop.
        self.pending = None
        self.stop_pending = self.ready

    def snapshot(self):
        state = dict(self._state)
        state['live'] = bool(self.ready and self.timeline.is_playing() and
                             self.last_sample_wall is not None and time.monotonic()-self.last_sample_wall < .5)
        state['paused'] = self.ready and not self.timeline.is_playing()
        return state

    def _restore_drive(self):
        if self.driving and self.art is not None:
            errors = self._disable_drive()
            if errors:
                raise RuntimeError('Cannot clear joint drive: ' + '; '.join(errors))
            q, _ = self._read_joint()
            self._set_driver('position_targets', float(np.clip(q, self.kin.lower, self.kin.upper)))
            for name, values in self.saved.items():
                self._set_driver(name, float(values[0, self.driver_index]))
            self._sync_native_drive()
        self.driving = False

    def disconnect(self, closing_stage=False):
        if self.closed:
            return
        cleanup_errors = []
        if not closing_stage:
            try:
                # Pause before touching solver buffers from a UI callback.
                if self.timeline.is_playing():
                    self._pause()
                if self.faulted:
                    errors = self._disable_drive()
                    if errors:
                        raise RuntimeError('; '.join(errors))
                else:
                    self._restore_drive()
            except Exception as error:
                cleanup_errors = self._fail(error)
        if cleanup_errors:
            # Removing callbacks while an output is still set would also remove
            # the fault guard. Stop/reset physics before releasing ownership.
            try:
                self.timeline.stop()
                self.timeline.commit()
                if not self.timeline.is_stopped():
                    raise RuntimeError('Timeline did not stop')
            except Exception as error:
                self.ready = False
                self.faulted = True
                message = self._state['error'] + f' Cannot disconnect until physics stops: {error}'
                self._state.update(error=message, message=message)
                raise RuntimeError(message) from error
        self.ready = self.driving = False
        self.pending = None
        self.stop_pending = False
        self.last_torque = 0.
        errors = []
        if self.motion:
            self.motion.finger_controller_active = False
            if closing_stage or self.timeline.is_stopped():
                try:
                    self.motion.close()
                except Exception as error:
                    errors.append(f'mounting helper: {error}')
        for callback in tuple(self.callbacks):
            try:
                SM.deregister_callback(callback)
                self.callbacks.remove(callback)
            except Exception as error:
                errors.append(f'callback: {error}')
        if not closing_stage:
            if self.previous_device is not None:
                try:
                    with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                        SM.set_device(self.previous_device)
                    self.previous_device = None
                except Exception as error:
                    errors.append(f'device: {error}')
            layer = self.stage.GetSessionLayer() if self.session_properties else None
            for path, prior in tuple(self.session_properties.items()):
                try:
                    prop = layer.GetPropertyAtPath(path)
                    if prop:
                        prop.owner.RemoveProperty(prop)
                    if prior.GetPropertyAtPath(path):
                        Sdf.CopySpec(prior, path, layer, path)
                    del self.session_properties[path]
                except Exception as error:
                    errors.append(f'{path}: {error}')
        if self.previous_newton_config is not None:
            try:
                from isaacsim.physics.newton import configure_newton
                configure_newton(self.previous_newton_config)
                self.previous_newton_config = None
            except Exception as error:
                errors.append(f'Newton configuration: {error}')
        if errors:
            # Outputs are disabled; keep failed resources available to retry.
            raise RuntimeError('Controller cleanup failed: ' + '; '.join(errors))
        self.closed = True
        self.art = self.sensors = self.imu = None
        self._state = dict(self._state, connected=False, ready=False, sample=None, imu=None,
                           message=self._state['error'] or 'Disconnected', width_m=None, moving=None, grip=None)
