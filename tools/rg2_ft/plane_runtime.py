"""Shared floating-base force controller used by the panel and movement script."""
# ---------------------- Editable settings ----------------------
GRIPPER_PATH = "/World/rg2_ft"  # Change if your instance has another path.
POSITION_STIFFNESS_N_M = 1200.0
POSITION_DAMPING_N_S_M = 120.0
POSITION_INTEGRAL_N_M_S = 300.0       # Slowly compensates unknown held payloads.
INTEGRAL_FORCE_LIMIT_N = 25.0
FORCE_LIMIT_N = 60.0                 # Total vector magnitude, including gravity.
ROTATION_STIFFNESS_NM_RAD = 10.0
ROTATION_DAMPING_NM_S_RAD = 0.2
TORQUE_LIMIT_NM = 5.0
POSITION_TOLERANCE_M = 0.005
SETTLE_SPEED_M_S = 0.005
SETTLE_TIMEOUT_S = 10.0
PHYSICS_DT = 1.0 / 600.0
# ---------------------------------------------------------------


import asyncio
from collections import deque
import gc
import importlib.util
import math
from pathlib import Path

import numpy as np
import warp as wp
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Sdf, Usd, UsdGeom, UsdPhysics
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager as SM


_DIRECTIONS = {"right": 0, "up_right": 45, "up": 90, "up_left": 135,
               "left": 180, "down_left": 225, "down": 270, "down_right": 315}


def direction_degrees(direction):
    if isinstance(direction, str):
        name = direction.strip().lower().replace("-", "_").replace(" ", "_")
        if name in _DIRECTIONS:
            return _DIRECTIONS[name]
        raise ValueError("Use a named direction or an angle divisible by 45 degrees")
    if isinstance(direction, bool):
        raise ValueError("Direction cannot be a boolean")
    angle = float(direction)
    if not math.isfinite(angle) or not math.isclose(angle / 45, round(angle / 45), abs_tol=1e-9):
        raise ValueError("Direction must be a finite multiple of 45 degrees")
    return int(round(angle)) % 360


def positive_finite(name, value):
    if isinstance(value, bool) or not math.isfinite(float(value)) or float(value) <= 0:
        raise ValueError(f"{name} must be positive and finite")
    return float(value)


class MotionProfile:
    """Symmetric trapezoid (or triangle) of commanded speed, starting at rest."""

    def __init__(self, distance_m, speed_m_s, acceleration_m_s2):
        self.distance = positive_finite("distance_m", distance_m)
        speed = positive_finite("speed_m_s", speed_m_s)
        self.acceleration = positive_finite("acceleration_m_s2", acceleration_m_s2)
        self.peak_speed = min(speed, math.sqrt(self.distance * self.acceleration))
        self.accel_time = self.peak_speed / self.acceleration
        self.accel_distance = 0.5 * self.acceleration * self.accel_time**2
        self.cruise_time = max(0., self.distance - 2 * self.accel_distance) / self.peak_speed
        self.total_time = 2 * self.accel_time + self.cruise_time

    def sample(self, t):
        t = max(0., float(t))
        if t >= self.total_time:
            return self.distance, 0., 0.
        if t < self.accel_time:
            return .5 * self.acceleration * t*t, self.acceleration * t, self.acceleration
        if t < self.accel_time + self.cruise_time:
            return self.accel_distance + self.peak_speed*(t-self.accel_time), self.peak_speed, 0.
        remaining = self.total_time - t
        return self.distance - .5*self.acceleration*remaining**2, self.acceleration*remaining, -self.acceleration


def rotate(q, v):
    """Rotate vector(s) by normalized tensor quaternions in XYZW order."""
    xyz = q[..., :3]
    return v + 2 * np.cross(xyz, np.cross(xyz, v) + q[..., 3:4]*v)


def orientation_error(target, actual):
    # target * inverse(actual): shortest world-frame rotation from actual to target.
    xyz = -target[3]*actual[:3] + actual[3]*target[:3] - np.cross(target[:3], actual[:3])
    w = float(np.dot(target, actual))
    if w < 0:
        xyz, w = -xyz, -w
    length = float(np.linalg.norm(xyz))
    return 2*xyz if length < 1e-10 else xyz * (2*math.atan2(length, w)/length)


def limited(vector, maximum):
    length = np.linalg.norm(vector)
    return vector * min(1., maximum/max(length, 1e-12))


def _loop_helper():
    from tools.rg2_ft import mujoco_setup
    return mujoco_setup


def retire_duplicate_movers(stage, root, keep=None):
    """Remove this gripper's pre-shared script instances, including editor contexts.

    Older scripts own callbacks and a USD subscription in private execution
    namespaces. Reloading the panel/module cannot reach those instances through
    module globals. Match the exact RG2-FT class, stage, root and session-layer
    marker; never deregister unrelated simulation callbacks.
    """
    duplicates = []
    for obj in gc.get_objects():
        if type(obj).__name__ != 'PlaneMover' or obj is keep:
            continue
        data = vars(obj)
        layer = data.get('layer')
        if (data.get('closed', True) or data.get('stage') != stage
                or data.get('root') != root or layer is None
                or layer.GetDisplayName() != 'rg2_ft_plane_motion.usda'):
            continue
        duplicates.append(obj)
    if not duplicates:
        return 0
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_stopped() and (keep is None or keep.closed):
        raise RuntimeError('Stop once before replacing the legacy RG2-FT mover')
    playing = timeline.is_playing()
    if playing:
        timeline.pause()
        timeline.commit()
    try:
        for obj in duplicates:
            if timeline.is_stopped():
                obj.close()
            else:
                # Removing a composed articulation layer during Play/Pause
                # invalidates PhysX tensor views even when the surviving
                # layer authors equivalent values. Retire only callbacks
                # now; remove the redundant layer on the next Stop.
                for callback in obj.callbacks:
                    SM.deregister_callback(callback)
                obj.callbacks = []
                obj.subscription = None
                obj.queue.clear()
                obj.current = None
                obj.base = obj.art = None
                obj.closed = True
                if not hasattr(keep, 'retired_layers'):
                    keep.retired_layers = []
                keep.retired_layers.append(obj.layer)
    finally:
        if playing:
            timeline.play()
    print(f'Removed {len(duplicates)} duplicate RG2-FT mover(s) for {root}; one base controller remains.')
    return len(duplicates)


class PlaneMover:
    def __init__(self, stage, root, engine, layer, gravity):
        self.stage, self.root, self.engine, self.layer = stage, root, engine, layer
        self.session_layer = stage.GetSessionLayer()
        self.gravity = gravity
        self.queue, self.current = deque(), None
        self.base = self.art = None
        self.target = self.orientation = None
        self.integral = np.zeros(3)
        self.last_force, self.last_torque = np.zeros(3), np.zeros(3)
        self.completed, self.error, self.closed = [], None, False
        self.last_failure = None
        self.retired_layers = []
        self.drive_values = None
        self.finger_controller_active = False
        self.callbacks = [SM.register_callback(self.setup, SimulationEvent.SIMULATION_SETUP),
                          SM.register_callback(self.pre_step, SimulationEvent.PHYSICS_PRE_STEP),
                          SM.register_callback(self.timeline_stop, SimulationEvent.SIMULATION_STOPPED)]
        self.subscription = omni.usd.get_context().get_stage_event_stream().create_subscription_to_pop(self.stage_event)

    def setup(self, event):
        try:
            sim = SM.get_physics_simulation_view()
            self.base = sim.create_rigid_body_view(self.root + "/Geometry/base_link")
            self.art = sim.create_articulation_view(self.root + "/Geometry/base_link")
            if self.base.count != 1 or self.art.count != 1:
                raise RuntimeError("Expected one floating RG2-FT articulation")
            if self.art.shared_metatype.fixed_base:
                raise RuntimeError("Gripper is still fixed to world; check for stronger session overrides")
            self.ids = wp.array([0], dtype=wp.uint32, device="cpu")
            self.masses = self.art.get_masses().numpy()[0].astype(float)
            owned_bodies = {p.GetName() for p in Usd.PrimRange(self.stage.GetPrimAtPath(self.root))
                            if p.HasAPI(UsdPhysics.RigidBodyAPI)}
            # Newton's articulation view lists closed-loop child bodies again.
            # They refer to the same physical links, not additional mass.
            seen = set()
            for i, name in enumerate(self.art.shared_metatype.link_names):
                # The bundled Newton view can also group other world-root
                # articulations (e.g. a workpiece slider) into this view.
                if name in seen or name.rsplit('/', 1)[-1] not in owned_bodies:
                    self.masses[i] = 0.
                seen.add(name)
            self.mass = float(self.masses.sum())
            self.local_coms = self.art.get_coms().numpy()[0, :, :3].astype(float)
            self.base_com = self.base.get_coms().numpy()[0, :3].astype(float)
            pose = self.base.get_transforms().numpy()[0].astype(float)
            self.target, self.orientation = pose[:3].copy(), pose[3:].copy()
            self.integral[:] = 0
            self.drive_values = None
            if self.engine == "newton":
                from isaacsim.physics.newton import acquire_stage
                self.ns = acquire_stage()
                self.newton_base = list(self.ns.model.body_label).index(self.root + "/Geometry/base_link")
                self.native_body_ids = [i for i,name in enumerate(self.ns.model.body_label)
                                        if name.startswith(self.root + '/Geometry/')]
                self.native_masses = self.ns.model.body_mass.numpy()[self.native_body_ids].astype(float)
                self.native_coms = self.ns.model.body_com.numpy()[self.native_body_ids].astype(float)
                self.mass = float(self.native_masses.sum())
                self.base_com = self.ns.model.body_com.numpy()[self.newton_base].astype(float)
                _loop_helper().configure_loop_constraints(self.ns, self.stage, self.root)
                from tools.rg2_ft import driven_finger
                self.joint = driven_finger(self.stage, self.root)
                self.driver = self.art.shared_metatype.dof_names.index(self.joint.GetName())
                ji = self.ns.builder.joint_label.index(str(self.joint.GetPath()))
                di = self.ns.builder.joint_qd_start[ji]
                self.target_q_index = self.ns.builder.joint_q_start[ji] if self.ns.model.use_coord_layout_targets else di
                self.target_qd_index = di
                native_joints = np.flatnonzero(self.ns.solver.mjc_jnt_to_newton_dof.numpy()[0] == di)
                self.actuators = np.flatnonzero(np.isin(self.ns.solver.mj_model.actuator_trnid[:, 0], native_joints))
            self.error = None
            print(f"RG2-FT floating mount active: {self.mass:.6f} kg, {self.engine}.")
        except Exception as exc:
            self.fail(exc)

    def sync_drive(self):
        # Newton 1.5/native CPU does not forward live USD angular drive edits.
        fields = ("targetPosition", "targetVelocity", "stiffness", "damping", "maxForce")
        values = tuple(self.joint.GetAttribute("drive:angular:physics:" + name).Get() for name in fields)
        if values == self.drive_values:
            return
        for name, value in zip(("position_targets", "velocity_targets", "stiffnesses", "dampings", "max_forces"), values):
            value = 0. if value is None else value
            if name in ("position_targets", "velocity_targets"):
                value = np.deg2rad(value)
                # A floating root has 7 coordinates but only 6 velocities.
                # This tensor version incorrectly uses DOF indices for both
                # target layouts. Write just this hinge's actual target slot.
                buffer = self.ns.control.joint_target_q if name == "position_targets" else self.ns.control.joint_target_qd
                index = self.target_q_index if name == "position_targets" else self.target_qd_index
                wp.copy(buffer, wp.array([value], dtype=wp.float32, device="cpu"), dest_offset=index, count=1)
                continue
            elif name in ("stiffnesses", "dampings"):
                value *= 180 / np.pi
            data = getattr(self.art, "get_dof_" + name)().numpy().copy()
            data[0, self.driver] = value
            getattr(self.art, "set_dof_" + name)(wp.array(data, dtype=wp.float32, device="cpu"), self.ids)
        for name in ("actuator_gainprm", "actuator_biasprm"):
            getattr(self.ns.solver.mj_model, name)[self.actuators] = getattr(self.ns.solver.mjw_model, name).numpy()[0, self.actuators]
        self.drive_values = values

    def move(self, direction, distance_m, speed_m_s, acceleration_m_s2):
        angle = direction_degrees(direction)
        profile = MotionProfile(distance_m, speed_m_s, acceleration_m_s2)
        axis = np.array([0., math.cos(math.radians(angle)), math.sin(math.radians(angle))])
        axis[np.abs(axis) < 1e-12] = 0.
        self.ensure_available()
        self.queue.append(dict(type="move", angle=angle, axis=axis, profile=profile, elapsed=0., start=None))
        omni.timeline.get_timeline_interface().play()
        print(f"Queued RG2-FT {angle}°: {profile.distance:g} m, {profile.total_time:.2f} s + settling")
        return profile.total_time

    def sleep(self, seconds):
        seconds = positive_finite("seconds", seconds)
        self.ensure_available()
        self.queue.append(dict(type="sleep", duration=seconds, elapsed=0.))
        omni.timeline.get_timeline_interface().play()
        return seconds

    def ensure_available(self):
        if self.closed or omni.usd.get_context().get_stage() != self.stage:
            raise RuntimeError("Scene changed; run move_rg2_ft_plane.py again")
        if self.error:
            raise RuntimeError(self.error + "; stop the timeline and rerun the script")

    def pre_step(self, dt, context):
        if self.error or self.closed:
            return
        try:
            if self.base is None:
                raise RuntimeError("Physics initialized without the mover setup callback")
            if self.engine == "newton" and not self.finger_controller_active:
                self.sync_drive()
            self.advance(float(dt))
        except Exception as exc:
            self.fail(exc)

    def advance(self, dt):
        pose = self.base.get_transforms().numpy()[0].astype(float)
        velocity = self.base.get_velocities().numpy()[0].astype(float)
        p, q, omega = pose[:3], pose[3:], velocity[3:]
        v = velocity[:3] - np.cross(omega, rotate(q, self.base_com))
        if not np.isfinite(np.r_[pose, velocity]).all():
            raise RuntimeError("Non-finite gripper state")
        if self.current is None and self.queue:
            self.current = self.queue.popleft()
            if self.current["type"] == "move":
                self.current["start"] = self.target.copy()
        wanted_v, wanted_a = np.zeros(3), np.zeros(3)
        item = self.current
        if item:
            item["elapsed"] += dt
            if item["type"] == "sleep":
                done = item["elapsed"] >= item["duration"]
            else:
                profile = item["profile"]
                s, speed, acceleration = profile.sample(item["elapsed"])
                self.target = item["start"] + item["axis"] * s
                wanted_v, wanted_a = item["axis"] * speed, item["axis"] * acceleration
                ended = item["elapsed"] >= profile.total_time
                done = ended and np.linalg.norm(self.target-p) < POSITION_TOLERANCE_M and np.linalg.norm(v) < SETTLE_SPEED_M_S
                if ended and item["elapsed"] > profile.total_time + SETTLE_TIMEOUT_S:
                    raise RuntimeError("Move could not reach its target; check collisions, force limit and load")
            if done:
                self.completed.append(dict(type=item["type"], elapsed_s=item["elapsed"], position_m=p.tolist(),
                                           target_m=self.target.tolist()))
                self.current = None
        error = self.target - p
        if np.linalg.norm(error) > .15:
            raise RuntimeError("Tracking error exceeded 15 cm; simulation paused")
        increment = POSITION_INTEGRAL_N_M_S * error * dt
        candidate = limited(self.integral + increment, INTEGRAL_FORCE_LIMIT_N)
        feedforward = self.mass * (wanted_a - self.gravity)
        force = feedforward + POSITION_STIFFNESS_N_M*error + POSITION_DAMPING_N_S_M*(wanted_v-v) + candidate
        if np.linalg.norm(force) <= FORCE_LIMIT_N:
            self.integral = candidate
        force = limited(force, FORCE_LIMIT_N)
        if self.engine == 'newton':
            links = self.ns.state_0.body_q.numpy()[self.native_body_ids].astype(float)
            coms = links[:, :3] + rotate(links[:, 3:], self.native_coms)
            centroid = np.sum(self.native_masses[:, None]*coms, axis=0)/self.mass
        else:
            links = self.art.get_link_transforms().numpy()[0].astype(float)
            coms = links[:, :3] + rotate(links[:, 3:], self.local_coms)
            centroid = np.sum(self.masses[:, None]*coms, axis=0)/self.mass
        torque = (ROTATION_STIFFNESS_NM_RAD*orientation_error(self.orientation, q)
                  - ROTATION_DAMPING_NM_S_RAD*omega + np.cross(centroid-p, feedforward))
        torque = limited(torque, TORQUE_LIMIT_NM)
        self.last_force, self.last_torque = force, torque
        # ONLY physical wrench writes during motion. Explicit world application
        # point avoids COM/origin convention differences between the backends.
        if self.engine == "newton":
            # This bundled C++ tensor backend retains a force-buffer pointer
            # while Newton swaps state_0/state_1 every step. Resolve the CURRENT
            # buffer each time, otherwise force reaches only alternate steps.
            # Newton stores world force and torque about the body's COM.
            moment = torque + np.cross(-rotate(q, self.base_com), force)
            wrench = wp.array(np.r_[force, moment].reshape(1, 6), dtype=wp.spatial_vector, device="cpu")
            wp.copy(self.ns.state_0.body_f, wrench, dest_offset=self.newton_base, count=1)
        else:
            self.base.apply_forces_and_torques_at_position(
                wp.array(force.reshape(1, 3), dtype=wp.float32, device="cpu"),
                wp.array(torque.reshape(1, 3), dtype=wp.float32, device="cpu"),
                wp.array(p.reshape(1, 3), dtype=wp.float32, device="cpu"), self.ids, True)

    def stop(self):
        """Cancel queued movement and brake/hold at the current measured pose."""
        self.queue.clear()
        self.current = None
        if self.base is not None:
            self.target = self.base.get_transforms().numpy()[0, :3].astype(float).copy()

    def timeline_stop(self, event):
        self.queue.clear()
        self.current = None
        self.base = self.art = None
        self.target = self.orientation = None
        self.integral[:] = 0
        self.error = None
        self.last_force[:], self.last_torque[:] = 0, 0
        self._remove_retired_layers()

    def _remove_retired_layers(self):
        retired = getattr(self, 'retired_layers', [])
        if retired:
            identifiers = {layer.identifier for layer in retired}
            self.session_layer.subLayerPaths = [p for p in self.session_layer.subLayerPaths
                                                if p not in identifiers]
            self.retired_layers = []

    def fail(self, error):
        self.error = str(error)
        self.last_failure = dict(error=self.error,
                                 target_m=None if self.target is None else self.target.tolist(),
                                 force_n=self.last_force.tolist(),
                                 elapsed_s=None if self.current is None else self.current['elapsed'])
        if self.base is not None:
            try:
                self.last_failure['position_m'] = self.base.get_transforms().numpy()[0, :3].tolist()
            except Exception:
                pass
        self.queue.clear()
        self.current = None
        omni.timeline.get_timeline_interface().pause()
        print("RG2-FT motion paused: " + self.error)

    def status(self):
        return dict(scene=self.stage.GetRootLayer().identifier if self.stage else None,
                    gripper_path=self.root, closed=self.closed, physics_hz=1/PHYSICS_DT,
                    backend=self.engine, active=self.current["type"] if self.current else None,
                    queued=len(self.queue), completed=len(self.completed), error=self.error,
                    last_failure=getattr(self, 'last_failure', None),
                    target_m=None if self.target is None else self.target.tolist(),
                    force_n=self.last_force.tolist(), torque_nm=self.last_torque.tolist())

    def stage_event(self, event):
        if event.type == int(omni.usd.StageEventType.CLOSING):
            self.close()

    def close(self):
        if self.closed:
            return
        for callback in self.callbacks:
            SM.deregister_callback(callback)
        self.callbacks = []
        self.subscription = None
        self.queue.clear()
        self.current = None
        self.base = self.art = None
        self.closed = True
        self._remove_retired_layers()
        layers = list(self.session_layer.subLayerPaths)
        if self.layer.identifier in layers:
            layers.remove(self.layer.identifier)
            self.session_layer.subLayerPaths = layers


def prepare_rg2_ft_motion():
    global _rg2_ft_plane_mover
    timeline = omni.timeline.get_timeline_interface()
    current_stage = omni.usd.get_context().get_stage()
    if (_rg2_ft_plane_mover and not _rg2_ft_plane_mover.closed
            and _rg2_ft_plane_mover.stage == current_stage
            and _rg2_ft_plane_mover.root == GRIPPER_PATH):
        # Legacy discovery scans Python's entire tracked heap. Do it during
        # setup only: doing it on every live target change stalls physics and
        # ROS servicing long enough to expire a command heartbeat.
        if timeline.is_stopped():
            retire_duplicate_movers(current_stage, GRIPPER_PATH, keep=_rg2_ft_plane_mover)
        _rg2_ft_plane_mover.ensure_available()
        return _rg2_ft_plane_mover
    if not timeline.is_stopped():
        raise RuntimeError("This scene has not been prepared for force motion. Install/reload the updated "
                           "RG2-FT panel, Stop and Apply once before gripping. Later mover runs work during Play.")
    retire_duplicate_movers(current_stage, GRIPPER_PATH)
    for name in ("POSITION_STIFFNESS_N_M", "POSITION_DAMPING_N_S_M", "INTEGRAL_FORCE_LIMIT_N",
                 "FORCE_LIMIT_N", "ROTATION_STIFFNESS_NM_RAD", "ROTATION_DAMPING_NM_S_RAD",
                 "TORQUE_LIMIT_NM", "POSITION_TOLERANCE_M", "SETTLE_SPEED_M_S", "SETTLE_TIMEOUT_S", "PHYSICS_DT"):
        positive_finite(name, globals()[name])
    if not math.isfinite(POSITION_INTEGRAL_N_M_S) or POSITION_INTEGRAL_N_M_S < 0:
        raise ValueError("POSITION_INTEGRAL_N_M_S must be finite and nonnegative")
    stage = omni.usd.get_context().get_stage()
    if not stage:
        raise RuntimeError("Open a scene containing the RG2-FT first")
    root = stage.GetPrimAtPath(GRIPPER_PATH)
    if not root:
        raise RuntimeError(f"RG2-FT not found at {GRIPPER_PATH}; edit GRIPPER_PATH at the top")
    variant = root.GetVariantSet("Physics").GetVariantSelection()
    if variant not in ("physx", "mujoco"):
        raise RuntimeError("Select the gripper's physx or mujoco Physics variant first")
    if UsdGeom.GetStageUpAxis(stage) != "Z" or UsdGeom.GetStageMetersPerUnit(stage) != 1:
        raise RuntimeError("This world Y-Z mover requires a Z-up stage in metres")
    mount = UsdPhysics.Joint(stage.GetPrimAtPath(GRIPPER_PATH + "/Physics/root_joint"))
    if not mount or mount.GetBody0Rel().GetTargets():
        raise RuntimeError("Expected a standalone gripper mounted to world, not a robot arm")
    from tools.rg2_ft import check_single_mount
    check_single_mount(stage, root, mount)
    scenes = [UsdPhysics.Scene(p) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if len(scenes) != 1:
        raise RuntimeError("Expected one PhysicsScene in the current stage")
    if _rg2_ft_plane_mover:
        _rg2_ft_plane_mover.close()
    engine = "newton" if variant == "mujoco" else "physx"
    app = omni.kit.app.get_app()
    if engine == "newton":
        for name in ("isaacsim.physics.newton", "isaacsim.physics.newton.tensors"):
            if not app.get_extension_manager().set_extension_enabled_immediate(name, True):
                raise RuntimeError("Could not enable " + name)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if SM.get_active_physics_engine() != engine and not SM.switch_physics_engine(engine):
            raise RuntimeError("Could not select " + engine)
    try:
        import carb
        from omni.physxsupportui.bindings._physxSupportUi import SETTINGS_PHYSICS_INSPECTOR_ENABLED
        carb.settings.get_settings().set_bool(SETTINGS_PHYSICS_INSPECTOR_ENABLED, False)
    except ImportError:
        pass
    layer = Sdf.Layer.CreateAnonymous("rg2_ft_plane_motion.usda")
    stage.GetSessionLayer().subLayerPaths.insert(0, layer.identifier)
    try:
        with Usd.EditContext(stage, layer):
            mount.CreateJointEnabledAttr(False)
            for prim in Usd.PrimRange(root):
                if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                    prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                if prim.HasAPI("PhysxArticulationAPI"):
                    prim.RemoveAppliedSchema("PhysxArticulationAPI")
            base = stage.GetPrimAtPath(GRIPPER_PATH + "/Geometry/base_link")
            UsdPhysics.ArticulationRootAPI.Apply(base)
            if engine == "physx":
                base.AddAppliedSchema("PhysxArticulationAPI")
                for name, typ, value in (("enabledSelfCollisions", Sdf.ValueTypeNames.Bool, True),
                                         ("solverPositionIterationCount", Sdf.ValueTypeNames.Int, 64),
                                         ("solverVelocityIterationCount", Sdf.ValueTypeNames.Int, 4)):
                    base.CreateAttribute("physxArticulation:"+name, typ, custom=False).Set(value)
                scenes[0].GetPrim().CreateAttribute('physxScene:enableExternalForcesEveryIteration', Sdf.ValueTypeNames.Bool, custom=False).Set(True)
            SM.set_default_physics_scene(str(scenes[0].GetPath()))
            SM.setup_simulation(dt=PHYSICS_DT, device="cpu")
        if engine == "newton":
            from isaacsim.physics.newton import configure_newton, NewtonConfig, MuJoCoSolverConfig
            with Usd.EditContext(stage, layer):
                configure_newton(NewtonConfig(num_substeps=1, use_cuda_graph=False, time_step_app=True,
                                             physics_frequency=1/PHYSICS_DT,
                                             solver_cfg=MuJoCoSolverConfig(use_mujoco_cpu=True, use_mujoco_contacts=True)))
        direction = np.array(scenes[0].GetGravityDirectionAttr().Get(), dtype=float)
        if np.linalg.norm(direction) < 1e-12:
            direction = np.array([0., 0., -1.])
        magnitude = float(scenes[0].GetGravityMagnitudeAttr().Get())
        gravity = direction / max(np.linalg.norm(direction), 1e-12) * (9.81 if magnitude < 0 else magnitude)
        _rg2_ft_plane_mover = PlaneMover(stage, GRIPPER_PATH, engine, layer, gravity)
    except Exception:
        paths = list(stage.GetSessionLayer().subLayerPaths)
        if layer.identifier in paths:
            paths.remove(layer.identifier)
            stage.GetSessionLayer().subLayerPaths = paths
        raise
    print(f"RG2-FT Y-Z force mover ready ({engine}, {1/PHYSICS_DT:g} Hz).\n"
          f"Scene: {stage.GetRootLayer().identifier}\nGripper: {GRIPPER_PATH}\n"
          "Timeline STOPPED. Appended commands will start Play after setup.")
    return _rg2_ft_plane_mover



_rg2_ft_plane_mover = globals().get('_rg2_ft_plane_mover')

async def setup_rg2_ft_motion():
    return prepare_rg2_ft_motion()


def configure(values):
    for name in ("GRIPPER_PATH", "POSITION_STIFFNESS_N_M", "POSITION_DAMPING_N_S_M",
                 "POSITION_INTEGRAL_N_M_S", "INTEGRAL_FORCE_LIMIT_N", "FORCE_LIMIT_N",
                 "ROTATION_STIFFNESS_NM_RAD", "ROTATION_DAMPING_NM_S_RAD", "TORQUE_LIMIT_NM",
                 "POSITION_TOLERANCE_M", "SETTLE_SPEED_M_S", "SETTLE_TIMEOUT_S", "PHYSICS_DT"):
        if name in values:
            if name == 'PHYSICS_DT' and not omni.timeline.get_timeline_interface().is_stopped():
                continue  # Reusing a live mover must not change scene timing.
            if name != "GRIPPER_PATH":
                value = float(values[name])
                if not math.isfinite(value) or value < 0 or (name != "POSITION_INTEGRAL_N_M_S" and value == 0):
                    raise ValueError(name + " must be finite and positive")
            globals()[name] = values[name]
