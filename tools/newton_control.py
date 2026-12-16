"""Lifecycle and native leader drive for Isaac-hosted Newton jaw controllers."""
import math


def set_grasp_contact_options(scene):
    """Reduce slip between loaded pads in a caller-owned Newton scene, before Play."""
    from pxr import Sdf
    prim = scene.GetPrim()
    prim.AddAppliedSchema('MjcSceneAPI')
    prim.CreateAttribute('mjc:option:cone', Sdf.ValueTypeNames.Token).Set('elliptic')
    prim.CreateAttribute('mjc:option:impratio', Sdf.ValueTypeNames.Double).Set(10.)


class NativeLeaderDrive:
    """Bind one leader, its passive followers and fingertip contact geometry."""

    def __init__(self, ns, root, *, leader, followers, pad_links):
        import numpy as np
        import mujoco
        import warp as wp
        import isaacsim.physics.newton as nx
        import omni.usd
        solver = ns.solver
        if not getattr(solver, 'use_mujoco_cpu', False) or not getattr(solver, '_use_mujoco_contacts', False):
            raise RuntimeError('Use Newton with native MuJoCo CPU contacts')
        self.ns, self.wp, self.mujoco = ns, wp, mujoco
        self.solver, self.control = solver, ns.control
        self.builder, self.newton_model = ns.builder, ns.model
        self.lookup_stage, self.context, self.stage_id = nx.acquire_stage, omni.usd.get_context(), ns.stage_id
        self.model = m = solver.mj_model
        self.data = solver.mj_data
        if m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_MULTICCD:
            raise RuntimeError('Enable multi-point contacts (enable_multiccd) before Play')
        labels = list(ns.builder.joint_label)
        names = [root+'/Physics/'+n for n in (leader, *followers)]
        if any(labels.count(n) != 1 for n in names):
            raise ValueError('Expected one native joint for each gripper linkage')
        joints = [labels.index(n) for n in names]
        self.q = [ns.builder.joint_q_start[j] for j in joints]
        self.v = [ns.builder.joint_qd_start[j] for j in joints]
        self.target_index = self.q[0] if ns.model.use_coord_layout_targets else self.v[0]
        mapping = solver.mjc_jnt_to_newton_dof.numpy()
        if mapping.ndim != 2 or len(mapping) != 1:
            raise ValueError('Expected one native world')
        matches = [np.flatnonzero(mapping[0] == dof) for dof in self.v]
        if any(len(row) != 1 for row in matches):
            raise ValueError('Expected one native joint per coordinate')
        leader_id, *passive = [int(row[0]) for row in matches]
        self.joint = leader_id
        self.qpos_adr = m.jnt_qposadr[[leader_id, *passive]].copy()
        if any(len(set(map(int, indices))) != len(names)
               for indices in (self.q, self.v, self.qpos_adr, m.jnt_dofadr[[leader_id, *passive]])):
            raise ValueError('Two gripper joints share a native coordinate')
        if not np.allclose(m.qpos0[self.qpos_adr], 0.):
            raise ValueError('The stock gripper requires zero-reference native joints')
        self.armature = float(m.dof_armature[m.jnt_dofadr[leader_id]])
        if not math.isfinite(self.armature) or self.armature < 0:
            raise ValueError('Invalid native leader armature')
        joint_servo = m.actuator_trntype == mujoco.mjtTrn.mjTRN_JOINT
        ids = np.flatnonzero(joint_servo & (m.actuator_trnid[:, 0] == leader_id))
        pair = [ids[m.actuator_biasprm[ids, column] < 0] for column in (1, 2)]
        if len(ids) != 2 or any(len(row) != 1 for row in pair) or pair[0][0] == pair[1][0]:
            raise ValueError('Expected separate position and velocity servos for the leader')
        self.pos, self.vel = (int(row[0]) for row in pair)
        if not m.jnt_actfrclimited[leader_id]:
            raise ValueError('Leader must have a native actuator effort limit')
        self.saved = (m.actuator_gainprm[ids].copy(), m.actuator_biasprm[ids].copy(),
                      m.jnt_actfrcrange[leader_id].copy())
        self.ids = ids
        self.equalities = []
        for native_id, ratio in zip(passive, followers.values()):
            if np.any(joint_servo & (m.actuator_trnid[:, 0] == native_id)):
                raise ValueError('A passive follower must not have a drive')
            eq = np.flatnonzero((m.eq_type == mujoco.mjtEq.mjEQ_JOINT) &
                               (m.eq_obj1id == native_id) & (m.eq_obj2id == leader_id))
            if (len(eq) != 1 or not self.data.eq_active[eq[0]] or
                    not np.allclose(m.eq_data[eq[0], :5], [0., ratio, 0., 0., 0.])):
                raise ValueError('Native joint coupling does not match the gripper')
            self.equalities.append(int(eq[0]))
        from pxr import UsdPhysics
        self.pads, self.paths = {}, []
        movable_bodies = {}
        shapes = solver.mjc_geom_to_newton_shape.numpy()
        if shapes.shape != (1, m.ngeom):
            raise ValueError('Expected one native world')
        for i, shape in enumerate(shapes[0]):
            path = ns.builder.shape_label[shape] if shape >= 0 else ''
            body = ns.builder.shape_body[shape] if shape >= 0 else -1
            # World and kinematic/static fixtures are not grip candidates.
            movable = body >= 0 and m.body_dofnum[int(m.body_rootid[m.geom_bodyid[i]])] > 0
            if movable and body not in movable_bodies:
                body_path = ns.builder.body_label[body]
                prim = ns.usd_stage.GetPrimAtPath(body_path)
                rb = UsdPhysics.RigidBodyAPI(prim) if prim else None
                movable_bodies[body] = (body_path if rb and rb.GetRigidBodyEnabledAttr().Get()
                                        and not rb.GetKinematicEnabledAttr().Get() else None)
            self.paths.append(movable_bodies.get(body) if movable else None)
            for side, link in pad_links.items():
                if path.startswith(root+'/Geometry/'+link+'/'):
                    self.pads[i] = side
        if set(self.pads.values()) != set(pad_links):
            raise ValueError('Cannot identify the fingertips in the native contact model')
        self.root = root
        self._force = np.zeros(6)

    def activate(self):
        """The stock drive requires no changes before the first hold."""

    def read(self):
        if not self.is_current():
            raise RuntimeError('Newton rebuilt the articulation; create a new controller')
        q = self.ns.state_0.joint_q.numpy()[self.q]
        v = self.ns.state_0.joint_qd.numpy()[self.v]
        if not all(math.isfinite(x) for x in (*q, *v)):
            raise ValueError('Invalid native jaw feedback')
        return tuple(map(float, q)), tuple(map(float, v))

    def is_current(self):
        return (self.lookup_stage() is self.ns and self.ns.solver is self.solver and
                self.ns.control is self.control and self.ns.state_0 is not None and not self.replaced())

    def replaced(self):
        """A rebuild has new target indices. A stopped original build may only have lost its live state."""
        active = self.lookup_stage()
        if active is not None and active is not self.ns:
            return True
        if self.context.get_stage() is not None and self.context.get_stage_id() != self.stage_id:
            return True
        if any(current is not None and current is not original for current, original in (
                (self.ns.builder, self.builder), (self.ns.model, self.newton_model),
                (self.ns.solver, self.solver), (self.ns.control, self.control))):
            return True
        return (self.ns.solver is self.solver and
                (self.solver.mj_model is not self.model or self.solver.mj_data is not self.data))

    def retained_positions(self):
        # Timeline Stop can drop Newton's live state before its command buffers.
        # Both positions here belong to the same captured MuJoCo data as the drive.
        return tuple(map(float, self.data.qpos[self.qpos_adr]))

    def contacts(self):
        forces = {'left': {}, 'right': {}}
        # Native mesh broadphase can return thousands of separated candidates.
        # A contact without a solver constraint cannot carry normal force.
        for i in (self.data.contact.efc_address[:self.data.ncon] >= 0).nonzero()[0]:
            c = self.data.contact[i]
            for pad, other in ((c.geom1,c.geom2), (c.geom2,c.geom1)):
                if pad not in self.pads:
                    continue
                path = self.paths[other]
                if path is None or path == self.root or path.startswith(self.root+'/'):
                    continue
                self.mujoco.mj_contactForce(self.model, self.data, i, self._force)
                normal = float(self._force[0])
                if not math.isfinite(normal) or normal < 0:
                    raise ValueError('Invalid native contact normal')
                if normal:
                    side = forces[self.pads[pad]]
                    side[path] = side.get(path, 0.)+normal
        return forces

    def target(self, buf, idx, value):
        self.wp.copy(buf, self.wp.array([value], dtype=self.wp.float32, device=buf.device),
                     dest_offset=idx, count=1)

    def drive(self, kp, kd, limit, q, v=0., effort=0.):
        # Newton copies target buffers each step. The CPU solver consumes its own
        # MuJoCo servo gains; modifying the Warp-side property copy is not enough.
        m = self.model
        m.actuator_gainprm[self.pos, 0] = kp
        m.actuator_biasprm[self.pos, 1] = -kp
        m.actuator_gainprm[self.vel, 0] = kd
        m.actuator_biasprm[self.vel, 2] = -kd
        m.jnt_actfrcrange[self.joint] = (-limit, limit)
        ctrl = self.control
        self.target(ctrl.joint_target_q, self.target_index, q)
        self.target(ctrl.joint_target_qd, self.v[0], v)
        self.target(ctrl.joint_f, self.v[0], effort)

    def restore(self):
        self.model.actuator_gainprm[self.ids] = self.saved[0]
        self.model.actuator_biasprm[self.ids] = self.saved[1]
        self.model.jnt_actfrcrange[self.joint] = self.saved[2]

    def neutralize(self):
        # Safe even without a position reading: neither servo can apply a stale target.
        if self.replaced():
            return
        self.model.jnt_actfrcrange[self.joint] = (0.,0.)
        self.model.actuator_gainprm[self.ids,0] = 0.
        self.model.actuator_biasprm[self.pos,1] = self.model.actuator_biasprm[self.vel,2] = 0.
        self.target(self.control.joint_f, self.v[0], 0.)


class NewtonOwnedController:
    """Bind one controller per stage/articulation; require fresh feedback after a pause."""

    def __init__(self, root, config, core, *, on_sample=None):
        self.root, self.config, self.core, self.on_sample = root, config, core, on_sample
        self.owner_path = root+'/Physics/root_joint'
        self.binding = self.callback = self.subscription = self.owners = None
        self.closed = self.ready = False
        self.last_error = self.last_output = self.last_time = self.preload = self.last_q = None
        self.pad_contacts = {'left': {}, 'right': {}}

    def start(self):
        import omni.timeline, omni.usd
        import isaacsim.physics.newton as nx
        from isaacsim.core.simulation_manager import SimulationManager, IsaacEvents
        if self.closed:
            raise RuntimeError('Create a new controller after timeline Stop')
        if self.last_error:
            raise RuntimeError('Reset the controller fault or finish cleanup before starting')
        if self.callback is not None:
            return self
        self.manager = sm = SimulationManager
        self.timeline = omni.timeline.get_timeline_interface()
        if sm.get_active_physics_engine() != 'newton' or not self.timeline.is_playing():
            raise RuntimeError('Start Newton physics before starting the controller')
        stage = omni.usd.get_context().get_stage()
        self._check_stage(stage)
        self.key = (stage.GetRootLayer().identifier, self.owner_path)
        if not hasattr(sm, '_onrobot_gripper_controller_owners'):
            sm._onrobot_gripper_controller_owners = {}
        self.owners = sm._onrobot_gripper_controller_owners
        if self.key in self.owners and self.owners[self.key]() is not None:
            raise RuntimeError('This articulation already has a controller')
        return self._attach(self._make_binding(nx.acquire_stage()), IsaacEvents.POST_PHYSICS_STEP)

    def _attach(self, drive, post_step_event):
        q, _ = drive.read()
        self.core.reset(q[0])
        # A failed startup or teardown must leave a reachable owner for cleanup retry.
        self.owners[self.key] = lambda: self
        self.binding = drive
        try:
            drive.activate()
            self.stop()
            self.subscription = self.timeline.get_timeline_event_stream().create_subscription_to_pop(
                self._timeline_event, name=type(self).__name__)
            self.callback = self.manager.register_callback(self._step, event=post_step_event)
        except Exception as error:
            cleanup = self.close()
            if cleanup:
                raise RuntimeError(f'{error}; '+ '; '.join(cleanup)) from error
            raise
        return self

    def _require_ready(self):
        if not self.ready or self.last_error or not self.timeline.is_playing():
            raise RuntimeError('Wait for a live controller with valid feedback')

    def stop(self):
        self.core.stop()
        self.preload = self.last_output = None
        if self.binding is not None:
            try:
                if self.last_error:
                    self.binding.neutralize()
                else:
                    self._hold_here()
            except Exception as error:
                self._fault(error)
                raise

    def _hold_here(self, q=None):
        if q is None:
            q, _ = self.binding.read()
        self._validate_positions(q)
        self._hold_drive(q)

    def _hold_on_close(self):
        # A bad follower can fault the controller. It has no drive to cancel.
        # Use the captured leader to replace stale position, velocity and effort
        # targets before restoring the original gains. Never read a new stage.
        try:
            q = self.binding.read()[0] if self.binding.is_current() else self.binding.retained_positions()
        except (ValueError,RuntimeError):
            q = self.binding.retained_positions()
        if not q or not math.isfinite(q[0]):
            raise RuntimeError('No valid captured leader position for drive handoff')
        self._hold_drive(q)

    def _fault(self, error):
        self.last_error = str(error) or type(error).__name__
        self.ready = False
        self.core.stop()
        self.last_output = self.preload = None
        if self.binding.replaced():
            return  # Do not pause or write the new scene on behalf of the retired owner.
        try:
            self.binding.neutralize()
        finally:
            if self.timeline.is_playing():
                self.timeline.pause()

    def reset(self):
        """Recover after valid playing physics resumes. A reset never replays a goal."""
        if self.binding is None and not self.closed and self.callback is not None:
            raise RuntimeError('Cleanup is incomplete. Call close() again before replacing the controller')
        if self.closed or self.callback is None or not self.timeline.is_playing():
            raise RuntimeError('Reset requires a live, playing controller')
        if self.manager.get_active_physics_engine() != 'newton' or not self.binding.is_current():
            raise RuntimeError('Physics restarted. Call close() before creating a new controller')
        try:
            q, _ = self.binding.read()
            self._validate_positions(q)
            self.binding.contacts()
            self._hold_here(q)
            self.core.reset(q[0])
            self.last_error = self.last_q = self.last_time = None
            self.ready = False   # Wait for the next physics sample before accepting a move.
        except Exception as error:
            self._fault(error)
            raise

    def _timeline_event(self, event):
        from omni.timeline import TimelineEventType
        if event.type == int(TimelineEventType.STOP):
            self.close()
        elif event.type == int(TimelineEventType.PAUSE):
            self.ready = False
            self.last_q = self.last_time = None
            if not self.last_error:
                self.stop()

    def _step(self, dt, *_):
        if self.closed or self.last_error:
            return
        try:
            if not math.isfinite(dt) or not 0 < dt <= .1:
                raise RuntimeError('Invalid Newton physics timestep')
            now = float(self.manager.get_simulation_time())
            if not math.isfinite(now) or (self.last_time is not None and now <= self.last_time):
                raise RuntimeError('Newton physics time did not advance')
            q, v = self.binding.read()
            self._validate_positions(q)
            velocity = v[0] if self.last_q is None else (q[0]-self.last_q)/(now-self.last_time)
            self.last_q, self.last_time = q[0], now
            self.pad_contacts = self.binding.contacts()
            self.ready = True
            self._advance(float(dt), now, q, v, velocity, self.pad_contacts)
        except Exception as error:
            self._fault(error)

    def close(self):
        if self.closed:
            return []
        self.ready = False
        self.core.stop()
        self.last_output = self.preload = None
        errors = []
        replaced = False
        if self.binding is not None:
            try:
                # Clear motion in the captured buffers before restoring gains,
                # even if live Newton state has already disappeared.
                replaced = self.binding.replaced()
                if not replaced:
                    self._hold_on_close()
                    self.binding.restore()
                self.binding = None
            except Exception as error:
                errors.append(str(error))
                try:
                    self.binding.neutralize()
                except Exception as neutral_error:
                    errors.append(str(neutral_error))
        if self.callback is not None:
            try:
                self.manager.deregister_callback(self.callback)
                self.callback = None
            except Exception as error:
                errors.append(str(error))
        if errors:
            self.last_error = 'Cleanup incomplete: '+'; '.join(errors)
            if not replaced and self.timeline.is_playing():
                self.timeline.pause()
            return errors   # Keep ownership and allow a cleanup retry.
        self.subscription = None
        if self.owners is not None and self.owners.get(self.key, lambda: None)() is self:
            self.owners.pop(self.key)
        self.closed = True
        return []
