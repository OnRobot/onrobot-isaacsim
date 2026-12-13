"""Rigid fingertip contact wrenches and ideal proximity rays on both CPU backends.

Wrenches are loads ON the pad. The contact and measurement views use the
same band centre and finger marking, but different axes.
Normal force is the positive sum of contact normal magnitudes against the
selected payload. MuJoCo uses mj_contactForce; PhysX uses normal impulses plus
friction anchors. This is a contact sensor, not an internal joint load cell.
"""
import numpy as np
import re


def pose_matrix(pose):
    from scipy.spatial.transform import Rotation
    result = np.eye(4)
    result[:3,:3] = Rotation.from_quat(np.asarray(pose)[3:7]).as_matrix()
    result[:3,3] = pose[:3]
    return result


def reduce_contacts(contacts, frame):
    """Reduce world contact forces/couples about a sensor origin, then rotate."""
    f, tau = np.zeros(3), np.zeros(3)
    normal = 0.
    for c in contacts:
        f += c['force']
        tau += np.cross(c['point']-frame[:3,3],c['force']) + c['couple']
        normal += c['normal']
    return np.r_[frame[:3,:3].T @ f, frame[:3,:3].T @ tau], normal, f


class FingertipSensors:
    def __init__(self, stage, engine, root='/World/RG2FT', payload='/World/Workpiece', sides=('left','right')):
        from pxr import UsdGeom
        from isaacsim.core.simulation_manager import SimulationManager as SM
        engine='newton' if engine=='mujoco' else engine
        if engine not in ('newton','physx'):raise ValueError('Supported backends: physx or newton with MuJoCo')
        self.stage, self.engine, self.root, self.payload = stage, engine, root, payload
        self.config, self.views, self.ids = {}, {}, {}
        cache=UsdGeom.XformCache()
        self.view=SM.get_physics_simulation_view()
        if engine=='newton':
            import isaacsim.physics.newton
            import mujoco
            self.ns=isaacsim.physics.newton.acquire_stage()
            if not getattr(self.ns.solver,'use_mujoco_cpu',False):raise RuntimeError('This sensor adapter is qualified for SolverMuJoCo CPU only')
            self.mujoco=mujoco
            self.model,self.data=self.ns.solver.mj_model,self.ns.solver.mj_data
            self.geom_names=[]
            for i in range(self.model.ngeom):
                name=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,i) or ''
                candidate=re.sub(r'_\d+$','',name)
                self.geom_names.append(candidate if candidate.startswith('/') and stage.GetPrimAtPath(candidate) else name)
        else:
            import omni.physx
            self.sim=omni.physx.get_physx_simulation_interface()
            self.query=omni.physx.get_physx_scene_query_interface()
        for side in sides:
            body=root+f'/Geometry/{side}_finger_tip_link'
            frame=body+f'/frames/{side}_finger_tip_center_link'
            force=stage.GetPrimAtPath(frame+'/contact_wrench')
            ray=stage.GetPrimAtPath(frame+'/proximity')
            if not force or not ray: raise RuntimeError('Missing authored fingertip sensors: '+frame)
            other = 'right' if side == 'left' else 'left'
            if stage.GetPrimAtPath(f'{frame}/{other}_ft_sensor_link'):
                raise ValueError('RG2-FT measurement frame on the wrong finger: ' + frame)
            measurement = f'{frame}/{side}_ft_sensor_link'
            prim = stage.GetPrimAtPath(measurement)
            relative=cache.GetLocalToWorldTransform(stage.GetPrimAtPath(frame))*cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body)).GetInverse()
            cfg={'body':body,'frame':frame,'relative':np.asarray(relative).T,
                 'measurement':measurement,
                 'collider':str(force.GetRelationship('sensor:collider').GetTargets()[0]),
                 'capacity':np.array(force.GetAttribute('sensor:capacity').Get()),
                 'resolution':np.array(force.GetAttribute('sensor:resolution').Get()),
                 'frequency':float(force.GetAttribute('sensor:frequencyHz').Get()),
                 'origin':np.array(ray.GetAttribute('sensor:origin').Get()),
                 'direction':np.array(ray.GetAttribute('sensor:direction').Get()),
                 'range':ray.GetAttribute('sensor:maxRange').Get()}
            if prim and prim.IsActive():
                # Gf uses row vectors. This maps CAD column vectors to measurement axes.
                cfg['cad_to_sensor'] = np.asarray(UsdGeom.Xformable(prim).GetLocalTransformation())[:3,:3]
            self.config[side]=cfg
            if engine=='newton':
                if body in self.ns.builder.body_label:self.ids[side]=self.ns.builder.body_label.index(body)
                else:cfg['static_pose']=np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body))).T
                gi=self.geom_names.index(cfg['collider'])
                cfg['mj_body_id']=int(self.model.geom_bodyid[gi])
            else:self.views[side]=self.view.create_rigid_body_view(body)
        frequencies={c['frequency'] for c in self.config.values()}
        if len(frequencies)!=1 or min(frequencies)<=0:raise ValueError('Sensor rates must be positive and equal')
        self.frequency=frequencies.pop()
        self.elapsed=0.;self.sequence=0;self.duration=0.
        self.accum={s:np.zeros(10) for s in sides}
        self.latest=None
        self.payload_accum=np.zeros(6)
        self.non_pad_paths=set()

    def frame(self,side):
        if 'static_pose' in self.config[side]:return self.config[side]['static_pose']@self.config[side]['relative']
        if self.engine=='newton': pose=self.ns.state_0.body_q.numpy()[self.ids[side]]
        else: pose=self.views[side].get_transforms().numpy()[0]
        return pose_matrix(pose) @ self.config[side]['relative']

    def _matches_payload(self,path):
        return self.payload is None or path==self.payload or path.startswith(self.payload+'/')

    def contacts(self,dt):
        result={s:[] for s in self.config}
        if self.engine=='newton':
            for i in range(self.data.ncon):
                c=self.data.contact[i]
                names=[self.geom_names[int(g)] for g in (c.geom1,c.geom2)]
                for side,cfg in self.config.items():
                    if cfg['collider'] not in names: continue
                    k=names.index(cfg['collider'])
                    if not self._matches_payload(names[1-k]):continue
                    f=np.zeros(6);self.mujoco.mj_contactForce(self.model,self.data,i,f)
                    if f[0]<=0:continue
                    basis=np.array(c.frame).reshape(3,3).T
                    sign=-1 if k==0 else 1
                    result[side].append({'point':np.array(c.pos),'force':sign*basis@f[:3],
                                         'couple':sign*basis@f[3:],'normal':float(f[0])})
        else:
            from pxr import PhysicsSchemaTools
            headers,points,anchors=self.sim.get_full_contact_report()
            for h in headers:
                colliders=[str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.collider0,h.collider1)]
                actors=[str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.actor0,h.actor1)]
                for side,cfg in self.config.items():
                    if cfg['collider'] not in colliders:continue
                    k=colliders.index(cfg['collider'])
                    if not self._matches_payload(actors[1-k]):continue
                    sign=1 if k==0 else -1
                    for j in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                        c=points[j];f=np.array(c.impulse)/dt
                        result[side].append({'point':np.array(c.position),'force':sign*f,
                                            'couple':np.zeros(3),'normal':abs(float(f@np.array(c.normal)))})
                    for j in range(h.friction_anchors_offset,h.friction_anchors_offset+h.num_friction_anchors_data):
                        c=anchors[j]
                        result[side].append({'point':np.array(c.position),'force':sign*np.array(c.impulse)/dt,
                                            'couple':np.zeros(3),'normal':0.})
        return result

    def proximity(self,side,frame=None):
        cfg=self.config[side];frame=self.frame(side) if frame is None else frame
        origin=frame[:3,3]+frame[:3,:3]@cfg['origin']
        direction=frame[:3,:3]@cfg['direction'];direction/=np.linalg.norm(direction)
        # Backtrack 1 mm so compliant contacts do not put the query inside the payload.
        backoff=.001;start=origin-backoff*direction
        distance=None;hit=None
        if self.engine=='newton':
            geom=np.array([-1],dtype=np.int32)
            exclude=cfg['mj_body_id'] if cfg['mj_body_id']>0 else -1
            travelled=0.
            for _ in range(16):
                d=self.mujoco.mj_ray(self.model,self.data,start+travelled*direction,direction,None,True,exclude,geom)
                if d<0:break
                d+=travelled
                if not self.geom_names[geom[0]].startswith(cfg['body']+'/'):break
                travelled=d+1e-7
                if travelled>cfg['range']+backoff:d=-1;break
            else:
                # The last hit still belongs to this finger, not the workpiece.
                d = -1
            if d>=0 and d<=cfg['range']+backoff:
                distance=max(0.,float(d-backoff));hit=self.geom_names[geom[0]]
        else:
            hits=[]
            def callback(h):
                if str(h.rigid_body)!=cfg['body']:
                    hits.append((float(h.distance),str(h.collision)))
                return True
            self.query.raycast_all(tuple(start),tuple(direction),cfg['range']+backoff,callback)
            if hits:
                d,hit=min(hits);distance=max(0.,d-backoff)
        return {'valid':distance is not None,'distance_m':distance,'hit':hit,
                'origin_world_m':origin.tolist(),'direction_world':direction.tolist()}

    def payload_contact_forces(self,dt):
        """Independent payload balance, including contacts outside fingertip pads."""
        total=np.zeros(3);other=np.zeros(3);paths=set()
        pads={c['collider'] for c in self.config.values()}
        if self.payload is None:return total,other,paths
        if self.engine=='newton':
            for i in range(self.data.ncon):
                c=self.data.contact[i];names=[self.geom_names[int(g)] for g in (c.geom1,c.geom2)]
                matching=[k for k,n in enumerate(names) if self._matches_payload(n)]
                if not matching:continue
                k=matching[0];f=np.zeros(6);self.mujoco.mj_contactForce(self.model,self.data,i,f)
                force=(1 if k==1 else -1)*np.array(c.frame).reshape(3,3).T@f[:3]
                total+=force
                if names[1-k] not in pads:
                    other+=force
                    if np.linalg.norm(force)>1e-6:paths.add(names[1-k])
        else:
            from pxr import PhysicsSchemaTools
            headers,points,anchors=self.sim.get_full_contact_report()
            for h in headers:
                actors=[str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.actor0,h.actor1)]
                matching=[k for k,n in enumerate(actors) if self._matches_payload(n)]
                if not matching:continue
                k=matching[0];force=np.zeros(3)
                for j in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):force+=np.array(points[j].impulse)/dt
                for j in range(h.friction_anchors_offset,h.friction_anchors_offset+h.num_friction_anchors_data):force+=np.array(anchors[j].impulse)/dt
                force*=1 if k==0 else -1;total+=force
                other_path=str(PhysicsSchemaTools.intToSdfPath(h.collider1 if k==0 else h.collider0))
                if other_path not in pads:
                    other+=force
                    if np.linalg.norm(force)>1e-6:paths.add(other_path)
        return total,other,paths

    def read_raw(self,dt):
        contacts=self.contacts(dt);result={}
        for side,cfg in self.config.items():
            frame=self.frame(side)
            wrench,normal,world_force=reduce_contacts(contacts[side],frame)
            result[side]={'wrench':wrench,'normal':normal,'force_world':world_force,'frame':frame}
        return result

    def update(self,dt):
        """Call exactly once after each physics step. Returns a new 150 Hz sample or None.

        Contact forces are averaged over elapsed steps; rays are instantaneous.
        1 ms physics yields alternating 6/7 ms sample intervals, with no drift.
        """
        raw=self.read_raw(dt)
        total,other,paths=self.payload_contact_forces(dt)
        self.payload_accum+=np.r_[total,other]*dt;self.non_pad_paths.update(paths)
        self.elapsed+=dt;self.duration+=dt
        for side,r in raw.items():self.accum[side]+=np.r_[r['wrench'],r['normal'],r['force_world']]*dt
        if self.elapsed+1e-10 < (self.sequence+1)/self.frequency:return None
        self.sequence+=1
        output={'sequence':self.sequence,'time_s':self.elapsed,'window_s':self.duration,'sensors':{}}
        output['measurement_sensors'] = {}
        payload=self.payload_accum/self.duration
        output.update(payload_total_force_world_n=payload[:3].tolist(),non_pad_payload_force_world_n=payload[3:].tolist(),
                      non_pad_contact_paths=sorted(self.non_pad_paths))
        for side,cfg in self.config.items():
            avg=self.accum[side]/self.duration;wrench=avg[:6]
            ray = self.proximity(side,raw[side]['frame'])
            views = [('sensors', side, cfg['frame'], wrench)]
            if 'cad_to_sensor' in cfg:
                rotation = cfg['cad_to_sensor']
                measured = np.r_[rotation @ wrench[:3], rotation @ wrench[3:]]
                views.append(('measurement_sensors', side, cfg['measurement'], measured))
            for view, key, frame, values in views:
                output[view][key] = {
                    'frame':frame, 'normal_force_n':float(avg[6]), 'force_world_n':avg[7:].tolist(),
                    'force_n':values[:3].tolist(), 'torque_nm':values[3:].tolist(),
                    'quantized_wrench':(np.round(values/cfg['resolution'])*cfg['resolution']).tolist(),
                    'nominal_capacity_exceeded':(np.abs(values)>cfg['capacity']).tolist(),
                    'single_axis_200pct_exceeded':(np.abs(values)>2*cfg['capacity']).tolist(),
                    'proximity':ray}
            self.accum[side].fill(0)
        self.duration=0.;self.latest=output
        self.payload_accum.fill(0);self.non_pad_paths.clear()
        return output
