"""Ideal IMU at the authored RG2-FT sensor frame, using live rigid-body state.

Acceleration is specific force (a - gravity), in m/s^2. Angular velocity is in
rad/s. Orientation is tilt only, in xyzw order, with heading set to zero.
There is no noise, drift or calibrated sensor bandwidth model.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def vector(value, size, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError(f'{name} must contain {size} finite values')
    return result


def rotation(value):
    q = vector(value, 4, 'Quaternion')
    if abs(np.linalg.norm(q) - 1.) > .001:
        raise ValueError('Quaternion must be normalized')
    return Rotation.from_quat(q)


def tilt_orientation(sensor):
    """Keep roll and pitch without exposing the simulator's absolute heading."""
    up = sensor.inv().apply([0., 0., 1.])
    horizontal = math.hypot(up[1], up[2])
    roll = math.atan2(up[1], up[2]) if horizontal > 1e-10 else 0.
    pitch = math.atan2(-up[0], horizontal)
    return Rotation.from_euler('xyz', [roll, pitch, 0.])


class ImuKinematics:
    """Differentiate sensor-point velocity over consecutive acquisition windows.

    Body velocity is measured at its centre of mass in world axes. The lever
    arm accounts for tangential and centripetal acceleration at the sensor.
    Reset after a teleport or simulation reset; never difference across it.
    """

    def __init__(self, translation, orientation_xyzw, *, maximum_interval=.1):
        self.translation = vector(translation, 3, 'Mount translation')
        self.orientation = rotation(orientation_xyzw)
        if not math.isfinite(maximum_interval) or maximum_interval <= 0:
            raise ValueError('maximum_interval must be positive')
        self.maximum_interval = maximum_interval
        self.reset()

    def reset(self):
        self.previous = None

    def sample(self, time_s, pose, velocity, centre_of_mass, gravity):
        try:
            if not math.isfinite(time_s) or time_s < 0:
                raise ValueError('Acquisition time must be finite and nonnegative')
            pose = vector(pose, 7, 'Body pose')
            velocity = vector(velocity, 6, 'Body velocity')
            com = vector(centre_of_mass, 3, 'Centre of mass')
            gravity = vector(gravity, 3, 'Gravity')
            body = rotation(pose[3:])
            sensor = body * self.orientation
            lever = body.apply(self.translation - com)
            point_velocity = velocity[:3] + np.cross(velocity[3:], lever)
            previous = self.previous
            self.previous = (float(time_s), point_velocity.copy())
            if previous is None or not 0 < time_s-previous[0] <= self.maximum_interval:
                return None
            dt = time_s-previous[0]
            acceleration = (point_velocity-previous[1])/dt - gravity
            return dict(time_s=float(time_s), window_s=float(dt),
                        orientation_xyzw=tilt_orientation(sensor).as_quat().tolist(),
                        angular_velocity_rad_s=sensor.inv().apply(velocity[3:]).tolist(),
                        acceleration_m_s2=sensor.inv().apply(acceleration).tolist())
        except Exception:
            self.reset()
            raise


class ImuSensor:
    """Sample the standalone gripper's fixed IMU mount on PhysX or Newton.

    Construct after physics setup; call update once per physics step. USD is
    used only to read the fixed mounting transform. Motion comes from tensors.
    This class adds no bodies, drives, callbacks or authored USD attributes.
    """

    def __init__(self, stage, root, *, frequency=150.):
        from isaacsim.core.simulation_manager import SimulationManager as SM
        from pxr import UsdGeom
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError('IMU frequency must be positive')
        self.frame = root + '/Geometry/body_link/frames/imu_link'
        body_path = root + '/Geometry/base_link'
        frame, body = stage.GetPrimAtPath(self.frame), stage.GetPrimAtPath(body_path)
        if not frame or not body:
            raise ValueError('RG2-FT base or imu_link is missing')
        cache = UsdGeom.XformCache()
        mount = np.asarray(cache.GetLocalToWorldTransform(frame) *
                           cache.GetLocalToWorldTransform(body).GetInverse()).T
        if not np.allclose(mount[:3, :3].T @ mount[:3, :3], np.eye(3), atol=1e-6):
            raise ValueError('The IMU requires an unscaled mounting frame')
        self.model = ImuKinematics(mount[:3, 3], Rotation.from_matrix(mount[:3, :3]).as_quat())
        self.view = SM.get_physics_simulation_view()
        self.body = self.view.create_rigid_body_view(body_path)
        if self.body.count != 1:
            raise ValueError('Expected one simulated RG2-FT base body')
        self.period = 1./frequency
        self.time_s = self.elapsed = 0.
        self.sequence = 0

    def reset(self):
        self.model.reset()

    def update(self, dt):
        if not math.isfinite(dt) or not 0 < dt <= self.period + 1e-9:
            self.reset()
            raise ValueError('Physics must run at least as fast as the IMU')
        self.time_s += dt
        self.elapsed += dt
        if self.elapsed + 1e-9 < self.period:
            return None
        self.elapsed = max(0., self.elapsed-self.period)
        reading = self.model.sample(
            self.time_s, self.body.get_transforms().numpy()[0],
            self.body.get_velocities().numpy()[0], self.body.get_coms().numpy()[0, :3],
            self.view.get_gravity())
        if reading is not None:
            self.sequence += 1
            reading.update(sequence=self.sequence, frame=self.frame)
        return reading
