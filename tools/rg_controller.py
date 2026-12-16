"""Conventional unloaded motion and bounded contact for the standard RG linkage.

The motion curve is a measured approximation. Force selects speed and an
estimated joint-torque limit; it is not a measured-force feedback loop.
"""
from dataclasses import dataclass
from enum import Enum
import math


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def clamp(value, low, high):
    return min(high, max(low, value))


class Mode(str, Enum):
    IDLE = 'idle'
    MOVING = 'moving'
    APPLY_CONTACT = 'apply_contact'
    POSITION_DONE = 'position_done'
    CONTACT_HOLD = 'contact_hold'
    FAULT = 'fault'


@dataclass(frozen=True)
class Config:
    """Selected fingertip geometry and model-specific unloaded motion parameters."""
    model: str = 'rg2'
    joint_upper_rad: float | None = None
    motion_stiffness: float = 100.
    motion_damping: float = 8.
    contact_stiffness: float = 100.
    contact_damping: float = 8.
    position_tolerance_m: float = .0005
    settled_velocity_rad_s: float = .01
    settled_time_s: float = .10
    progress_timeout_s: float = 1.
    progress_distance_m: float = .00005
    feedback_tolerance_rad: float = .0001
    fingertip: str = 'standard_rubber'

    def __post_init__(self):
        if self.model not in ('rg2', 'rg6'):
            raise ValueError('Choose rg2 or rg6')
        if self.fingertip not in ('standard_rubber', 'x_shape'):
            raise ValueError('Choose standard_rubber or x_shape fingertips')
        if self.joint_upper_rad is None:
            upper = 68.34241 if self.model == 'rg6' else 70.06
            if self.fingertip == 'x_shape':
                upper = 74.36126 if self.model == 'rg6' else 75.26381
            object.__setattr__(self, 'joint_upper_rad', math.radians(upper))
        for key, value in vars(self).items():
            if key not in ('model', 'fingertip') and (not finite(value) or value <= 0):
                raise ValueError(f'{key} must be finite and positive')
        if not self.closed_angle_rad < self.joint_upper_rad < self.phase_rad+math.pi/2:
            raise ValueError('Joint limits must stay in the opening branch of the linkage')

    @property
    def length_m(self):
        return .080 if self.model == 'rg6' else .055

    @property
    def phase_rad(self):
        return math.asin((.0042 if self.model == 'rg6' else .0025)/self.length_m)

    @property
    def gap_offset_m(self):
        if self.fingertip == 'x_shape':
            return -.0008 if self.model == 'rg6' else -.0042
        return -.0016 if self.model == 'rg6' else -.0039

    @property
    def maximum_force_n(self):
        return 120. if self.model == 'rg6' else 40.

    @property
    def closed_angle_rad(self):
        return self.phase_rad+math.asin(-self.gap_offset_m/(2*self.length_m))

    @property
    def joint_lower_rad(self):
        """Native lower limit in radians. Commands start at closed contact."""
        return self.closed_angle_rad if self.fingertip == 'x_shape' else 0.

    @property
    def physics_variant(self):
        if self.fingertip == 'x_shape':
            return 'physx_parallel_grip_tip_contact'
        return 'physx_parallel_grip'

    @property
    def maximum_aperture_m(self):
        gap = self.aperture(self.joint_upper_rad)
        return round(gap, 8) if self.fingertip == 'x_shape' else gap

    def aperture(self, angle_rad):
        self.validate_position(angle_rad)
        return 2*self.length_m*math.sin(angle_rad-self.phase_rad)+self.gap_offset_m

    def angle(self, aperture_m):
        maximum = self.maximum_aperture_m
        if not finite(aperture_m) or not -1e-12 <= aperture_m <= maximum+1e-12:
            raise ValueError('Aperture is outside the selected asset limits')
        # Unit conversions can move an endpoint by a floating-point bit.
        aperture_m = clamp(aperture_m, 0., maximum)
        if self.fingertip == 'x_shape':
            if aperture_m == maximum and aperture_m > 0.:
                return self.joint_upper_rad
            aperture_m = min(aperture_m, self.aperture(self.joint_upper_rad))
        return self.phase_rad+math.asin((aperture_m-self.gap_offset_m)/(2*self.length_m))

    def jacobian(self, angle_rad):
        self.validate_position(angle_rad)
        return 2*self.length_m*math.cos(angle_rad-self.phase_rad)

    def validate_position(self, angle_rad):
        if (not finite(angle_rad) or not
                self.closed_angle_rad-self.feedback_tolerance_rad <= angle_rad <=
                self.joint_upper_rad+self.feedback_tolerance_rad):
            tip = 'standard rubber-tip' if self.fingertip == 'standard_rubber' else 'X-tip'
            raise ValueError(f'Joint feedback is outside the {tip} range')

    def validate_force(self, force_n):
        if not finite(force_n) or not 0 < force_n <= self.maximum_force_n:
            raise ValueError(f'Force must be greater than zero and at most {self.maximum_force_n:g} N')

    def torque_limit(self, force_n, angle_rad):
        """Virtual-work estimate for the single driven joint, in Nm."""
        self.validate_force(force_n)
        return force_n*self.jacobian(angle_rad)


@dataclass(frozen=True)
class Observation:
    angle_rad: float
    velocity_rad_s: float
    contact_force_n: float
    contact_valid: bool = True
    contact_detected: bool = False


@dataclass(frozen=True)
class Output:
    position_rad: float
    velocity_rad_s: float
    torque_limit_nm: float
    mode: Mode
    reason: str = ''


class ConventionalController:
    """Move along a bounded trajectory; hold closing contact without force PI."""
    def __init__(self, config):
        self.cfg = config
        self.mode, self.reason = Mode.IDLE, ''
        self.position = self.target = config.closed_angle_rad
        self.force = 0.
        self.stop()

    def stop(self):
        self.velocity = self.age = self.dwell = self.lost_contact = 0.
        self.contact_age = 0.
        self.contact_hold_position = None
        self.settling_for = None
        self.approaching = False
        if self.mode != Mode.FAULT:
            self.mode, self.reason = Mode.IDLE, 'stopped'

    def reset(self, angle_rad):
        self.cfg.validate_position(angle_rad)
        self.mode = Mode.IDLE
        self.position = self.target = angle_rad
        self.stop()

    def command(self, aperture_m, force_n, current_angle_rad):
        target = self.cfg.angle(aperture_m)
        self.cfg.validate_force(force_n)
        self.cfg.validate_position(current_angle_rad)
        if self.mode == Mode.FAULT:
            raise RuntimeError('Reset the controller fault before sending a command')
        self.stop()
        self.position, self.target, self.force = current_angle_rad, target, force_n
        self.direction = 1. if target > current_angle_rad else -1.
        self.start = current_angle_rad
        self.progress_position, self.progress_time = current_angle_rad, 0.
        offset = .010 if current_angle_rad > target else -.010
        near_gap = clamp(aperture_m+offset, 0., self.cfg.maximum_aperture_m)
        self.approach_rad = abs(self.cfg.angle(near_gap)-target)
        self.approach_enabled = abs(target-current_angle_rad) > self.approach_rad
        rg6 = self.cfg.model == 'rg6'
        self.cruise_speed = .0072*(force_n+1.) if rg6 else .020+.0305*force_n
        reduction = ((.95 if force_n < 30. else .71) if rg6 else
                     .65+.10*clamp((10.-force_n)/5., 0., 1.))
        self.approach_speed = self.cruise_speed*reduction
        # A low-force RG6 opening can take more than 30 s at the planned speed.
        # Allow startup and settling, but keep the independent no-progress check.
        self.travel_deadline_s = max(30., 2. + abs(target-current_angle_rad)/self.approach_speed)
        self.mode, self.reason = Mode.MOVING, ''

    def _fault(self, reason):
        self.mode, self.reason = Mode.FAULT, reason
        self.velocity = 0.

    def _trajectory(self, dt):
        rg6 = self.cfg.model == 'rg6'
        force = self.force
        fraction = force/self.cfg.maximum_force_n
        delay = ((.100-.080*fraction+.08*max(0., 1.-force/60.) if self.direction > 0
                  else .065-.025*fraction) if rg6 else .012+.050*math.exp(-force/6.))
        steps = max(1, math.ceil(dt/.001))
        step_s = dt/steps
        for _ in range(steps):
            if self.age < delay and self.velocity == 0.:
                self.age += step_s
                continue
            error = self.target-self.position
            if abs(error) < .0001:
                self.position, self.velocity = self.target, 0.
                self.age += step_s
                continue
            transient = (.035 if rg6 else .120)*math.exp(-(self.age-delay)/(.4 if rg6 else .5))
            if (self.approach_enabled and abs(error) < self.approach_rad+self.velocity**2/40.
                    and (rg6 or self.age-delay > .04)):
                self.approaching = True
            speed = self.approach_speed if self.approaching else self.cruise_speed+transient
            desired = math.copysign(min(speed, math.sqrt(40.*abs(error))), error)
            acceleration = 20. if abs(desired) < abs(self.velocity) else 14.
            if not rg6 and desired*self.velocity >= 0 and abs(desired) > abs(self.velocity):
                next_velocity = self.velocity+(desired-self.velocity)*(1.-math.exp(-step_s/.040))
            else:
                next_velocity = self.velocity+clamp(desired-self.velocity,
                    -acceleration*step_s, acceleration*step_s)
            delta = .5*(self.velocity+next_velocity)*step_s
            if delta*error > 0 and abs(delta) >= abs(error):
                self.position, self.velocity = self.target, 0.
            else:
                self.position += delta
                self.velocity = next_velocity
            self.age += step_s

    def update(self, dt, obs):
        try:
            if not finite(dt) or not 0 < dt <= .1:
                raise ValueError('Invalid physics step')
            self.cfg.validate_position(obs.angle_rad)
            if (not finite(obs.velocity_rad_s) or not finite(obs.contact_force_n)
                    or obs.contact_force_n < 0 or obs.contact_valid is not True
                    or not isinstance(obs.contact_detected, bool)):
                raise ValueError('Invalid joint or contact feedback')
        except (ValueError, AttributeError):
            self._fault('Invalid joint or contact feedback')
        if self.mode in (Mode.IDLE, Mode.FAULT):
            return Output(self.position, 0., 0., self.mode, self.reason)

        gap_error = abs(self.cfg.aperture(self.target)-self.cfg.aperture(obs.angle_rad))
        settled = abs(obs.velocity_rad_s) <= self.cfg.settled_velocity_rad_s
        contact = obs.contact_detected and obs.contact_force_n > .05
        if self.mode in (Mode.APPLY_CONTACT, Mode.CONTACT_HOLD):
            self.contact_age += dt
            self.lost_contact = 0. if contact else self.lost_contact+dt
            if contact:
                self.contact_hold_position = None
            elif self.contact_hold_position is None:
                self.contact_hold_position = obs.angle_rad
            if self.mode == Mode.APPLY_CONTACT and gap_error <= self.cfg.position_tolerance_m:
                # Rubber self-contact may begin before the last motion sample
                # settles. Reaching the requested opening is a position result,
                # even if first contact began farther from that target.
                if self.settling_for != 'position':
                    self.dwell = 0.
                self.settling_for = 'position'
                self.dwell = self.dwell+dt if settled else 0.
                if self.dwell >= self.cfg.settled_time_s:
                    self.mode = Mode.POSITION_DONE
                    self.position, self.velocity = self.target, 0.
                elif self.contact_age > 2.5:
                    self._fault('Position did not settle before the timeout')
            elif self.lost_contact >= .1:
                self._fault('Contact was lost; send a new command after recovery')
            elif self.mode == Mode.APPLY_CONTACT:
                if self.settling_for != 'contact':
                    self.dwell = 0.
                self.settling_for = 'contact'
                self.dwell = self.dwell+dt if contact and settled else 0.
                if self.dwell >= self.cfg.settled_time_s:
                    self.mode = Mode.CONTACT_HOLD
                elif self.contact_age > 2.5:
                    self._fault('Closing contact did not settle before the timeout')
        elif self.mode == Mode.MOVING:
            if gap_error <= self.cfg.position_tolerance_m and settled:
                if self.settling_for != 'position':self.dwell=0.
                self.settling_for='position'
                self.dwell += dt
                if self.dwell >= self.cfg.settled_time_s:
                    self.mode = Mode.POSITION_DONE
                    self.position, self.velocity = self.target, 0.
            elif contact and self.direction < 0 and gap_error > self.cfg.position_tolerance_m:
                # Stop advancing the unloaded trajectory on first contact.
                # Waiting for standstill with a distant target keeps a saturated
                # position drive pushing through contact.
                self.mode = Mode.APPLY_CONTACT
                self.velocity = self.dwell = self.contact_age = 0.
            else:
                self.dwell = 0.
                self.settling_for = None
            progress = abs(self.cfg.aperture(self.progress_position)-self.cfg.aperture(obs.angle_rad))
            if progress >= self.cfg.progress_distance_m:
                self.progress_position, self.progress_time = obs.angle_rad, self.age
            if self.mode == Mode.MOVING:
                if self.age-self.progress_time > self.cfg.progress_timeout_s:
                    self._fault('Motion stopped making progress before the target')
                elif self.age > self.travel_deadline_s:
                    self._fault('Motion exceeded its travel deadline before the target')
                else:
                    self._trajectory(dt)
        if self.mode == Mode.FAULT:
            return Output(self.position, 0., 0., self.mode, self.reason)
        if self.mode in (Mode.APPLY_CONTACT, Mode.CONTACT_HOLD):
            torque = self.cfg.torque_limit(self.force, obs.angle_rad)
            # A small spring compression supplies bounded closing torque. A
            # distant closed target saturates the implicit drive and interacts
            # poorly with the mimic/contact constraints. Contact force is not
            # used to regulate this target.
            target = max(self.target, obs.angle_rad-torque/self.cfg.contact_stiffness)
            if self.contact_hold_position is not None:
                # Do not continue closing when contact briefly disappears.
                # Hold the first observed position while checking the timeout.
                target = self.contact_hold_position
            return Output(target, 0., torque, self.mode)
        return Output(self.position, self.velocity,
                      self.cfg.torque_limit(self.force, obs.angle_rad), self.mode)
