"""Approximate unloaded 3FG Move trajectories, in physical joint radians.

The caller supplies measured state at each physics step and applies the returned
position/velocity targets to the leader joint. This is not a force controller.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotionTarget:
    position: float
    velocity: float
    status: str


class ThreeFingerMotion:
    """Generate bounded Move targets from measurements of unloaded grippers.

    Construct after choosing the asset's finger variants. Pass its joint bounds
    and velocity limit in radians and radians/second. Call reset with the actual
    joint position after starting or resetting physics. A fault requires reset;
    neither Stop nor a new target clears it.
    """

    def __init__(self, model, lower, upper, velocity_limit):
        profiles = {'3fg15': (.090, 1.48, 20., 30.),
                    '3fg25': (.120, 1.12, 6., 20.)}
        if model not in profiles:
            raise ValueError('Choose 3fg15 or 3fg25')
        if not all(math.isfinite(v) for v in (lower, upper, velocity_limit)) or not (
                lower < upper and velocity_limit > 0):
            raise ValueError('Joint bounds and velocity limit must be finite and valid')
        self.lower, self.upper = lower, upper
        self.delay, speed, self.acceleration, self.braking = profiles[model]
        self.cruise = min(speed, velocity_limit)
        self._position = lower
        self._velocity = self._age = self._blocked_age = 0.
        self._goal = lower
        self._blocked_position = lower
        self._stop_age = 0.
        self.status = 'uninitialized'

    def _valid_position(self, position):
        return math.isfinite(position) and self.lower-.01 <= position <= self.upper+.01

    def reset(self, measured_position):
        """Hold a valid current position; do not resume an earlier command."""
        if not self._valid_position(measured_position):
            raise ValueError('Reset requires a finite position within joint bounds')
        self._position = self._goal = min(self.upper, max(self.lower, measured_position))
        self._velocity = self._age = self._blocked_age = 0.
        self._stop_age = 0.
        self._blocked_position = measured_position
        self.status = 'idle'

    def move(self, target):
        """Start an idle Move. Stop and wait for standstill before another Move."""
        if not math.isfinite(target) or not self.lower <= target <= self.upper:
            raise ValueError('Target must be finite and within the selected joint bounds')
        if self.status in ('fault', 'uninitialized'):
            raise RuntimeError('Reset with valid measured state before commanding motion')
        if self.status in ('moving', 'settling', 'stopping'):
            raise RuntimeError('Motion is busy; Stop and wait for standstill before another Move')
        self._age = 0.
        self._goal = target
        self._blocked_age = 0.
        self.status = 'moving'

    def stop(self, measured_position):
        """Hold the current position. Does not acknowledge an existing fault."""
        fault = self.status in ('fault', 'uninitialized') or not self._valid_position(measured_position)
        if self._valid_position(measured_position):
            self._position = min(self.upper, max(self.lower, measured_position))
        self._goal = self._position
        self._velocity = self._age = self._blocked_age = 0.
        self._stop_age = 0.
        self.status = 'fault' if fault else 'stopping'
        return self.target

    @property
    def target(self):
        return MotionTarget(self._position, self._velocity, self.status)

    def update(self, measured_position, measured_velocity, dt):
        """Advance by one physics step, 0 < dt <= 0.1 s.

        No wall-clock time or render rate is used. Feedback loss, nonfinite
        measurements or an invalid step latch a fault and cancel the target.
        A sustained position error with stationary fingers reports obstruction;
        it does not identify an object or measure gripping force.
        """
        if (not self._valid_position(measured_position) or
                not math.isfinite(measured_velocity) or
                not math.isfinite(dt) or not 0 < dt <= .1):
            self.stop(measured_position)
            self.status = 'fault'
            return self.target
        if self.status == 'stopping':
            self._stop_age = self._stop_age+dt if abs(measured_velocity) <= .02 else 0.
            if self._stop_age >= .1:
                self.status = 'stopped'
            return self.target
        if self.status not in ('moving', 'settling'):
            return self.target
        error = self._position-measured_position
        if abs(error) > .002:
            if self._blocked_age == 0.:
                self._blocked_position = measured_position
            self._blocked_age += dt
        else:
            self._blocked_age = 0.
        if self._blocked_age >= .3:
            # Contact solvers can report oscillating instantaneous velocities
            # while the joint makes no sustained progress. Use displacement.
            if abs(measured_position-self._blocked_position) < .001:
                self.stop(measured_position)
                self.status = 'obstructed'
                return self.target
            self._blocked_age = 0.
        # Keep the reference close to the actual joint when an object blocks it.
        # This prevents a distant target from accumulating while contact persists.
        self._position = min(measured_position+.04, max(measured_position-.04, self._position))
        self._position = min(self.upper, max(self.lower, self._position))
        steps = max(1, math.ceil(dt/.001))
        step_dt = dt/steps
        for _ in range(steps):
            self._age += step_dt
            if self._age < self.delay:
                continue
            distance = self._goal-self._position
            if abs(distance) < 1e-7 and abs(self._velocity) <= self.braking*step_dt:
                self._position, self._velocity = self._goal, 0.
                break
            # Allow for one step of integration and the half-step trapezoid.
            # Starting braking at the continuous-time stopping distance would
            # leave nonzero speed when the discrete trajectory reaches its goal.
            brake_step = 1.5*self.braking*step_dt
            braking_speed = max(0., math.sqrt(brake_step**2 + 2*self.braking*abs(distance))-brake_step)
            desired = math.copysign(min(self.cruise, braking_speed), distance)
            rate = self.braking if (desired*self._velocity < 0 or
                                   abs(desired) < abs(self._velocity)) else self.acceleration
            velocity = self._velocity + max(-rate*step_dt, min(rate*step_dt, desired-self._velocity))
            displacement = (self._velocity+velocity)*.5*step_dt
            if (displacement*distance > 0 and abs(displacement) >= abs(distance)
                    and abs(self._velocity) <= self.braking*step_dt):
                self._position, self._velocity = self._goal, 0.
                break
            self._position += displacement
            self._velocity = velocity
            if not self.lower <= self._position <= self.upper:
                self._position = min(self.upper, max(self.lower, self._position))
                self._velocity = 0.
        if abs(self._position-self._goal) < 1e-7 and self._velocity == 0:
            self.status = ('reached' if abs(measured_position-self._goal) <= .002 and
                           abs(measured_velocity) <= .02 else 'settling')
        return self.target
