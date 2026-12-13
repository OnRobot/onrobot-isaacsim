"""Nominal CAD width mapping and torque controller; no simulator side effects."""
import math

import numpy as np


def physx_velocity_ceiling(kin):
    """Allow headroom above the 40 N RG2-FT free-travel reference in rad/s."""
    # Fitted closing and opening speeds from the 10 December 2026 RG2-FT
    # sweep, in m/s at nominal widths in metres. Not a trajectory or a
    # measured motor limit. Convert through the linkage at each width.
    widths = [.004, .010, .012, .020, .026, .030, .040, .048, .050, .060, .070, .080, .086, .090, .096]
    closing = [.0698349, .0765129, .0883274, .1325465, .1324823, .1300234, .1318499, .1271349,
               .1263838, .1244736, .1185821, .1078533, .0944973, .0763538, .0652042]
    opening = [.0953527, .0909094, .1012476, .1356912, .1281672, .1290444, .1376726, .1339727,
               .1341836, .1210694, .1100032, .0966097, .0727649, .0515940, .0458491]
    samples = np.linspace(.001, .099, 99)
    speeds = np.maximum(np.interp(samples, widths, closing), np.interp(samples, widths, opening))
    return 1.25 * max(float(v) * kin.travel / (.100 * kin.jacobian(kin.angle(float(w))))
                      for w, v in zip(samples, speeds))


class WidthKinematics:
    """Endpoint-normalized distal-pivot width for the standalone panel.

    The hardware's aluminium-face width is not calibrated by the CAD. This
    nominal coordinate maps open/closed limits to 100/0 mm and is explicitly
    labelled an estimate. Actual pad gap is a separate geometric quantity.
    """

    def __init__(self, stage, root):
        from scipy.spatial.transform import Rotation
        from tools.rg2_ft import driven_finger

        self._rotation = Rotation
        self.fingers = []
        driver = driven_finger(stage, root)
        self.driver = driver.GetName()
        self.lower = math.radians(driver.GetAttribute('physics:lowerLimit').Get())
        self.upper = math.radians(driver.GetAttribute('physics:upperLimit').Get())
        leader = self.driver.split('_', 1)[0]
        follower = 'right' if leader == 'left' else 'left'
        for side, sign in ((leader, 1), (follower, -1)):
            joint = stage.GetPrimAtPath(root + f'/Physics/{side}_outer_proximal_finger_joint')
            tip = stage.GetPrimAtPath(root + f'/Physics/{side}_finger_tip_joint')
            def rotation(name):
                q = joint.GetAttribute(name).Get()
                return Rotation.from_quat([*q.GetImaginary(), q.GetReal()]).as_matrix()
            self.fingers.append((np.array(joint.GetAttribute('physics:localPos0').Get()),
                                 rotation('physics:localRot0'), rotation('physics:localRot1').T,
                                 np.array(tip.GetAttribute('physics:localPos0').Get()), sign))
        self.closed = self.separation(self.upper)
        self.travel = self.separation(self.lower) - self.closed
        if self.travel <= 0 or not self.lower < self.upper:
            raise ValueError('Unsupported RG2-FT linkage')
        samples = [self.separation(q) for q in np.linspace(self.lower, self.upper, 101)]
        if not all(a > b for a, b in zip(samples, samples[1:])):
            raise ValueError('Nonmonotonic RG2-FT width mapping')
        # Each pivot is a constant plus sin(q)/cos(q); cache its exact analytic
        # form instead of constructing SciPy rotations in every control tick.
        zero, pi = self.separation(0.), self.separation(math.pi)
        self.offset = (zero + pi)/2
        self.cosine = (zero - pi)/2
        self.sine = self.separation(math.pi/2) - self.offset

    def separation(self, q):
        if hasattr(self, 'sine'):
            return self.offset + self.cosine*math.cos(q) + self.sine*math.sin(q)
        points = [o + r0 @ self._rotation.from_rotvec([0, 0, sign*q]).as_matrix() @ r1 @ tip
                  for o, r0, r1, tip, sign in self.fingers]
        return float(points[0][2] - points[1][2])

    def width(self, q):
        return .100 * (self.separation(q) - self.closed) / self.travel

    def angle(self, width):
        if not math.isfinite(width) or not 0 <= width <= .100:
            raise ValueError('Native width must be 0.0000-0.1000 m')
        low, high = self.lower, self.upper
        for _ in range(40):
            mid = (low + high)/2
            if self.width(mid) > width:
                low = mid
            else:
                high = mid
        return (low + high)/2

    def jacobian(self, q):
        # Real distal-pivot travel (m/rad), not the normalized display coordinate.
        return max(.005, abs(-self.cosine*math.sin(q) + self.sine*math.cos(q)))


class _PositionApproach:
    """RG2-FT unloaded angular profile, as in the ROS UnloadedRgMotion model.

    The Isaac CAD joint increases when closing. The hardware angle increases
    when opening. Only the contact-free position reference uses this profile.
    """
    def __init__(self, q):
        self.q, self.rate, self.age = q, 0., 0.
        self.slow = False

    def target(self, q, approach_distance, force):
        self.goal = q
        self.distance = approach_distance
        self.crosses_approach = abs(q - self.q) > approach_distance
        self.slow = self.slow and abs(q - self.q) <= approach_distance + self.rate**2/40.
        self.opening = q < self.q
        self.set_force(force)

    def set_force(self, force):
        self.delay = .052 + .050*math.exp(-force/6.)
        if self.opening:
            self.delay += .020*math.exp(-force/10.)
        self.cruise = .020 + .0305*force
        self.reduction = .65 + .10*min(1., max(0., (10. - force)/5.))

    def advance(self, period):
        count = max(1, math.ceil(period/.001))
        dt = period/count
        for _ in range(count):
            if self.age < self.delay and self.rate == 0.:
                self.age += dt
                continue
            error = self.goal - self.q
            if abs(error) < .0001:
                self.q, self.rate = self.goal, 0.
                break
            if (self.crosses_approach and abs(error) < self.distance + self.rate**2/40.
                    and self.age - self.delay > .04):
                self.slow = True
            speed = (self.cruise*self.reduction if self.slow
                     else self.cruise + .080*math.exp(-(self.age-self.delay)/.5))
            desired = math.copysign(min(speed, math.sqrt(40.*abs(error))), error)
            if desired*self.rate >= 0. and abs(desired) > abs(self.rate):
                rate = self.rate + (desired-self.rate)*(-math.expm1(-dt/.040))
            else:
                limit = (20. if abs(desired) < abs(self.rate) else 14.)*dt
                rate = self.rate + max(-limit, min(limit, desired-self.rate))
            step = .5*(self.rate+rate)*dt
            if step*error > 0. and abs(step) >= abs(error):
                self.q, self.rate = self.goal, 0.
                break
            self.q += step
            self.rate = rate
            self.age += dt
        return self.q


class Control:
    """One driven joint. Contact feedback holds the mean of both pad normals.

    Force target semantics are a simulation convention, not firmware emulation.
    Joint positions and body poses are never assigned by this controller.
    """
    def __init__(self, kinematics):
        self.kin = kinematics
        self.mode = 'idle'
        self.target_q = None
        self.reference_q = None
        self.reference_qd = 0.
        self.target_width = None
        self.force = 5.
        self.force_integral = 0.
        self.stable_s = 0.
        self.grip = False
        self.closing = False
        self.filtered_qd = 0.
        self.outcome = 'Ready; no command'
        self.velocity_target = None
        self.velocity_force = 0.
        self.approach = None

    def _start_approach(self, q, width, goal, force):
        self.approach = _PositionApproach(q)
        self._set_approach_goal(q, width, goal, force)

    def _set_approach_goal(self, q, width, goal, force):
        outside = min(.100, max(0., width + math.copysign(.010, self.kin.width(q)-width)))
        self.approach.target(goal, abs(self.kin.angle(outside)-goal), force)

    def command(self, width, force, q):
        if not math.isfinite(q):
            raise ValueError('Joint position is not finite')
        if not math.isfinite(force) or not .05 <= force <= 40:
            raise ValueError('Force target must be 0.05-40 N')
        target_q = self.kin.angle(width)
        # A target that still lies beyond the object is the same force hold.
        # The next sensor sample checks contact and settling at the new force.
        if (self.mode == 'force' and self.velocity_target is None and self.closing
                and target_q > q + .003):
            self.target_q, self.target_width, self.force = target_q, width, force
            return
        if self.mode in ('moving', 'position') and self.approach is not None and self.velocity_target is None:
            if width == self.target_width:
                self.force = force
                self.approach.set_force(force)
                return
            ahead = self.target_q - q
            previous = self.target_q - self.approach.q
            extension = target_q - self.approach.q
            if (self.mode == 'moving' and (target_q-q)*ahead > 0.
                    and extension*(ahead if abs(previous)<.0001 else previous) > 0.):
                self._set_approach_goal(q, width, target_q, force)
                self.target_q, self.target_width, self.force = target_q, width, force
                self.closing = target_q > q + 1e-4
                return
        self._start_approach(q, width, target_q, force)
        self.target_q = target_q
        self.velocity_target = None
        self.velocity_force = 0.
        self.target_width = width
        self.reference_q = q
        self.reference_qd = 0.
        self.force = force
        self.force_integral = self.stable_s = 0.
        self.closing = self.target_q > q + 1e-4
        self.mode, self.outcome, self.grip = 'moving', 'Moving to target', False

    def velocity(self, joint_velocity, q, *, bounds=None, force=0.):
        """Track a CAD joint rate, optionally holding force after closing contact.

        The 40 N torque ceiling is a simulation limit, not measured RG2-FT motor
        behavior. A ROS bridge supplies the command-stream watchdog.
        """
        if not all(math.isfinite(v) for v in (joint_velocity, q)) or abs(joint_velocity) > math.radians(67.4):
            raise ValueError('Joint velocity must be finite and within +/-67.4 degrees/s')
        if not math.isfinite(force) or (force != 0. and not 3. <= force <= 40.):
            raise ValueError('Velocity force target must be zero or 3-40 N')
        bounds = (self.kin.lower, self.kin.upper) if bounds is None else tuple(bounds)
        if len(bounds) != 2 or not all(math.isfinite(v) for v in bounds) or not (
                self.kin.lower <= bounds[0] < bounds[1] <= self.kin.upper):
            raise ValueError('Velocity bounds must lie within the physical joint limits')
        if joint_velocity == 0.:
            self.stop(q)
            return
        if self.velocity_target is None:
            self.reference_q, self.reference_qd = q, 0.
        self.approach = None
        holding = (self.mode == 'force' and self.velocity_force > 0 and joint_velocity > 0
                   and force > 0 and bounds[1] > q + .003)
        if self.mode == 'force' and not holding:
            self.reference_q, self.reference_qd = q, 0.
        self.velocity_bounds = bounds
        self.velocity_target = joint_velocity
        self.velocity_force = force
        self.target_q = bounds[1] if joint_velocity > 0 else bounds[0]
        self.target_width = self.kin.width(self.target_q)
        self.force, self.closing = force or 40., joint_velocity > 0
        if holding:
            return
        self.force_integral = self.stable_s = 0.
        self.mode, self.outcome, self.grip = 'moving', 'Following angular velocity', False

    def stop(self, q):
        if not math.isfinite(q):
            raise ValueError('Joint position is not finite')
        self.reference_q = self.target_q = q
        self.velocity_target = None
        self.approach = None
        self.velocity_force = 0.
        self.reference_qd = 0.
        self.target_width = self.kin.width(q)
        self.mode, self.outcome, self.grip = 'stopped', 'Stopped; holding current opening', False
        self.force_integral = self.stable_s = 0.

    def step(self, q, qd, normals, dt):
        if not all(math.isfinite(value) for value in (q, qd, dt)) or dt <= 0:
            raise ValueError('Joint feedback and timestep must be finite; timestep must be positive')
        left, right = normals
        if not all(math.isfinite(value) and value >= 0 for value in (left, right)):
            raise ValueError('Pad normal forces must be finite and nonnegative')
        # Status uses a 50 ms velocity filter; torque damping still uses raw qd.
        self.filtered_qd += (1-math.exp(-dt/.05))*(qd-self.filtered_qd)
        if self.mode == 'idle':
            return None
        jac = self.kin.jacobian(q)
        mean = (left + right)/2
        bilateral = min(left, right) > .4
        # Hold only after an external object has stopped closing before the
        # requested position; pad self-contact is excluded by the runtime.
        force_enabled = self.velocity_target is None or self.velocity_force > 0
        if force_enabled and self.closing and bilateral and self.target_q > q + .003 and self.mode != 'stopped':
            self.mode = 'force'
        if self.mode == 'force':
            if not bilateral:
                self.grip = False
                self.stable_s = self.force_integral = 0.
                self.outcome = 'Contact lost; closing to target'
                self.mode = 'moving'
                self.reference_q = q
                self.reference_qd = 0.
                if self.velocity_target is None:
                    self._start_approach(q, self.target_width, self.target_q, self.force)
                return 0.
            error = self.force - mean
            self.force_integral = float(np.clip(self.force_integral + 2*error*dt, -2*self.force, 2*self.force))
            tau = jac*(self.force + .5*error + self.force_integral) - .05*qd
            settled = abs(error) < max(1., .15*self.force) and abs(self.filtered_qd) < .04
            self.stable_s = self.stable_s + dt if settled else 0.
            self.grip = self.stable_s >= .15
            self.outcome = 'Completed with grip detected' if self.grip else 'Establishing grip'
            return float(np.clip(tau, -jac*self.force*.2, min(10., jac*self.force*3.)))
        previous_q = self.reference_q
        if self.velocity_target is not None:
            # Limit reference acceleration and tracking error. A blocked finger
            # must not accumulate a target far beyond its measured position.
            rate = self.reference_qd + float(np.clip(self.velocity_target-self.reference_qd, -4.*dt, 4.*dt))
            # An initial CAD pose may lie outside a narrower command range.
            # Do not move inward merely because an outward velocity was sent.
            low, high = self.velocity_bounds
            self.reference_q = float(np.clip(np.clip(self.reference_q + rate*dt,
                q-.03, q+.03), min(low, q), max(high, q)))
        elif self.mode != 'stopped':
            self.reference_q = self.approach.advance(dt)
        self.reference_qd = (self.reference_q-previous_q)/dt
        tau = 20*(self.reference_q-q) - .2*qd
        if self.mode != 'stopped' and self.velocity_target is None:
            settled = abs(self.kin.width(q)-self.kin.width(self.target_q)) < .0005 and abs(self.filtered_qd) < .02
            self.stable_s = self.stable_s + dt if settled else 0.
            if self.stable_s >= .15:
                self.mode, self.outcome = 'position', 'Completed at target'
        return float(np.clip(tau, -min(10., jac*self.force), min(10., jac*self.force)))
