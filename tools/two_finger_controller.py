"""Conventional simulation control for a symmetric two-finger mechanism.

All distances and speeds use metres and seconds. Positive joint effort opens
both fingers. Defaults describe the 2FG7 geometry. Use Config.for_model for 2FG14; gains need verification on
the selected assembly and workpiece before claiming loaded accuracy.
"""

from dataclasses import dataclass
from enum import Enum
import math
from numbers import Real


def _finite(value: object) -> bool:
    try:
        return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)
    except (OverflowError, TypeError, ValueError):
        return False


def clamp(value: float, low: float, high: float) -> float:
    # Preserve failed arithmetic so the output check can stop the controller.
    if not _finite(value):
        return math.nan
    return min(high, max(low, value))


class Mode(str, Enum):
    IDLE = "idle"
    DELAY = "delay"
    CRUISE = "cruise"
    SLOWDOWN = "slowdown"
    POSITION = "position"
    CONTACT_PROBE = "contact_probe"
    APPLY_FORCE = "apply_force"
    BRAKE_HOLD = "brake_hold"
    POSITION_DONE = "position_done"
    FAULT = "fault"


@dataclass(frozen=True)
class Config:
    """Geometry, control gains and bounds for one simulated mechanism."""

    closed_aperture_m: float = 0.033
    stroke_max_m: float = 0.019
    feedback_limit_tolerance_m: float = 0.000001
    command_delay_s: float = 0.020
    physical_joint_speed_limit_m_s: float = 0.45
    acceleration_m_s2: float = 3.0
    deceleration_m_s2: float = 5.0
    motion_kp_n_s_m: float = 200.0
    motion_ki_n_m: float = 0.0
    max_motion_effort_n: float = 4.0
    position_kp_n_m: float = 10000.0
    position_kd_n_s_m: float = 240.0
    max_position_effort_n: float = 3.0
    # Generalized drive effort acts on both fingers and includes drive losses.
    # It is not the per-jaw force target. Retain the prototype's bounded ceiling;
    # the contact loop uses measured force to settle at the requested 20-140 N.
    max_joint_effort_n: float = 400.0
    slowdown_distance_m: float = 0.005
    position_loop_distance_m: float = 0.00025
    position_tolerance_m: float = 0.000125
    position_dwell_s: float = 0.05
    motion_timeout_s: float = 10.0
    progress_timeout_s: float = 1.0
    progress_distance_m: float = 0.00005
    force_threshold_floor_n: float = 25.0
    contact_detection_force_n: float = 0.05
    stall_velocity_m_s: float = 0.001
    stall_min_distance_m: float = 0.0005
    stall_dwell_s: float = 0.15
    contact_probe_effort_n: float = 100.0
    contact_probe_ramp_n_s: float = 400.0
    contact_probe_timeout_s: float = 1.0
    force_feedback_scale: float = 1.0
    force_filter_tau_s: float = 0.015
    effort_per_contact_n: float = 2.0
    force_kp_effort_per_n: float = 1.0
    force_ki_effort_per_n_s: float = 10.0
    force_rise_damping_effort_s_per_n: float = 0.01
    force_integral_band_n: float = 15.0
    force_tolerance_n: float = 2.5
    force_dwell_s: float = 0.10
    force_timeout_s: float = 2.5
    force_effort_ramp_n_s: float = 600.0
    force_drive_stiffness_n_m: float = 100000.0
    force_drive_damping_n_s_m: float = 2000.0
    contact_deceleration_n_s_m: float = 600.0
    brake_kp_n_m: float = 20000.0
    brake_kd_n_s_m: float = 282.0

    model: str = "2fg7"
    # Lowest allowed physical stroke. closed_aperture_m is the gap here,
    # not necessarily the extrapolated gap at zero stroke.
    stroke_min_m: float = 0.0

    @classmethod
    def for_model(cls, model="2fg7", **overrides):
        """Select the standard outward assembly and its unloaded motion profile.

        Overrides select geometry or simulation gains, not hardware ratings.
        The Isaac adapter checks geometry against the selected canonical asset.
        """
        if model not in ("2fg7", "2fg14"):
            raise ValueError("Choose 2fg7 or 2fg14")
        values = {} if model == "2fg7" else dict(
            closed_aperture_m=.055, stroke_max_m=.025,
            acceleration_m_s2=2., motion_kp_n_s_m=1000.,
            max_motion_effort_n=20., position_kp_n_m=50000.,
            position_kd_n_s_m=1200., max_position_effort_n=15.,
            # Retain the measured slowdown until 0.1 mm aperture error;
            # switching earlier makes short moves finish too quickly.
            position_loop_distance_m=.00005,
            max_joint_effort_n=800., force_threshold_floor_n=40.,
            force_effort_ramp_n_s=1200.)
        values.update(overrides)
        return cls(model=model, **values)

    @property
    def force_limits_n(self):
        return (40., 280.) if self.model == "2fg14" else (20., 140.)

    def validate_force(self, force_n):
        low, high = self.force_limits_n
        if not _finite(force_n) or not low <= force_n <= high:
            raise ValueError(f"Conventional force must be {low:g}-{high:g} N for {self.model.upper()}")

    def __post_init__(self) -> None:
        if self.model not in ("2fg7", "2fg14"):
            raise ValueError("Choose 2fg7 or 2fg14")
        for name, value in vars(self).items():
            if name == "model":
                continue
            if not _finite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        positive = (
            "stroke_max_m", "max_joint_effort_n", "physical_joint_speed_limit_m_s",
            "acceleration_m_s2", "deceleration_m_s2", "force_drive_stiffness_n_m",
            "slowdown_distance_m", "force_timeout_s", "contact_probe_timeout_s",
            "force_feedback_scale", "contact_detection_force_n", "stall_dwell_s",
            "force_dwell_s", "position_dwell_s",
            "motion_timeout_s", "progress_timeout_s", "progress_distance_m",
        )
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if self.position_loop_distance_m > self.slowdown_distance_m:
            raise ValueError("position loop distance must not exceed slowdown distance")
        if self.force_dwell_s > self.force_timeout_s:
            raise ValueError("force dwell must not exceed force timeout")
        if self.stroke_min_m >= self.stroke_max_m:
            raise ValueError("minimum stroke must be smaller than maximum stroke")
        if self.feedback_limit_tolerance_m > (self.stroke_max_m-self.stroke_min_m) * .001:
            raise ValueError("feedback limit tolerance must be at most 0.1% of stroke")
        if self.model == "2fg14" and (self.stroke_max_m != .025 or self.stroke_min_m != 0.):
            raise ValueError("Use Config.for_model('2fg14') for the 2FG14 mechanism travel")
        open_aperture = self.closed_aperture_m + 2.0 * (self.stroke_max_m-self.stroke_min_m)
        if not _finite(open_aperture) or open_aperture <= self.closed_aperture_m:
            raise ValueError("open aperture must be finite and greater than closed aperture")
        margin = self.max_joint_effort_n / self.force_drive_stiffness_n_m
        if not _finite(margin + self.stroke_max_m):
            raise ValueError("force drive limits must be finite")

    def aperture_to_stroke(self, aperture_m: float) -> float:
        """Convert a bounded external aperture to one finger's stroke."""
        if (not _finite(aperture_m) or not self.closed_aperture_m <= aperture_m
                <= self.closed_aperture_m + 2.0 * (self.stroke_max_m-self.stroke_min_m)):
            raise ValueError("aperture is outside configured limits")
        return clamp(self.stroke_min_m + (aperture_m-self.closed_aperture_m)/2.0,
                     self.stroke_min_m, self.stroke_max_m)

    def stroke_to_aperture(self, stroke_m: float) -> float:
        """Convert a physical finger stroke to external aperture."""
        self.validate_stroke(stroke_m)
        return self.closed_aperture_m + 2.0 * (stroke_m-self.stroke_min_m)

    def validate_stroke(self, stroke_m: float) -> None:
        # PhysX constraints permit tiny numerical overshoot. Keep the actual
        # measurement while rejecting larger errors. Command limits stay exact.
        if (not _finite(stroke_m) or not self.stroke_min_m-self.feedback_limit_tolerance_m <= stroke_m
                <= self.stroke_max_m + self.feedback_limit_tolerance_m):
            raise ValueError("stroke is outside configured limits")

    def joint_speed_limit_m_s(self, aperture_speed_m_s: float) -> float:
        """Return half the resolved aperture cap, within the physical joint cap."""
        if not _finite(aperture_speed_m_s) or aperture_speed_m_s <= 0:
            raise ValueError("aperture speed must be finite and positive")
        return min(aperture_speed_m_s / 2.0, self.physical_joint_speed_limit_m_s)

    def force_drive_target_m(self, stroke_m: float, requested_effort_n: float) -> float:
        """Convert effort to a bounded virtual target beyond physical stroke limits.

        The adapter must also enforce physical joint limits and maximum effort.
        The virtual margin preserves drive authority near either stroke limit.
        """
        self.validate_stroke(stroke_m)
        if not _finite(requested_effort_n):
            raise ValueError("requested effort must be finite")
        effort = clamp(requested_effort_n, -self.max_joint_effort_n, self.max_joint_effort_n)
        margin = self.max_joint_effort_n / self.force_drive_stiffness_n_m
        return clamp(stroke_m + effort / self.force_drive_stiffness_n_m,
                     self.stroke_min_m-margin, self.stroke_max_m + margin)


@dataclass(frozen=True)
class Observation:
    """Current stroke, velocity and normal-force magnitude on one jaw.

    The adapter must verify sample freshness before setting contact_valid.
    Both contact flags must be bools. A numeric force without contact_detected
    is ignored; it cannot establish contact or complete force settling.
    If the adapter supplies an opposing pad measurement, both pads must settle.
    """

    stroke_m: float
    velocity_m_s: float
    contact_force_n: float
    contact_valid: bool = True
    contact_detected: bool = False
    opposing_contact_force_n: float | None = None


@dataclass(frozen=True)
class Output:
    """Bounded effort and controller state, using SI units.

    In FAULT, effort and force estimate are zero. If stroke was invalid,
    aperture is the last valid aperture, or the closed aperture at startup.
    It is not a new position measurement in that case.
    """

    effort_n: float
    mode: Mode
    aperture_m: float
    force_estimate_n: float
    switch_threshold_n: float
    reason: str = ""
    velocity_target_m_s: float | None = None
    position_target_m: float | None = None


class ConventionalController:
    """Move to an aperture or acquire closing contact, then hold.

    A new command replaces pending motion. Opening releases contact and never
    acquires force. Faults remain latched until an explicit valid reset.
    BRAKE_HOLD effort models a position lock; an implicit-drive adapter should
    retain its last force-drive preload when entering this mode.
    """

    def __init__(self, config: Config = Config()) -> None:
        if not isinstance(config, Config):
            raise TypeError("config must be Config")
        self.cfg = config
        self.mode = Mode.IDLE
        self.reason = ""
        self._last_stroke_m = config.stroke_min_m
        self._clear_command()

    def _clear_command(self) -> None:
        self.target_m = self._last_stroke_m
        self.start_m = self._last_stroke_m
        self.brake_position_m = self._last_stroke_m
        self.target_force_n = self.aperture_speed_m_s = self.direction = 0.0
        self.elapsed_s = self.phase_s = self.dwell_s = self.stall_s = 0.0
        self.velocity_setpoint_m_s = self.motion_integral = self.force_integral = 0.0
        self.filtered_force_n = self.previous_filtered_force_n = self.force_effort_n = 0.0
        self.approach_speed_m_s = 0.0
        self.contact_armed = False
        self._contact_lost = False
        self._progress_position_m = self._last_stroke_m
        self._progress_time_s = 0.0

    def command(self, aperture_m: float, speed_m_s: float, force_n: float,
                current_stroke_m: float) -> None:
        """Replace the command using a resolved positive aperture speed cap.

        Conventional force is 20-140 N for 2FG7 or 40-280 N for 2FG14. Invalid commands raise ValueError and
        leave the existing command unchanged. A fault rejects new commands.
        """
        if self.mode == Mode.FAULT:
            raise RuntimeError("controller fault is latched; reset before commanding")
        target = self.cfg.aperture_to_stroke(aperture_m)
        self.cfg.validate_stroke(current_stroke_m)
        self.cfg.joint_speed_limit_m_s(speed_m_s)
        self.cfg.validate_force(force_n)
        self._last_stroke_m = current_stroke_m
        self._clear_command()
        self.target_m = target
        self.target_force_n = force_n
        self.aperture_speed_m_s = speed_m_s
        delta = target - current_stroke_m
        self.direction = (0.0 if math.isclose(target, current_stroke_m, rel_tol=0.0, abs_tol=1e-12)
                          else (1.0 if delta > 0 else -1.0))
        self.contact_armed = self.direction < 0
        self.mode = Mode.DELAY if self.direction else Mode.POSITION_DONE
        self.reason = ""

    def stop(self) -> None:
        """Cancel motion and pending force. A latched fault remains latched."""
        self._clear_command()
        if self.mode != Mode.FAULT:
            self.mode, self.reason = Mode.IDLE, "stopped"

    def reset(self, current_stroke_m: float) -> None:
        """Clear a fault at a valid stroke and return to idle without replay."""
        self.cfg.validate_stroke(current_stroke_m)
        self._last_stroke_m = current_stroke_m
        self._clear_command()
        self.mode, self.reason = Mode.IDLE, "reset"

    def _fault(self, reason: str) -> None:
        if self.mode != Mode.FAULT:
            self._clear_command()
            self.mode, self.reason = Mode.FAULT, reason

    def _output(self, effort_n: float, threshold_n: float = 0.0) -> Output:
        if not all(_finite(v) for v in (effort_n, threshold_n, self.filtered_force_n)):
            self._fault("nonfinite control calculation")
        if self.mode == Mode.FAULT:
            effort_n = threshold_n = 0.0
        return Output(clamp(effort_n, -self.cfg.max_joint_effort_n, self.cfg.max_joint_effort_n),
                      self.mode, self.cfg.stroke_to_aperture(self._last_stroke_m),
                      self.filtered_force_n, threshold_n, self.reason,
                      self.direction*self.velocity_setpoint_m_s
                      if self.mode in (Mode.CRUISE, Mode.SLOWDOWN) else None,
                      self.start_m if self.mode == Mode.DELAY else
                      self.target_m if self.mode in (Mode.POSITION, Mode.POSITION_DONE) else None)

    def _position_effort(self, obs: Observation) -> float:
        c = self.cfg
        return clamp(c.position_kp_n_m * (self.target_m - obs.stroke_m)
                     - c.position_kd_n_s_m * obs.velocity_m_s,
                     -c.max_position_effort_n, c.max_position_effort_n)

    def update(self, dt_s: float, obs: Observation) -> Output:
        """Advance once with a fresh sample and a step greater than zero, at most 0.1 s."""
        if self.mode == Mode.FAULT:
            return self._output(0.0)
        if (not isinstance(obs, Observation) or not _finite(dt_s)
                or not 0.0 < dt_s <= 0.1
                or not all(_finite(v) for v in
                           (obs.stroke_m, obs.velocity_m_s, obs.contact_force_n))):
            self._fault("invalid physics sample")
            return self._output(0.0)
        if (type(obs.contact_valid) is not bool or type(obs.contact_detected) is not bool
                or not obs.contact_valid or obs.contact_force_n < 0
                or (obs.opposing_contact_force_n is not None and
                    (not _finite(obs.opposing_contact_force_n) or obs.opposing_contact_force_n < 0))):
            self._fault("contact sample invalid or unavailable")
            return self._output(0.0)
        try:
            self.cfg.validate_stroke(obs.stroke_m)
        except ValueError:
            self._fault("stroke outside configured limits")
            return self._output(0.0)
        previous_stroke = self._last_stroke_m
        self._last_stroke_m = obs.stroke_m
        if self.mode == Mode.IDLE:
            return self._output(0.0)

        c = self.cfg
        contact = obs.contact_detected and obs.contact_force_n >= c.contact_detection_force_n
        raw_force_n = obs.contact_force_n * c.force_feedback_scale if contact else 0.0
        if not _finite(raw_force_n):
            self._fault("nonfinite scaled force")
            return self._output(0.0)
        if not contact:
            self.filtered_force_n = self.previous_filtered_force_n = 0.0
        alpha = 1.0 if c.force_filter_tau_s == 0 else dt_s / (c.force_filter_tau_s + dt_s)
        self.filtered_force_n += alpha * (raw_force_n - self.filtered_force_n)
        force_rise_n_s = clamp((self.filtered_force_n - self.previous_filtered_force_n) / dt_s,
                               0.0, 1000.0)
        self.previous_filtered_force_n = self.filtered_force_n
        if self.mode == Mode.POSITION_DONE:
            return self._output(self._position_effort(obs))

        self.elapsed_s += dt_s
        self.phase_s += dt_s
        travel_modes = (Mode.DELAY, Mode.CRUISE, Mode.SLOWDOWN, Mode.POSITION,
                        Mode.CONTACT_PROBE)
        distance = abs(self.target_m - obs.stroke_m)
        if self.mode in travel_modes:
            progress = abs(self.target_m-self._progress_position_m)-distance
            if progress >= c.progress_distance_m or distance <= c.position_tolerance_m:
                self._progress_position_m, self._progress_time_s = obs.stroke_m, self.elapsed_s
            elif (self.mode != Mode.CONTACT_PROBE and
                  self.elapsed_s-self._progress_time_s >= c.progress_timeout_s):
                self._fault("motion made no progress before timeout")
                return self._output(0.0)
            if self.elapsed_s >= c.motion_timeout_s:
                self._fault("position target not reached before timeout")
                return self._output(0.0)
        if self.mode == Mode.DELAY:
            if self.elapsed_s < c.command_delay_s:
                return self._output(0.0)
            self.mode, self.phase_s = Mode.CRUISE, 0.0

        distance = abs(self.target_m - obs.stroke_m)
        reached = self.direction * (self.target_m - obs.stroke_m) <= 0.0
        base_threshold = max(0.25 * self.target_force_n, c.force_threshold_floor_n)
        threshold = max(abs(obs.velocity_m_s) / 0.33 * base_threshold,
                        c.force_threshold_floor_n)
        travel_modes = (Mode.CRUISE, Mode.SLOWDOWN, Mode.POSITION, Mode.CONTACT_PROBE)
        # Arrival takes priority over acquiring new contact beyond the target.
        if self.mode in travel_modes and reached:
            self.mode, self.phase_s, self.stall_s = Mode.POSITION, 0.0, 0.0
            self.contact_armed = False
        if self.mode in travel_modes and self.contact_armed and contact:
            self.mode, self.phase_s, self.dwell_s = Mode.APPLY_FORCE, 0.0, 0.0
            self.force_integral = self.force_effort_n = 0.0
            self._contact_lost = False
            self.reason = "fingertip contact detected"
            return self._output(0.0, threshold)

        if self.mode == Mode.CONTACT_PROBE:
            if self.direction * (obs.stroke_m - previous_stroke) > 1e-9:
                self.mode, self.phase_s, self.stall_s = Mode.CRUISE, 0.0, 0.0
                self.reason = "travel resumed"
            elif self.phase_s >= c.contact_probe_timeout_s:
                self._fault("stalled without fingertip contact")
                return self._output(0.0)
            else:
                effort = min(c.contact_probe_effort_n, 1.5 * self.target_force_n,
                             c.contact_probe_ramp_n_s * self.phase_s)
                return self._output(self.direction * effort, threshold)

        if self.mode == Mode.CRUISE and distance < c.slowdown_distance_m:
            self.mode, self.phase_s = Mode.SLOWDOWN, 0.0
        if self.mode == Mode.SLOWDOWN and distance < c.position_loop_distance_m:
            self.mode, self.phase_s = Mode.POSITION, 0.0
        if self.mode in (Mode.CRUISE, Mode.SLOWDOWN):
            speed_limit = c.joint_speed_limit_m_s(self.aperture_speed_m_s)
            # Measured unloaded profiles use full-aperture speeds; the drive
            # coordinate is one jaw, so the caps below are divided by two.
            if c.model == "2fg14":
                speed_limit *= 1.-.10*clamp((.035-self.aperture_speed_m_s)/.020, 0., 1.)
                if self.elapsed_s < .100:
                    speed_limit = min(speed_limit, .035)
                    if distance < .005 and self.approach_speed_m_s == 0.:
                        self.approach_speed_m_s = .0325
                if self.approach_speed_m_s:
                    speed_limit = min(speed_limit, self.approach_speed_m_s)
                # Interpolate the measured approach rate over 7-10 mm of
                # aperture travel. Longer moves retain their existing response.
                travel = abs(self.target_m-self.start_m)
                approach_rate = clamp(4000.*travel, 14., 20.)
                speed_limit = min(speed_limit, approach_rate*distance)
            else:
                travel = abs(self.target_m - self.start_m)
                progress = clamp(abs(obs.stroke_m-self.start_m) / max(.00005, travel), 0., 1.)
                taper = clamp((.10-self.aperture_speed_m_s)*5., 0., .30)
                speed_limit *= 1.-taper*progress
                if self.elapsed_s < .100:
                    speed_limit = min(speed_limit, .0725)
                if travel < .0055 and distance > .0025:
                    short_cap = max(.04, .05+(2.*travel-.007)*10.)
                    short_cap += clamp((self.aperture_speed_m_s-.25)*1.3, 0., .095)
                    speed_limit = min(speed_limit, short_cap/2.)
                speed_limit = min(speed_limit, 45.*distance)
            speed_limit = min(speed_limit, math.sqrt(2.0 * c.deceleration_m_s2 * distance))
            self.velocity_setpoint_m_s = min(speed_limit,
                self.velocity_setpoint_m_s + c.acceleration_m_s2 * dt_s)
            error_v = self.direction * self.velocity_setpoint_m_s - obs.velocity_m_s
            self.motion_integral = clamp(self.motion_integral + error_v * dt_s, -0.1, 0.1)
            effort = clamp(c.motion_kp_n_s_m * error_v + c.motion_ki_n_m * self.motion_integral,
                           -c.max_motion_effort_n, c.max_motion_effort_n)
            if self._stalled_closing(dt_s, obs, distance, self.velocity_setpoint_m_s >= 0.01):
                return self._start_contact_probe(threshold)
            return self._output(effort, threshold)
        if self.mode == Mode.POSITION:
            if distance <= c.position_tolerance_m and abs(obs.velocity_m_s) < 0.002:
                self.dwell_s += dt_s
                if self.dwell_s >= c.position_dwell_s:
                    self.mode, self.reason = Mode.POSITION_DONE, "position reached without force contact"
                    return self._output(0.0, threshold)
            else:
                self.dwell_s = 0.0
            effort = self._position_effort(obs)
            if self.contact_armed and self._stalled_closing(dt_s, obs, distance, abs(effort) >= 0.02):
                return self._start_contact_probe(threshold)
            return self._output(effort, threshold)
        if self.mode == Mode.APPLY_FORCE:
            self._contact_lost |= not contact
            if self._contact_lost and reached:
                self._fault("contact lost during force acquisition; requested target reached or crossed")
                return self._output(0.0)
            error_n = self.target_force_n - self.filtered_force_n
            settled = (contact and abs(error_n) <= c.force_tolerance_n
                       and abs(raw_force_n - self.target_force_n) <= c.force_tolerance_n
                       and (obs.opposing_contact_force_n is None or
                            abs(obs.opposing_contact_force_n-self.target_force_n) <= c.force_tolerance_n)
                       and abs(obs.velocity_m_s) <= 0.002)
            if settled:
                self.dwell_s += dt_s
            else:
                self.dwell_s = 0.0
            # Allow only floating-point accumulation error, not another step.
            at_deadline = math.isclose(self.phase_s, c.force_timeout_s,
                                       rel_tol=0.0,
                                       abs_tol=min(1e-12, c.force_timeout_s * 1e-12))
            dwell_complete = settled and (
                self.dwell_s >= c.force_dwell_s or
                math.isclose(self.dwell_s, c.force_dwell_s, rel_tol=0.0,
                             abs_tol=min(1e-12, c.force_dwell_s * 1e-12)))
            # Deadline and continuous settling apply at every speed.
            if self.phase_s > c.force_timeout_s and not at_deadline:
                self._fault("force target not reached before timeout")
                return self._output(0.0)
            if dwell_complete:
                self.mode, self.brake_position_m = Mode.BRAKE_HOLD, obs.stroke_m
                self.reason = "force reached; simulated brake engaged"
                return self._output(0.0, threshold)
            if self.phase_s >= c.force_timeout_s or at_deadline:
                self._fault("force target not reached before timeout")
                return self._output(0.0)
            if abs(obs.velocity_m_s) >= 0.100:
                return self._output(-c.contact_deceleration_n_s_m * obs.velocity_m_s, threshold)
            if abs(error_n) <= c.force_integral_band_n:
                self.force_integral = clamp(self.force_integral + error_n * dt_s,
                                            -c.max_joint_effort_n, c.max_joint_effort_n)
            magnitude = (c.effort_per_contact_n * self.target_force_n
                         + c.force_kp_effort_per_n * error_n
                         + c.force_ki_effort_per_n_s * self.force_integral
                         - c.force_rise_damping_effort_s_per_n * force_rise_n_s)
            desired_effort = clamp(magnitude, 0.0, c.max_joint_effort_n)
            self.force_effort_n = min(desired_effort,
                                     self.force_effort_n + c.force_effort_ramp_n_s * dt_s)
            return self._output(self.direction * self.force_effort_n, threshold)
        if self.mode == Mode.BRAKE_HOLD:
            effort = (c.brake_kp_n_m * (self.brake_position_m - obs.stroke_m)
                      - c.brake_kd_n_s_m * obs.velocity_m_s)
            return self._output(effort, threshold)
        self._fault("unexpected controller mode")
        return self._output(0.0)

    def _stalled_closing(self, dt_s: float, obs: Observation,
                         distance_m: float, motion_requested: bool) -> bool:
        c = self.cfg
        if (self.direction < 0 and motion_requested and distance_m >= c.stall_min_distance_m
                and abs(obs.velocity_m_s) <= c.stall_velocity_m_s
                and self.elapsed_s >= c.command_delay_s + c.stall_dwell_s):
            self.stall_s += dt_s
        else:
            self.stall_s = 0.0
        return self.stall_s >= c.stall_dwell_s

    def _start_contact_probe(self, threshold_n: float) -> Output:
        self.mode, self.phase_s, self.stall_s = Mode.CONTACT_PROBE, 0.0, 0.0
        self.reason = "closing stroke stalled; probing for fingertip contact"
        return self._output(0.0, threshold_n)
