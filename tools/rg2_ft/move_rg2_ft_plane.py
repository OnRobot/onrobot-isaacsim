"""Move the RG2-FT in the current scene using forces and torques.

With the updated RG2-FT panel: Stop and Apply once, Play, grip the workpiece,
then run this file DURING PLAY. The grip and simulation state are preserved.
Subsequent runs queue more moves. The script controls GRIPPER_PATH below.
Older script copies for this same gripper are retired automatically so they
cannot apply opposing base forces. Timeline Stop clears a prior motion fault.
Without the panel: first run while stopped to prepare the floating base.
0=+Y, 90=+Z, 180=-Y, 270=-Z. sleep() queues a simulation-time pause.
The commands at the bottom start Play automatically. No poses are assigned.
"""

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
from pathlib import Path
import sys
import omni.timeline

from tools.rg2_ft import plane_runtime as motion
motion.configure(globals())
MotionProfile = motion.MotionProfile
direction_degrees = motion.direction_degrees
positive_finite = motion.positive_finite
rotate = motion.rotate
orientation_error = motion.orientation_error
setup_rg2_ft_motion = motion.setup_rg2_ft_motion

_rg2_ft_plane_mover = motion._rg2_ft_plane_mover
_rg2_ft_pending_commands = deque()


def _mover():
    if not _rg2_ft_plane_mover or _rg2_ft_plane_mover.closed:
        raise RuntimeError("Wait for 'RG2-FT Y-Z force mover ready', or rerun the script")
    return _rg2_ft_plane_mover


def move_rg2_ft(direction, distance_m, speed_m_s=0.02, acceleration_m_s2=0.05):
    if not _rg2_ft_setup_task.done():
        angle = direction_degrees(direction)
        profile = MotionProfile(distance_m, speed_m_s, acceleration_m_s2)
        _rg2_ft_pending_commands.append(("move", (angle, distance_m, speed_m_s, acceleration_m_s2)))
        return profile.total_time
    _rg2_ft_setup_task.result()  # Surface setup errors instead of using an old mover.
    return _mover().move(direction, distance_m, speed_m_s, acceleration_m_s2)


def motion_sleep(seconds):
    seconds = positive_finite("seconds", seconds)
    if not _rg2_ft_setup_task.done():
        _rg2_ft_pending_commands.append(("sleep", (seconds,)))
        return seconds
    _rg2_ft_setup_task.result()
    return _mover().sleep(seconds)


def sleep(seconds):
    """Queue a simulation-time pause; does not block Isaac Sim's UI."""
    return motion_sleep(seconds)


def stop_rg2_ft_motion():
    _rg2_ft_pending_commands.clear()
    if _rg2_ft_plane_mover and not _rg2_ft_plane_mover.closed:
        _rg2_ft_plane_mover.stop()


def rg2_ft_motion_status():
    return _mover().status()


def remove_rg2_ft_motion():
    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Stop the timeline before restoring the original fixed mount")
    if _rg2_ft_plane_mover:
        _rg2_ft_plane_mover.close()


def _setup_done(task):
    # A cancelled setup from an earlier run must not consume the new run's queue.
    if task is not _rg2_ft_setup_task:
        return
    if task.cancelled():
        _rg2_ft_pending_commands.clear()
    elif task.exception():
        _rg2_ft_pending_commands.clear()
        print("RG2-FT mover setup failed: " + str(task.exception()))
    else:
        global _rg2_ft_plane_mover
        mover = _rg2_ft_plane_mover = task.result()
        while _rg2_ft_pending_commands:
            method, args = _rg2_ft_pending_commands.popleft()
            getattr(mover, method)(*args)


if globals().get("_rg2_ft_setup_task") and not _rg2_ft_setup_task.done():
    _rg2_ft_setup_task.cancel()
_rg2_ft_setup_task = asyncio.ensure_future(setup_rg2_ft_motion())
_rg2_ft_setup_task.add_done_callback(_setup_done)

# Your queued movements (run after setup completes):
move_rg2_ft(90, distance_m=0.30, speed_m_s=1.0, acceleration_m_s2=.50)
sleep(0.1)
move_rg2_ft(270, distance_m=0.30, speed_m_s=1.0, acceleration_m_s2=.50)
