# RG2-FT asset and controller

The entry point is `assets/onrobot_rg2_ft/simready_usd/onrobot_rg2_ft.usda`.
Keep its entire `simready_usd` directory together. Geometry, materials, rigid
bodies, joints and sensor configuration use relative USD references. The
`Physics` variant selects `physx`, `mujoco`, `physics` or `none`; `physx` is the
default. The model is named `onrobot_rg2_ft` throughout the asset, and examples
use the scene path `/World/rg2_ft`.

The catalog's `Newton=Enabled` selection uses a tree with nine coupled joints.
The drive uses damping and armature to slow large position steps. Newton's
MuJoCo solver does not enforce the speed setting as a hard limit.

For realistic grip timing, use the supplied controller with the scene for
your engine. The Newton controller scene uses the closed linkage. Keep
`Physics=mujoco` and `Newton=Disabled` on the gripper. Select **Newton** as
the simulation engine in the viewport.

The controller and grip/lift scenes were tested on Isaac Sim 6.2.0-rc.14+release.52805.02189a84.gl with
PhysX CPU and Newton/native MuJoCo CPU. A release candidate does not establish
compatibility with final Isaac releases or MuJoCo Warp GPU; those need separate checks.
The default assembly (`RobotSideQC=normal`) weighs approximately 0.954351 kg.
Select `tool_only` to remove the 66.2 g robot-side receiver. The housing and
its four screws stay on the tool. Both selections use the same sensor frames.
See [Detachable Quick Changer](../../README.md#detachable-quick-changer).

## Open a scene and the controller

Open `tools/rg2_ft/scenes/rg2_ft_physx.usda` or
`tools/rg2_ft/scenes/rg2_ft_mujoco.usda`. Both include a free 0.468 kg block,
42 x 35.6 x 112 mm, and select the corresponding physics variant. The scenes
contain no automatic lift or executable startup behaviour.

Use one copy of `onrobot.rg2ft.panel` per Isaac process. If another checkout's
version is already loaded, disable it and restart Isaac before loading this
checkout. In Isaac's Script Editor, set the repository path and run:

```python
import sys
from pathlib import Path

REPOSITORY = Path('/path/to/onrobot-isaac-sim')
sys.path.insert(0, str(REPOSITORY))
from tools.rg2_ft import enable_panel
```

Opening a scene selects its asset variant, not Isaac's active physics engine.
Use the viewport physics menu (labelled PhysX or Newton): select **PhysX** for
`rg2_ft_physx.usda`, or **Newton** for `rg2_ft_mujoco.usda`, while stopped.
The panel shows the active engine even before connecting. A mismatch rejects
Apply and reports which engine the selected asset needs. Do not press Play
after a rejected Apply: that still runs the scene with the wrong engine.

With the timeline stopped,
click Apply in the RG2-FT panel, then Play. The panel controls width and force,
Open, Close and Stop, and displays live fingertip measurements. For the
standalone gripper, Apply prepares a floating base controller to hold the
placed pose. Apply does not start Play or move the fingers.

For a PhysX wrist mount, keep the gripper as a separate articulation rooted
at `Geometry/base_link`. Connect the wrist rigid body to that link with the
enabled fixed joint `Physics/root_joint` and exclude it from the articulation.
Enter the gripper prim path in the panel. The wrist controls the base pose.
Use the panel for the fingers only. Do not start the floating base mover.

Invalid joint or contact feedback pauses the simulation and clears the finger
drive. The panel shows the error, including any failed cleanup. To restart,
press timeline Stop, then Play, wait for live readings and send a new command.
Play alone does not clear the fault. Disconnect pauses the simulation, removes
the velocity target and restores a position hold when valid feedback is available.
If drive cleanup fails, disconnect stops and resets the simulation before
releasing control.

## Grip and lift

First [open the supplied scene and controller](#open-a-scene-and-the-controller).
Grip the workpiece from the panel, initially at 20 N. While Play continues,
run the movement file:

```python
path = REPOSITORY / 'tools/rg2_ft/move_rg2_ft_plane.py'
exec(compile(path.read_text(), str(path), 'exec'))
```

The supplied movement file queues 0.30 m up, a 0.1 s simulation-time pause and
0.30 m down. Watch the workpiece: it should rise with the fingers and return
with them. Movement of the gripper alone does not demonstrate a grip.
Change its distances, speeds, accelerations and force-controller gains to suit
your test. Angles are in the world Y-Z plane: 0 degrees is +Y and 90 degrees
is +Z. The script reuses the panel's base controller during Play. It does not
assign runtime body poses or velocities. `stop_rg2_ft_motion()` cancels base
motion; the panel's Stop holds the finger opening.

Only one base mover may own a gripper. Legacy editor-owned duplicates for the
same scene and prim are retired during setup with the timeline stopped. Live
target changes reuse the existing mover without pausing physics or scanning
for old instances. Stop clears a motion fault and
its queue; old goals are not replayed. The last failure remains available in
`rg2_ft_motion_status()`.

Newton does not apply viewport-gizmo or Property-panel USD edits during Play.
Use Stop, edit, Play for initial placement changes, or the supplied runtime
controls for movement. Newton requires a standalone gripper. Neither engine
supports a single combined arm and gripper articulation in this panel.

## Measurements and limits

The standalone panel's 0-100 mm CAD width is normalized to the joint endpoints.
It is not the measured fingertip gap. The ROS bridge maps the device-reported
opening to the actual CAD fingertip gap, then commands the physical joint angle.
It does not reuse this normalized scale. Force targets range from 0.05 to 40 N. In contact mode, the controller
targets the mean of the two pad normal forces: a balanced 20 N target means
about 20 N per pad. This is a simulation convention, not a firmware emulation.

### Motion approximation and rates

To change the hold force on an object, send the same closing position with a
new force target. The controller checks the new force without restarting the
closing move. An opening command or Stop ends the force hold.

The ROS bridge can add a 3-40 N force target to angular-velocity commands.
Closing then uses the same contact controller as position moves. Repeated
closing commands can change the force target; opening and Stop end the hold.
Zero selects speed-only velocity. The simulation uses mean pad normal force.
The real gripper measures compression with its fingertip F/T sensors.
The simulation does not reproduce firmware pulses.

On both engines, unloaded position moves use the RG2-FT motion profile from
the ROS model. It estimates the startup delay, travel speed and final approach.
The hardware comparison covers 12 to 50 mm moves with force requests from
5 to 30 N. Travel times outside that range are estimates. This comparison
does not establish force accuracy or reproduce endpoint backlash.
PhysX uses the 40 N RG2-FT free-travel curves to set a joint speed ceiling
for the session. This ceiling does not set the commanded speed.

The outer finger controller runs at 120 Hz, physics at 600 Hz and sensors at
150 Hz. Position gains are 20 N m/rad and 0.2 N m s/rad; contact mode uses
force feedback and 0.05 N m s/rad damping. Base translation defaults to
1200 N/m stiffness and 120 N s/m damping. Lower physics rates are not qualified;
a 240 Hz trial was unstable. Scene and controller overrides stay in the USD
session layer and are not saved into the source asset.

### Fingertip force, torque and proximity

`payloads/sensors.usda` stores custom `contact_wrench` and `proximity` Xforms
under each fingertip-centre frame. They are configuration records read by
`tools/rg2_ft/fingertip_sensors.py`; they are not built-in Isaac sensor prims.
The panel starts this adapter. The panel and ROS report loads on the fingers
marked L and R, in `left_ft_sensor_link` and `right_ft_sensor_link`. Both
measurement frames have +X, +Y and +Z along gripper base -Y, +Z and -X.
With the fingers up and the logo facing you, L is on your right (base +X).
Each measurement frame sits at the black band on the finger with the same name.
The drive is on the R finger, at `Physics/right_outer_proximal_finger_joint`.
The readings include contact forces and moments, not
internal gravity or inertial loads. Fingers remain rigid.

Both views of a native sample use the finger markings. `measurement_sensors`
uses the F/T axes. `sensors` uses the local pad axes. The controller still uses the
positive pad normal loads; it does not use a signed wrench component to grip.

Proximity is an ideal ray toward closing, starting 8.5 mm along the centre
frame's +Z at the pad face, with a 100 mm range. If the ray misses the
workpiece, it can hit the opposite pad and read nearly the full opening.
Hover over the reading to see which collider it hit. A miss shows **No return**,
not zero distance. The ray does not model reflectivity, beam width or noise.
The adapter currently uses the parent centre frame and custom origin/direction;
moving the child configuration Xform does not relocate the measurement.

### IMU

The `imu_link` frame matches the physically checked ROS frame: its +X, +Y and +Z
axes point along base +X, -Z and +Y. Its nominal location is about 9 mm below
the backpack's wide, finger-side top, centred across its width and depth.
The body-relative position is `(0.08525, 0.024, 0.00005)` m. This is an
approximate location, not a calibrated measurement.
The controller samples an ideal IMU at this frame at 150 Hz. Read it from
`controller.snapshot()['imu']` while the simulation is live:

| Field | Meaning |
|---|---|
| `orientation_xyzw` | Sensor roll and pitch, with heading set to zero |
| `angular_velocity_rad_s` | Angular velocity in sensor axes, in rad/s |
| `acceleration_m_s2` | Acceleration in sensor axes including gravity, in m/s² |
| `time_s`, `window_s` | Simulation acquisition time and measurement interval |
| `sequence` | Increasing acquisition count; starts again after timeline Stop |

Acceleration is specific force: a stationary sensor reads about 9.81 m/s² in
total, while a freely falling sensor reads about zero. The calculation uses
measured rigid-body velocity and accounts for the sensor's offset from the
centre of mass. Orientation has no heading measurement. The readings include
no noise or bias. These are ideal physics
readings, not a model of the real sensor's accuracy or filtering.

The first reading needs two acquisition times. Pause retains its timestamp and
marks the controller snapshot as not live. Stop clears the reading and its
derivative history. An IMU read error makes the reading unavailable and appears
in `imu_error`; it does not replace healthy finger control with a sensor fault.
For standalone use, `tools/rg2_ft/imu_sensor.py` provides the same sampler without
ROS. Call it after physics setup and once per physics step.

### Native MuJoCo setup

For native MuJoCo, `mujoco_setup.py` transfers authored loop tuning to the
Newton-generated constraints after initialization. This installed bridge also
needs the included actuator-target/gain handling. These helpers are necessary
for the qualified control workflow; the USD's runtime annotations alone do not
execute Python. Do not independently command mimic followers.

## Export and portability

For the geometry/physics asset, copy the complete model directory. For sensors,
the panel and movement examples, copy `tools/rg2_ft` as well and retain the
repository-relative layout. Standard libraries come from the installed Isaac
runtime. Git LFS is required to retrieve binary geometry. No ROS or physical
gripper connection is required.
