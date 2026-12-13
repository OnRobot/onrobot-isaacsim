<p align="left">
  <img src="resource/onrobot-logo.png" alt="OnRobot" width="260">
</p>

# OnRobot grippers for Isaac Sim

Open and control 2FG7, 2FG14, RG2, RG6 and RG2-FT in Isaac Sim without
ROS or physical hardware. Use Isaac Sim 6.2 for RG2-FT. The other four
models also have a 6.1 integration. The 3FGs, vacuum tools and HEX examples
are available for evaluation.

For the most realistic gripper motion, use the supplied OnRobot controller
with PhysX. It translates a grip command into motion for the selected model.
Driving the USD joint directly is useful for checking the asset, but does not
reproduce the gripper's control behavior.

| What do you want to do? | Start here |
|---|---|
| View a supported gripper in a complete asset bundle | [Open a gripper](#open-a-gripper). You do not need to clone the repository. |
| Operate one in standalone Isaac Sim | [2FG7 or 2FG14](#two-finger-conventional-controller-example), [RG2 or RG6](#conventional-rg-simulation), or [RG2-FT grip and lift](tools/rg2_ft/README.md#open-a-scene-and-the-controller). |
| Drive it from ROS instead | [ROS integration](#ros-integration). Use a single motion owner. |
| Find out what simulated contact can tell you | [Contact and application settings](#contact-and-application-settings). |

## Git LFS

This repository uses [Git LFS](https://git-lfs.com/) for large binary assets.
Install Git LFS before cloning and pull the LFS content after cloning:

```bash
git lfs install
git clone https://github.com/OnRobot/onrobot-isaacsim.git
cd onrobot-isaacsim
git lfs pull
```

If the repository is already cloned, install Git LFS and fetch the content from
the repository root:

```bash
git lfs install
git lfs pull
```

## Open a gripper

In Isaac Sim, select **File → Open** and choose an entry point:

| Model | Entry point | Driven joint | Coordinate |
|---|---|---|---|
| 2FG7 | `assets/onrobot_2fg7/simready_usd/onrobot_2fg7.usda` | `finger_stroke` | metres |
| 2FG14 | `assets/onrobot_2fg14/simready_usd/onrobot_2fg14.usda` | `finger_stroke` | metres |
| RG2 | `assets/onrobot_rg2/simready_usd/onrobot_rg2.usda` | `finger_joint` | radians |
| RG6 | `assets/onrobot_rg6/simready_usd/onrobot_rg6.usda` | `finger_joint` | radians |
| RG2-FT | `assets/onrobot_rg2_ft/simready_usd/onrobot_rg2_ft.usda` | `right_outer_proximal_finger_joint` | radians |

Keep each `assets/onrobot_<model>/` directory together. Open its
`simready_usd/onrobot_<model>.usda` entry point in Isaac Sim, ROS
applications or other compatible tools. It references the adjacent
`payloads/` layers. Metadata and thumbnails travel with the same model;
no external model download is needed. Your application scene supplies
lighting, cameras and a PhysicsScene.
The selected PhysX variant includes the joint linkage and fingertip contact.
Do not control the mimic joints independently.

To add a gripper to an existing scene, reference its default prim under your
chosen prim path. For example, in Isaac's Script Editor:

```python
import omni.usd

stage = omni.usd.get_context().get_stage()
gripper = stage.DefinePrim('/World/Gripper', 'Xform')
gripper.GetReferences().AddReference(
    '/path/to/onrobot-isaacsim/assets/onrobot_2fg7/simready_usd/onrobot_2fg7.usda')
```

Configure your scene's gravity, timestep and collision objects before playing.
The supplied grippers have a fixed base. Mounting to a moving articulation
requires replacing the fixed-to-world connection with the intended mount;
moving an ancestor transform alone is not a physical robot attachment.

The physical joint coordinate is not the distance between the fingertip
surfaces. Account for the installed finger geometry when converting a task
aperture into a joint target. The ROS integration provides this conversion.

## Detachable Quick Changer

The 2FG7, 2FG14, RG2, RG6 and RG2-FT root prims have a `RobotSideQC` variant. Its default,
`normal`, includes both halves. Select `tool_only` to remove the robot-side half while
retaining the tool-side housing. From this repository, use the checked selector
before starting physics:

```python
from tools.quick_changer import select_robot_side_qc

select_robot_side_qc(gripper, False)
```

The selector checks that geometry and mass properties changed together. It
rejects conflicting scene overrides and restores the previous selection.

`Geometry/base_link/tool_side_qc_mount` marks the mating plane along the
base's +Z axis. It lies at 13.7 mm for 2FG7, 13.6 mm for 2FG14 and RG6, and
13.64 mm for RG2 and RG2-FT. Align that frame with the mount's output. The tool-only model
subtracts the measured 66.2 g robot-side mass and uses a provisional uniform-cylinder distribution for the
removed part to calculate the remaining center of mass and inertia.

Add `--no-robot-side-qc` to `tools/show_two_finger.py` or to `tools/show_rg.py`
with `--model rg2` or `--model rg6`. The choice removes the robot-side visuals,
collisions and mass together. The RG finger and extension assembly layers inherit the same
mounting selection from the canonical asset.

### Dual Quick Changer, HEX and angle brackets

Run these examples from this repository with Isaac Sim 6.2's Python:

```bash
"$ISAAC_HOME/python.sh" tools/show_mounting_assembly.py --mount dual --keep-open
"$ISAAC_HOME/python.sh" tools/show_mounting_assembly.py --mount hex --keep-open
"$ISAAC_HOME/python.sh" tools/show_mounting_assembly.py --mount bracket45
"$ISAAC_HOME/python.sh" tools/show_mounting_assembly.py --mount bracket90
```

The dual example opens both 2FG7s, then closes and opens each in turn. Each
has its own PhysX articulation and controller. The script reads both jaws on
each tool to check that the other gripper stays open. The HEX and bracket examples
run the same motion with one tool. Add `--frames NEW_DIRECTORY` to save
rendered frames and the measured openings. These are unloaded motion demos.

The HEX example uses the HEX-E QC v3 with backplate A. Its socket replaces
the normal robot-side Quick Changer. The 2FG7 keeps its own mating half.
To inspect the sensing frame, select `/Assembly/Mount/Geometry/hex_body/hex_sensing`
in the Stage window. The demo does not simulate force or torque readings.

To use the parts in your own stage, reference the accessory `.usd` files in
`assets/assemblies/mounting/`. Their origins are the robot flange. The Dual
Quick Changer has two sockets: align each tool's mating frame with
`Ports/left` or `Ports/right` and select `RobotSideQC=tool_only`. On a
bracket, align the normal receiver with `Ports/flange`. Both bracket files
use the outward mounting face. The adjacent `.usda` examples show the mount
joints and reference the original 2FG7 asset.

## RG2-FT motion and sensors

RG2-FT includes fingertip contact-wrench and proximity configurations, with
`physx` and `mujoco` variants in one Asset Structure 3.0 family. Its default
prim is `onrobot_rg2_ft`; the supplied scenes reference it at `/World/rg2_ft`.
RG2-FT interface revision 2 names the links and joints after the markings on
both fingers. For scenes from the preview, swap only left and right mechanical
paths. Keep the F/T frame names, axes and topic assignments unchanged.
The runtime tools, controller panel and 0.468 kg workpiece scenes are described
in the [RG2-FT guide](tools/rg2_ft/README.md).

The guide records the tested Isaac builds, physics engines and remaining
limits. For versions listed by NVIDIA, see the [OnRobot catalog entries](https://huggingface.co/datasets/nvidia/simready-central-library/blob/main/submissions/onrobot/simready-grippers).
The sensor configurations require the supplied Python runtime; opening the USD does not start sensors
or a lift. The controller uses 120 Hz control, 600 Hz physics and 150 Hz sensor
sampling. Both engines use unloaded RG2-FT measurements for position moves.
Only the PhysX joint speed limit uses RG2 data. See the
[RG2-FT guide](tools/rg2_ft/README.md) for the tested range.

## Two-finger conventional controller example

This example, tested on Isaac Sim 6.2.0 rc.14 with PhysX, opens a standard
outward-mounted 2FG7 or 2FG14,
grips a 0.712 kg block and releases it. The controller runs at the physics rate.
It uses an estimated unloaded motion profile, then changes to force control
when the simulated fingertip touches the block. ROS and hardware are not needed.

Choose a force within the conventional closing range: 20-140 N for 2FG7 or
40-280 N for 2FG14. `--speed` sets the estimated peak aperture speed in m/s.
The controller limits speed according to the selected force.
For inward-mounted 2FG7 or 2FG14 silicone fingers, select
`--assembly inward_standard_silicone`. That example uses a 20x30x72 mm,
0.200 kg block that fits the smaller opening. Both selections grip by closing;
inward mounting does not mean internal grip.
The inward 2FG14 contact example is verified at 40 N with the normal Quick
Changer. Without its robot-side half, the same test measured about 46 N at
one pad and missed the force tolerance. Higher requests can also produce
unequal forces at the two pads. These cases are not yet qualified.
For 2FG7 aluminum tips, select `outward_standard_aluminum` or
`inward_standard_aluminum`. The example uses the same block dimensions as the
corresponding silicone mounting. This control is experimental: an outward
40 N grip dropped to about 33.5 N after table support was removed. An inward
40 N grip produced about 44.2 N at one tip while still on the table. Neither
mounting passed its force-accuracy check. Aluminum contact force and friction
are not calibrated.

From this repository, run one of these examples:

```bash
export ISAAC_SIM_DIR="$HOME/projects/isaacsim/_build/linux-x86_64/release"
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --force 40 --speed 0.08
# Select 2FG14 instead of the default 2FG7:
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --model 2fg14 --force 160 --speed 0.12
# Select inward-mounted 2FG7 silicone fingers:
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --assembly inward_standard_silicone
# Select inward-mounted 2FG14 silicone fingers:
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --model 2fg14 --assembly inward_standard_silicone
```

To try the same grip and release on Newton, use the stock 2FG7 or 2FG14
with outward-mounted silicone tips. Isaac Sim needs the Newton and Newton tensors extensions.
From this repository, run:

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --model 2fg7 --engine newton --force 40 --cycles 1
"$ISAAC_SIM_DIR/python.sh" tools/show_two_finger.py --model 2fg14 --engine newton --force 80 --cycles 1
```

The demo selects the MuJoCo CPU solver and measures contact at both jaws.
It does not attach the block to the fingers. Omit `--engine newton` to use
PhysX. Use PhysX for the other two-finger configurations.

`--force` sets conventional closing force in N. Use `--cycles` to change the
number of grip/release cycles,
`--headless` to run without a window, and `--output /path/to/new-directory` to
save contact images and a motion CSV. This example creates its own scene with
240 Hz physics. Verify contact force before using other physics rates.

### Use the controller in your own scene

For Newton, the standalone example fixes the gripper to the world. Use the solver settings in
[`two_finger_scene.py`](tools/two_finger_scene.py) before Play. After Play, call
`NewtonTwoFingerController(root, model='2fg7').start()` from `tools.newton_two_finger`, where
`root` is the gripper prim path. Use `model='2fg14'` for 2FG14. Wait for `ready` before sending a command.
To attach it to a moving fixture, connect body 0 of `root/Physics/root_joint`
to the fixture's rigid body. Align the two joint frames before Play and pass
that fixed joint's absolute prim path as `mount_joint_path`. Keep the stock
base as body 1 and leave the joint enabled. Use one articulation root for the
connected fixture and gripper. Move the USD and Newton articulation APIs from
the gripper's fixed joint to the fixture root before Play.

The following configurations and mounting instructions apply to PhysX:

| Model | Tips | Mounting | Aperture range |
|---|---|---|---|
| 2FG7 | Silicone | Outward | 33-71 mm |
| 2FG7 | Silicone | Inward | 0-37 mm |
| 2FG7 | Aluminum | Outward | 35-73 mm |
| 2FG7 | Aluminum | Inward | 1-39 mm |
| 2FG14 | Silicone | Outward | 55-105 mm |
| 2FG14 | Silicone | Inward | 4.98-54.98 mm |

Do not run a second controller or another joint-command publisher on the same
articulation.

The default asset is fixed to the world. For a robot or moving fixture, complete
the external-mount setup below before starting the controller. This setup does
not validate arbitrary robot articulations or other finger assemblies.

**External-mount setup, before starting physics:**

1. Disable the original world anchor, `Physics/root_joint`.
2. Move `ArticulationRootAPI` and `PhysxArticulationAPI` from that anchor to the
   gripper root prim. Preserve the authored `physxArticulation:*` settings there.
3. Connect the external rigid body to `Geometry/base_link` with an enabled fixed
   joint. Set `excludeFromArticulation=true`. The external body must be active
   and enabled.
4. Keep the gripper bodies dynamic. Keep the robot and gripper as separate
   articulations.
5. Use the gripper root prim as the controller's `articulation_path`. Use the
   mount's absolute fixed-joint path as `mount_joint_path`.

The mount can be a dynamic robot link or a kinematic fixture. Use the robot's
controller to move the robot, or kinematic targets to move the fixture. Do not
assign gripper body poses during motion.

**Controller startup, for either mount:**

1. Import `IsaacTwoFingerController` from `tools.isaac_two_finger_controller`.
   Supply the articulation path and a ContactSensor under its left fingertip.
2. Select the model when constructing the controller. The default is standard
   outward 2FG7. Pass `model="2fg14"` for standard outward 2FG14.
   For inward mounting, load `assets/assemblies/2fg7_inward.usda` or
   `assets/assemblies/2fg14_inward.usda` for the selected model and pass
   `assembly="inward_standard_silicone"`. For 2FG7 aluminum tips, load the matching
   [assembly](#finger-assemblies) and pass `assembly="outward_standard_aluminum"`
   or `assembly="inward_standard_aluminum"`. Startup checks that the asset matches
   the selection. Custom finger assemblies are not supported by this controller.
3. Start physics. Once the articulation is ready, call `start()`.
4. Wait for `ready`, then call `command(aperture_m, force_n, speed_m_s)`, `open()`
   or `close_grip()`.

### Stop and cleanup

`stop()` cancels the goal and holds the current position without preserving
grip force. `reset()` clears a
fault only after valid feedback returns; it does not repeat the old goal.
`close()` removes callbacks and restores the previous live drive settings.
Check its returned list of errors and retry cleanup if needed. Pause cancels
the goal. After timeline Stop/reset, create a new controller after Play.

Contact force is the simulated normal-force magnitude at one jaw. It is not the
signed sensor reading of a physical gripper. The CSV's `requested_effort_n`
is a control calculation, not measured joint force. This example does not
establish calibrated friction, gripping force or rated payload performance.
The controller changes live settings and leaves the USD files unchanged.

## Conventional RG simulation

The RG example uses measured unloaded motion timing. Standard rubber fingertips
are the default; X-shaped tips are an experimental option. The force target
selects movement speed and an estimated joint
torque limit. Contact is simulated; the controller does not use measured force
to adjust that limit. It runs at the physics rate and needs no ROS or hardware.

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_rg.py --model rg2 --force 20
# Use --model rg6 for RG6. X-shaped tips point inward and grip by closing.
"$ISAAC_SIM_DIR/python.sh" tools/show_rg.py --model rg2 --fingertip x_shape --force 20
```

For a stock RG2 or RG6 with rubber fingertips, add `--engine newton` to run
the same controller profile on Newton. PhysX remains the default.

The gripper closes on a 0.712 kg block, holds and opens three times.
`--cycles`, `--headless` and `--output /path/to/new-directory` have the same
purpose as in the 2FG example. The default physics rate is 240 Hz.
This demonstrates contact and release, not calibrated gripping force or rated
payload performance.

For an existing scene, select `Physics=physx_parallel_grip` explicitly on the
referenced gripper before starting physics. Set a valid initial opening; raw
joint zero is below rubber contact. For example, start RG2 at 80 mm:

```python
from tools.rg_controller import Config
from tools.rg_scene import set_initial_opening

config = Config(model='rg2')
gripper.GetVariantSet('Physics').SetVariantSelection('physx_parallel_grip')
set_initial_opening(stage, gripper.GetPath(), config, 0.080)
```

This sets a consistent starting pose for the driven joint and all mimic joints.
Create a ContactSensor under
`Geometry/left_finger_tip_link`. Import `IsaacRgController` from
`tools.isaac_rg_controller`, passing the gripper prim path and sensor path.
After `start()` and valid feedback, call `command(aperture_m, force_n)`,
`open()` or `close_grip()`. Aperture is the gap between the rubber pads in metres.
The default configuration is RG2; use `Config(model='rg6')` from
`tools.rg_controller` for RG6.

For X-shaped tips, load the matching [assembly](#finger-assemblies) and obtain
the configuration with `config_for_assembly('rg2', 'x_shape')` from
`tools.rg_configuration` (use `'rg6'` for RG6). Before Play, select
`config.physics_variant`, then call `set_initial_opening()` as above.
Pass this configuration to `IsaacRgController(..., config=config)`.
The available aperture is 0-100.8 mm for RG2 and 0-150.8 mm for RG6. Startup
rejects mismatched geometry or contact settings. Extensions and custom fingers
are not supported by this controller. X-tip contact is not force or payload
qualification, and this option does not change ROS controller support.

RG6 requires a physics rate of at least 120 Hz. The example uses 240 Hz.
The controller reports a fault at lower physics rates; the viewer's frame
rate can be lower. Body mass, inertia and friction remain unchanged.
To change the physics rate, stop the timeline, set the new rate, then create
a new controller after Play.

Stop, reset, Pause and cleanup follow the 2FG controller behavior described
above. During valid closing contact, the controller uses separate solver velocity
bounds for the standard linkage. Unloaded motion keeps its original limits.
Contact loss, a new command, Stop, faults and Pause restore those limits.
The controller restores all live drive settings on cleanup. It does not change
body masses or save USD files. Give each articulation only one command owner.

## 3FG evaluation assets

3FG15 and 3FG25 are available for geometry and unloaded motion evaluation in
Isaac Sim 6.2. Both assets default to silicone fingertips in mounting position 2.
Both use one driven joint, `finger_angle`, in radians;
the other two fingers follow it.

| Model | Entry point | Total mass, including Quick Changer |
|---|---|---|
| 3FG15 | `assets/onrobot_3fg15/simready_usd/onrobot_3fg15.usda` | 1.284 kg |
| 3FG25 | `assets/onrobot_3fg25/simready_usd/onrobot_3fg25.usda` | 1.734 kg |

From this repository, run a visual open/close demonstration with Isaac's Python:

```bash
export ISAAC_SIM_DIR="$HOME/projects/isaacsim/_build/linux-x86_64/release"
"$ISAAC_SIM_DIR/python.sh" tools/show_three_finger.py --model 3fg15
"$ISAAC_SIM_DIR/python.sh" tools/show_three_finger.py --model 3fg25
```

Each demonstration opens, partly closes and fully closes the fingers twice,
using estimated unloaded startup, speed and braking. It then leaves the scene
available for inspection. Use `--motion drive` for direct joint targets when
checking geometry. The unloaded controller runs at the physics rate, independently
of rendering. It models Move only; it does not convert force percent to torque
or claim calibrated gripping force. Close the window to exit.
The 3FG15 stops closing when its angled finger carriers touch.
Its joint limits match the standard ROS description's carrier limit.
For a stock 3FG15 or 3FG25 evaluation Move on Newton, add `--engine newton`.
The demo applies the measured-motion preset only to that scene. It does not
add a force-controlled Grip command. PhysX remains the default.
Use `--output /path/to/new-directory` to save screenshots and measured joint
positions, or `--headless` to run without a window and exit after the cycles.

Select mounting position 1, 2 or 3 with `--finger-position`. Use `--fingertip`
to select a tip:

| Model | Fingertip names |
|---|---|
| 3FG15 | `13_silicone` (default), `165_silicone`, `13_steel`, `10_steel`, `knurled` |
| 3FG25 | `silicone` (default), `steel`, `knurled` |

For example, show the 3FG15 with 10 mm steel tips in mounting position 1:

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_three_finger.py \
  --model 3fg15 --finger-position 1 --fingertip 10_steel
```

In an existing scene, stop simulation and select `FingerPosition` and
`Fingertips` on the referenced gripper prim. For example:

```python
gripper.GetVariantSets().GetVariantSet('FingerPosition').SetVariantSelection('1')
gripper.GetVariantSets().GetVariantSet('Fingertips').SetVariantSelection('10_steel')
```

The selections use the same stock geometry and travel limits as ROS. The nominal
13 mm silicone tip has a 13.5 mm contact diameter in the model. Knurled tips use
the smooth steel mesh as an approximation. Alternate tips retain the standard
finger mass and inertia; accessory-specific dynamics are not calibrated.

### Standalone 3FG Move API

For Newton, select `Physics=mujoco`, `Newton=Enabled` and the stock finger
variants before Play. Call `prepare_newton_move(tool, model)` from
`tools.isaac_three_finger_controller` with the gripper's USD root prim and
either `'3fg15'` or `'3fg25'`.
Start the controller with `engine='newton'` after physics initializes.
The preset sets joint inertia only in this stage's session layer. Starting
without it leaves the bare asset unchanged and the controller reports an error.

Use `IsaacThreeFingerController` with one stock articulation in a running PhysX
scene. Select the model and finger variants before starting physics. Call its
methods from the Kit simulation thread, after physics has initialized:

```python
from tools.isaac_three_finger_controller import IsaacThreeFingerController

controller = IsaacThreeFingerController(
    '/Gripper/Geometry/base_link', model='3fg15', on_sample=print)
controller.start()
# After the next physics update, check controller.ready before commanding.
controller.move(1.0)  # Physical finger_angle in radians, within selected limits.
controller.stop()    # Cancel and hold the fresh measured position.
# On shutdown: errors = controller.close(); retry close if errors is nonempty.
```

`start()` validates the composed model, stock selection, joint bounds and mimic
connections before any drive write. Only one controller may own an articulation.
The physics callback advances `ThreeFingerMotion` and writes targets to the leader;
native gains and effort limits remain unchanged. Another Move while moving,
settling or stopping is rejected without replacing the current goal.

`last_position` and `last_velocity` contain measured radians and radians/second.
`last_sample` and `on_sample` provide `time_s`, `measured_rad`, `velocity_rad_s`,
`target_rad`, `target_velocity_rad_s` and `status`. `obstructed` means the mechanism
has stopped making progress; it does not confirm contact or a grip. Grip and force
control are unavailable.

Stop reaches `stopped` after 0.1 s at no more than 0.02 rad/s. Pause, invalid
feedback, a clock moving backwards or a configuration change cancels the goal
and sets `last_error`. Healthy feedback alone does not clear the error.

To use `reset()`, restore the original configuration and resume physics. It
requires fresh feedback showing standstill for 0.1 s. A successful reset holds
the current pose; send a new Move to continue.

A failed Stop pauses physics and remains pending after Play. Timeline Stop
closes the controller. `close()` removes its callbacks and releases ownership
after a successful hold. If cleanup fails, the cancellation guard stays active
and `close()` returns errors. Check them and retry cleanup.

The unloaded timing is an estimate from measured motion, not a complete firmware
model. These demonstrations do not establish grip force or payload capacity.
The OnRobot ROS integration provides evaluation unloaded Move control for these
assets. Grip and force control are unavailable in that backend. These assets
have not been submitted to the NVIDIA catalog. Only the PhysX variant has been
tested for these two evaluation assets.

## HEX and VGP20 rigid evaluation assets

Reference the entry point under a prim in your scene. Select `Physics=physx`
for one moving rigid body with contact, or `Physics=none` for geometry and
frames. Both assets open without ROS. Your scene supplies gravity, mounting,
cameras and lights.

These evaluation assets have been checked with Isaac Sim 6.2.0 rc.14 and PhysX.
They have not been submitted to the NVIDIA catalog.

| Model | Entry point | Selection |
|---|---|---|
| HEX | `assets/onrobot_hex/simready_usd/onrobot_hex.usda` | `Sensor=E` (default, 0.347 kg) or `H` (0.350 kg) |
| VGP20 | `assets/onrobot_vgp20/simready_usd/onrobot_vgp20.usda` | `Changer=complete` (default) or `tool_only` |

HEX represents the HEX-QC v3 with backplate A and its built-in open socket.
Under `Geometry/hex_body`, `hex_flange` is the robot mounting frame.
`hex_sensing` is at the center of the black band, 21.5 mm from the flange.
`hex_tool` is at the socket lands, 50 mm from the flange. Attach a tool with
its own mating QC half here. Do not add another robot-side QC.

To measure a simulated load, run this fixed-base PhysX example from the
repository root:

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_hex_wrench.py --variant E --mass-kg 0.5 --offset-x-m 0.05
```

In the upright example, gravity acts along negative Z. The 0.5 kg load
applies about -4.905 N on Z. Its 50 mm X offset gives about +0.245 N·m on Y.
Set the offset to zero for a centered load. The example reads the simulated
joint reaction and reports the load **on the sensor**, about `hex_sensing`.
The fixed joint must belong to the same articulation, with HEX as its base.
Loading the rigid USD alone does not produce measurements. The device axes
and signs have not been verified against the model.

VGP20 includes sixteen rigid 40 mm cups. The complete selection includes both
Quick Changer halves. The tool-only selection exposes the tool-side connector.
`Geometry/vgp20_body` carries the mounting frame, four channel frames and
the individual cup mount and contact frames. Both selections use **2.55 kg
as the provisional total displayed mass**. The accessory mass scope needs
confirmation. The center of mass and full CAD inertia estimate follow the
selected geometry. Cup compression, suction and payload retention require
separate models and verification.

## VGC10 evaluation asset

The VGC10 asset contains rigid geometry, cup frames and estimated mass properties
for Isaac Sim 6.2. It has no powered joints. Vacuum, sealing, cup deformation and
holding force are not simulated. This evaluation asset has not been submitted
to the NVIDIA catalog.

Open `assets/onrobot_vgc10/simready_usd/onrobot_vgc10.usda`, or use the viewer:

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --layout four_30_body
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --layout seven_15_adapter
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --layout single_40_extension
```

The default `three_40_adapter` layout has three 40 mm cups. The other layouts
have four 30 mm cups, seven 15 mm cups, or one 40 mm cup on a 50 mm extension.
Stop simulation before changing `CupLayout` on the gripper prim. Each selection
updates the geometry, collision shapes, cup frames and estimated mass together.
`Physics=none` provides geometry alone; `Physics=physx` enables the rigid body.

The portable asset is free to move. Attach its `Geometry/vgc10_body` to your robot
or a support in your scene. The viewer adds a stationary mount for inspection;
that mount does not represent a suction grip. The tool axis points along +Z,
from the Quick Changer toward the cups. Cup `mount` and `contact` frames use the
same direction and record their channel as `onrobot:channel`. The single-cup
layout joins channels A and B; the other stock adapter layouts separate them.

The default mass is provisionally 0.948 kg, assuming the 0.814 kg datasheet value
includes the three-cup assembly and excludes the 0.134 kg Quick Changer. Other
layouts add or remove estimated attachment masses. Mass scope and the robot
mount datum still require confirmation; these are evaluation estimates. The
mount preserves the CAD origin, 2.6 mm above the highest Quick Changer surface.
Check the mating offset before using it for placement. Contact friction is a
provisional 0.5 static and 0.4 dynamic value, without a suction model.

The geometry and configurations match the
[ROS VGC10 description](https://github.com/OnRobot/onrobot-ros2/tree/main/onrobot_vgc10).
Use the layout suited to your application and check its clearances. Cup count
alone does not establish payload capacity.

## VG10 evaluation asset

The VG10 asset has four passive arms and selectable vacuum cups. It provides
rigid geometry, contact and estimated mass properties for Isaac Sim 6.2.
It does not simulate suction, seals or cup deformation, and has not been
submitted to the NVIDIA catalog.

Open `assets/onrobot_vg10/simready_usd/onrobot_vg10.usda`, or run:

```bash
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --model vg10
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --model vg10 --layout arms_180
"$ISAAC_SIM_DIR/python.sh" tools/show_vacuum.py --model vg10 --layout eight_40
```

Stop simulation before selecting `Configuration` on the gripper prim.

| Configuration | Cups | Arm angles (a1, a2, b1, b2) |
|---|---|---|
| `folded` (default) | Sixteen 30 mm | 0, 0, 0, 0 degrees |
| `arms_90` | Sixteen 30 mm | 90, 90, 90, 90 degrees |
| `arms_180` | Sixteen 30 mm | 180, 180, 180, 180 degrees |
| `arms_270` | Sixteen 30 mm | 270, 270, 270, 270 degrees |
| `mixed` | Sixteen 30 mm | 30, 75, 150, 220 degrees |
| `sixteen_15` | Sixteen 15 mm | 0, 0, 0, 0 degrees |
| `eight_40` | Eight 40 mm | 135, 135, 135, 135 degrees |
| `four_30_body` | Four 30 mm on the body | 0, 0, 0, 0 degrees |

Each arm turns 0-270 degrees about its local negative Z axis. Zero is the
folded CAD pose. These are manual settings, with no motor drives. Changing a
configuration updates the geometry, initial joint angles, cup frames and masses
together. `Physics=none` shows geometry alone. `Physics=physx` enables the five
rigid bodies and four passive joints. Check clearances for other combinations.

Attach `Geometry/vg10_body` to the robot or support in your scene. The viewer
adds a stationary mount for inspection and places the articulation root on that
fixed joint. The portable asset keeps its root on the free body. When combining
it with a robot, use the robot assembly's articulation root. Cup mount and contact frames point
along +Z, away from the tool. Channel A serves the +Y hinges and body ports;
channel B serves the -Y side. The
[ROS VG10 description](https://github.com/OnRobot/onrobot-ros2/tree/main/onrobot_vg10)
documents the ports and individual arm-angle settings.

The standard assembly provisionally weighs 1.754 kg, assuming the 1.62 kg tool
mass includes the sixteen cups and excludes the 0.134 kg Quick Changer. Other
layouts change the estimated attachment masses. As with VGC10, the mass scope
and mating datum require confirmation before placement or load calculations.
The mount frame preserves the CAD origin, 2.6 mm above the Quick Changer surface.
The 6 Nm manual holding torque is modeled as joint friction. It is an estimate,
not a measured torque curve. Cup contact uses rigid convex hulls with provisional
friction of 0.5 static and 0.4 dynamic; it does not establish a vacuum seal.

## Finger assemblies

Open an assembly instead of the standard entry point to select different fingers:

| Assembly | Entry point |
|---|---|
| 2FG7 inward silicone | `assets/assemblies/2fg7_inward.usda` |
| 2FG14 inward silicone | `assets/assemblies/2fg14_inward.usda` |
| 2FG7 inward or outward aluminum | `assets/assemblies/2fg7_aluminum_inward.usda`, `2fg7_aluminum_outward.usda` |
| RG2 or RG6 inward X tips | `assets/assemblies/rg2_x_inward.usda`, `rg6_x_inward.usda` |
| RG2 or RG6 with extensions | `assets/assemblies/rg2_50mm_standard_inward.usda`, for example |

The RG extension names use `rg2` or `rg6`, `50mm` or `100mm`, and
`standard` or `x`. All supplied RG extension assemblies use inward mounting.
Keep the `assets` directory together: these small assembly layers reference
the same model packages used by the standard grippers. They change the fingers
and their travel limits without copying or retuning the mechanism.

Mounting and grip direction are separate choices. Use the matching finger
configuration in ROS so the displayed aperture matches the selected geometry.
See the [ROS finger configuration guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md)
for selectors, contact-span limits and custom files. Custom rigid box fingers
can be composed with `tools/compose_tool_configuration.py`; its `--help` lists
the required resolved configuration and standalone resolver executable.
For standard fingers, the composer checks that the selected USD matches the
resolved configuration. If it reports a mismatch, use matching ROS and asset
versions or update the custom finger geometry.
Check contact and loads in your own scene before relying on an accessory setup.
The table uses Isaac articulation API units. When editing USD angular joint
limits or angular-drive targets directly, use degrees instead of radians.

## Verify the files

From this repository, use ordinary Python to check all asset checksums:

```bash
python3 tools/validate_assets.py --manifest-only
```

With Isaac Sim installed, also load each USD with its referenced layers and
check that they work together:

```bash
/path/to/isaac-sim/python.sh tools/validate_assets.py
```

Both checks report `"status": "passed"` on success. The composed-stage check
also lists every included model.
This verifies file integrity, metre units and default prims. It checks the
articulation and driven joint for actuated grippers, or the single rigid body
for the VGC10. It is not a gripping-force or payload certification.

## Contact and application settings

The aluminum housings and metal finger parts use the same gray satin material.
Labels, rubber and colored details keep their own materials. The aluminum uses
`UsdPreviewSurface` to approximate the finish; it does not reproduce a measured
brushed-metal surface or its directional reflections.
The 3FG and vacuum viewers use area lights to make the reflections visible.
Vacuum cups use Isaac's bundled `OmniSurface` material for a white, slightly
translucent appearance, with a USD Preview Surface fallback for other viewers.
This approximates their appearance; it does not model silicone deformation.
Appearance depends on your scene lighting. Editing the visual material does
not change fingertip friction, which uses separate physics-purpose bindings.

The standard pads use static friction **0.6**, dynamic friction **0.5** and
average friction combining. These are plausible rubber/metal assumptions,
not measurements for every workpiece. Object materials, finger geometry,
the difference between target and actual joint position, drive limits and
acceleration all affect whether the gripper holds the object.
Keep requested force, joint drive effort and measured contact force distinct.

Standard modeled totals are **1.148 kg** for 2FG7, **1.543504 kg** for 2FG14,
**0.875575 kg** for RG2 and **1.384 kg** for RG6. These include the Quick Changer.
Do not add another Quick Changer mass when mounting the asset. Optional fingers
and extensions change the total by their own mass.

2FG7, 2FG14 and RG2 use the supplied per-link masses. RG2's displayed total is
rounded. RG6 retains the base-mass correction to nominal product weight plus
the 0.134 kg Quick Changer. The supplied local centers of mass and inertia
tensors are unchanged; changing a link mass does not recalibrate them.

For loaded grasps, configure the **existing scene** before starting physics:
use the TGS solver, a timestep of 1/480 s or finer, and enable external forces
at every TGS iteration. In Isaac's Script Editor, substitute your scene path:

```python
import omni.usd
from pxr import PhysxSchema, UsdPhysics

stage = omni.usd.get_context().get_stage()
scene = UsdPhysics.Scene.Get(stage, '/World/PhysicsScene')
if not scene:
    raise RuntimeError('Use the path of your existing PhysicsScene')
physics = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
physics.CreateSolverTypeAttr().Set('TGS')
physics.CreateTimeStepsPerSecondAttr().Set(480)
physics.CreateEnableExternalForcesEveryIterationAttr().Set(True)
```

This setting helps keep contact stable under load without increasing friction
or grip effort. Set it in your application scene; adding a gripper does not
change the scene's physics settings. Test whether the gripper holds the object
and whether the result changes with the timestep. The supplied showcase runners
configure this setting automatically. When mounting a gripper into a larger
articulation, use these solver settings on the combined articulation root:
at least 64 position iterations, and no more
than four velocity iterations for TGS.

The 2FG position drives include provisional inertia and damping settings to
keep both loaded contact and free motion stable. They change how the joints
respond to forces without increasing the gripper's gravitational mass. These
are simulation settings, not measured motor parameters or a reproduction of
the firmware's motion timing.

The assets have been exercised with a rigid 62 mm cube weighing 0.712 kg in
table pickup, lift, pendulum motion, setdown and release on Isaac Sim 6.1.
That demonstration does not establish force accuracy or the timing of a real
gripper. Test the mass, materials and motion in your application before relying
on the simulation's grasp results.

## ROS integration

`onrobot_gripper_isaac` in the
[OnRobot ROS 2 repository](https://github.com/OnRobot/onrobot-ros2)
installs a matching
copy of these assets with its controllers, bridge and demonstration runners.
It uses the minimum SimReady package versions and interface revisions declared
by the ROS package, and verifies the file checksums. Compatible asset updates
do not require a ROS release; rebuild `onrobot_gripper_isaac` to install them.
No ROS package or build is required for the standalone assets above.

## Asset versions and compatibility

Each catalog model's `com.nvidia.simready.packaging.json` contains a `package_id`
ending in `YYYY.MM.DD_revision`, for example `2026.10.07_01`. This is the asset
package version; the final revision is compared numerically. Changed package
contents receive a new version. The root `asset_manifest.json` records the
same identity, all package file hashes and an `interface_revision` per model.

Interface revision **1** preserves the entry point, default prim, articulation
root, physical joint names, units, axes, limits and linkage used by applications.
Compatible material, contact and drive tuning can keep this revision. Changes
to those paths or kinematics require a new interface revision and an application
update. `asset_structure_version` describes the USD layout convention; NVIDIA
`format_version` describes its metadata format. Neither is an asset release
version. Retest application behavior when updating physics or contact tuning.

## Licenses

The 2FG7, 2FG14, RG2, RG6 and RG2-FT simulation assets in this release
use [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Credit OnRobot A/S, link to the license and indicate any changes when you share
them. Each model includes its notice in `simready_usd/LICENSE.txt`.

The controllers, examples and other software use the [BSD 3-Clause License](LICENSE).
Other models retain their own notices. The four catalog packages at
`2026.10.12_01` remain available under BSD 3-Clause.
