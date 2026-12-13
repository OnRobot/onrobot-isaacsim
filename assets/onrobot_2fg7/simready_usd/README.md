# OnRobot 2FG7 USD asset

Load **`onrobot_2fg7.usda`** as the canonical entry point. It exposes the shared
asset and its `Physics` variants. The file organization follows Isaac Sim's
USD Asset Structure 3.0.

| File | Responsibility |
| --- | --- |
| `onrobot_2fg7.usda` | Main asset interface and variant selection |
| `onrobot_2fg7_newton.usda` | Optional preset selecting the Newton/MuJoCo variants |
| `payloads/base.usda` | Link hierarchy and placement of visual/collision references |
| `payloads/instances.usda` | Reusable references, visual material assignments and collider visibility |
| `payloads/geometries.usd` | Original visual mesh data, unchanged |
| `payloads/collision_geometries.usd` | Binary convex fingertip mesh data only |
| `payloads/materials.usda` | Visual materials |
| `payloads/robot.usda` | Robot metadata |
| `payloads/Physics/physics.usda` | Shared rigid bodies, mass/inertia, joints, material coefficients, collision filtering and collider definitions |
| `payloads/Physics/physx.usda` | PhysX APIs, contact offsets and tuning |
| `payloads/Physics/mujoco.usda` | Newton/MuJoCo APIs, actuators, mimic constraints and contact tuning |

Each fingertip has 14 convex pieces at
`Geometry/{left,right}_fingertip_link/Collisions/convex_00` through `convex_13`.
They are invisible guide geometry. Both backends use the same mesh data; the
original fingertip visual mesh has collision disabled. The aluminum assemblies
replace both the silicone visuals and their collision pieces.

Masses use the same measured link values as the ROS description. The total is
1.148 kg, including the Quick Changer once and 28 g for each fingertip.
Do not add the Quick Changer mass again. Existing centers of mass and inertia
tensors are retained. Changing mass alone does not recalibrate inertia.

## Choosing a backend

| Application engine | `Physics` variant | `Newton` variant |
| --- | --- | --- |
| PhysX | `physx` | `Disabled` |
| Newton with native MuJoCo CPU | `mujoco` | `Enabled` |

`onrobot_2fg7_newton.usda` is only a reference wrapper that preselects the second
row. It contains no separate geometry or physics implementation. It is optional
when the consuming scene authors those selections on `onrobot_2fg7.usda`.
Neither entry point switches Isaac Sim's active engine or chooses CPU/GPU.

For conventional PhysX control, use the shipped
[two-finger example](../../../tools/show_two_finger.py). Its usage and limits
are described in the [repository README](../../../README.md).

The Newton preset provides asset configuration only. A Newton grip/lift
controller is not included. Choose the matching engine in your application
before starting simulation; selecting a USD variant does not start the engine.

Retain the entire `payloads/` tree when distributing the asset. The shared
collision pieces preserve the fingertip recesses, but correct geometry alone
does not establish stable gripping or payload performance for every solver.
