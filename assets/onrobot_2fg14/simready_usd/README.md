# OnRobot 2FG14 USD asset

Load `onrobot_2fg14.usda` as the canonical entry point. Geometry and visual
materials are shared by the PhysX and Newton/MuJoCo variants.

| Layer | Responsibility |
| --- | --- |
| `payloads/base.usda` | Link hierarchy and placement of mesh references |
| `payloads/instances.usda` | Mesh instances, material bindings and collision shapes |
| `payloads/geometries.usd` | Shared mesh data |
| `payloads/materials.usda` | Visual materials |
| `payloads/Physics/physics.usda` | Shared mass, inertia, joints, drives and friction coefficients |
| `payloads/Physics/physx.usda` | PhysX settings and friction-combine mode |
| `payloads/Physics/mujoco.usda` | Newton/MuJoCo actuator and constraint settings |

With the normal Quick Changer, the modeled total mass is 1.543504 kg and the
existing centers of mass and inertia tensors are unchanged. The tool-only
selection has a total mass of 1.477304 kg. Its base center of mass and inertia
subtract the provisional robot-side distribution described in the
[mounting guide](https://github.com/OnRobot/onrobot-isaacsim/blob/main/README.md#detachable-quick-changer).

## Choosing a backend

The default asset selects `Physics=physx` and `Newton=Disabled`.
`onrobot_2fg14_newton.usda` references the same asset and selects
`Physics=mujoco` and `Newton=Enabled`. It adds no geometry or controller.
Select Newton and its MuJoCo solver in your application before starting
simulation. A USD variant does not switch the application engine.

For conventional PhysX control, see the [two-finger example](../../../tools/show_two_finger.py)
and its limits in the [repository README](../../../README.md).
Newton loaded-grip control needs separate verification. Keep the complete
`payloads/` directory with either entry point.
