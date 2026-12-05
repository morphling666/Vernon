# Editor migration to the world step

Measured 2026-11-11 on the Windows workstation (AMD Ryzen 9 9950X, NVIDIA GeForce RTX 4090; Release,
`windows_build`), after the editor moved to `PhysicsSystem` and the CPU engine (`simulate`, `detectContacts`) was
removed.

## Tests

| Suite | Device | Result |
| --- | --- | --- |
| `PhysicsUnitTests` | CPU, f64 | 134 passed |
| `PhysicsUnitTests` (`Devices/*/Vulkan`, `Devices/*/DirectX`) | GPU, f32 | 92 passed |
| `RoboticsUnitTests` | CPU, f64 | 46 passed |
| `RobotSimulatorTests` | CPU, f64 | 10 passed |

The world-engine cases of `world_physics_test.cpp` and `joint_dynamics_test.cpp` that step a world run through the
System in `physics_system_test.cpp` on every device. The contact-list cases (`detectContacts` manifolds, margins) went
with that API, and the trait and `articulate` cases moved to `physics_traits_test.cpp`. The batch tests compare with
closed forms instead of the CPU engine.

## Body drop

`BodyDropTest.EveryKindOfBodyLandsOnThePlaneAndStaysThere` drops 72 rigid bodies, 100 particles and 5 articulations
(chains and tables) on a plane and steps 6 s at 1 ms on the CPU, on the 1024-body tier.

| Time | ms/step | Rigid energy | Particle energy | Articulation \|v\|^2 |
| --- | --- | --- | --- | --- |
| 0.25 s | 8.9 | 676.4 | 32.2 | 30.1 |
| 1.00 s | 12.1 | 4.43 | 1.83 | 8.28 |
| 2.00 s | 10.0 | 0.210 | 0.0018 | 0.253 |
| 3.00 s | 9.6 | 0.0060 | 0 | 0.572 |
| 4.00 s | 9.5 | 0 | 0 | 1.5e-4 |
| 6.00 s | 9.3 | 0 | 0 | 5e-5 |

- Nothing sinks or bounces. The free bodies' energy reaches zero to five decimals by 3.5 s, and every free body has
  slept its `rest_time` by 6 s.
- The articulations still but do not sleep, since an island holding an articulation never does: their \|v\|^2 decays
  to 5e-5 by 6 s. The test therefore holds articulations to stillness (\|v\|^2 below 1e-3) and free bodies to `Rest`.
- A step costs about 9.4 ms on the CPU once settled, nine times real time at 1 ms. The editor's frame budget
  (`fixed_budget` 8 ms) drops the steps it cannot take, so this scene runs slower than real time on the CPU.
