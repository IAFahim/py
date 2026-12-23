# Small blocks py was missing against Unity's samples

Checked on 19 Dec 2026 against Unity's Character Controller samples (Basic, Platformer, OnlineFPS, StressTest), the ECS Network Racing sample and Unity Physics 1.5 (joints, queries, motion helpers). Unity's code was read as a reference only; nothing was copied. Each block below is a small static kernel or struct that combines with the others; none of them is a system.

## Built here

| Block | Unity counterpart | py |
|---|---|---|
| Closest point | `CollisionWorld.CalculateDistance(PointDistanceInput, ...)` | `World.PointDistance(in PointInput, out DistanceHit)` and the generic collector overload. No proxy shape or shape-store mutation. |
| Attach to a bone or socket | parenting a weapon or prop to an animated bone; `PhysicsWorldExtensions.CalculateVelocityToTarget` | `Attach.At(bone, local)`, `Attach.Offset(bone, world)`, `Attach.Velocity(from, to, com, dt)`, `Attach.PointVelocity`, `Attach.Reach`; `World.Follow(body, target, dt)` moves a kinematic body onto a bone pose by velocity so contacts see its motion, `World.VelocityAt(body, point)` |
| Hinge servo | `PhysicsJoint.CreateRotationalMotor` (target angle) | `Joint.Servo(...)`: a hinge with `EnableDrive`, `Drive.TargetPosition` (radians, wrapped), `Stiffness`, `Damping`, `MaxTorque` |
| Grab, carry or tow | Hand, cursor or anchor driven each simulation tick | Create a force-limited `Joint.Grab` at runtime on the simulated `World`. Update the target before scheduling the step. See the [grab guide](GETTING_STARTED.md#grab-carry-or-tow-a-body). |
| Axis locks | `PhysicsJoint.CreateLimitedDOF` | `JointType.Dof`, `Joint.Dof(..., locks)` with `JointLocks` bits (`LinearX/Y/Z`, `AngularX/Y/Z`, `Planar` for 2D games, `All` for a weld) |
| Rope bend stiffness | (none in Unity Physics; needed for whip swords) | `ClothBend` constraints, `Cloth.AddBend(a, b, c, compliance)`, `Cloth.Bend(range, compliance)`; a first-order bend that holds a rope straight, captured in cloth snapshots |
| Orbit camera with obstruction | `OrbitCamera` in the Basic and Platformer samples | `OrbitCamera`, `OrbitSettings`, `OrbitCameras.Turn/Rotation/Obstruct/Smooth/Place/Update` (Py.Character, any `IQueries` backend) |
| Race checkpoints, laps, ranking, respawn | `CheckPoint`, `PlayerProgress`, `Leaderboard`, `VehicleBoundsCheck` in the racing sample | `Gate`, `RaceProgress`, `Race.Crossed/Advance/Score/Finished/Remaining/Rank/Respawn/OutOfBounds` (Py.Vehicles) |
| Press counter that survives prediction | `FixedInputEvent` in OnlineFPS | `InputEvent.Press/Presses/Consume` |

Composed in tests, with no new code: a conveyor belt is a kinematic body given a velocity whose pose is put back each tick; a sword is a kinematic body following a hand bone; a flail is a chain of ball joints hung on that body; a whip sword is a bent cloth rope attached to it.

## Fixed on the way

- A chain of 7 or more ball-jointed links hanging perfectly still blew up, and hinge and slider cantilevers diverged (PLAN item 15). Equality rows of ball, hinge, fixed, prismatic and Dof joints now run at a quarter of the substep rate, like fixed joints since PR 70 and like Box2D v3's default. Limits, cone-twist, drives, motors and distance joints keep their old stiffness.
- A kinematic body that only spins had no angular sweep, so a rotating sword passed through sleeping bodies. `World.Follow` sets the body's angular reach from its shape.

## Already in py before this pass

Character: grounding, step handling, slopes, snapping, collide-and-slide, moving platforms, character-vs-dynamic impulses, the control helpers (ground and air move, jump, slerps, drag), platformer modes (swim, climb, ledge, wall run, dash, rope, glide, roll, gravity zones, jump pads), wind. Vehicles: wheels, suspension, tyres, engine, gearbox, Ackermann, downforce, netcode loop with prediction and interpolation. Netcode: snapshot deltas, quantised relevancy packets, spawn and despawn, clock sync, lag compensation, render interpolation. Physics: every Unity collider, ray, shape cast, distance and AABB queries, ball, distance, rope, hinge with limits and motor, fixed, prismatic with motor and spring, cone-twist ragdoll joints, events, triggers, volumes, explosions, bullets, projectiles, destruction, cloth.

## Still open

- Per-triangle material IDs and material-pair overrides are available through the Py runtime API. The Unity collider inspector assigns one material per body.
- Contact modification (surface velocity, per-contact softness) inside the solver. A kinematic conveyor covers the common case.
- Character friction surfaces and teleporters are one line of game code each (scale the target velocity; `SetPose` plus `PoseInterp` reset) and were left out.
