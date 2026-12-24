# Build a mechanic with Py

Start with a player action and the state that must survive a rewind. The links below open C# examples that build and run in the test suite. A game supplies input, scoring, game rules, transport and presentation.

## Try it in Unity

1. In the Studio project choose **Studio > Build Py Demo**. Press Play, click a body above its center, then press **R**. Compare the spin and the replay indicator. Stop Play mode before editing.
2. Duplicate a **Py Body** beneath **Py Demo**. Change its scale and mass. A mass of zero fixes it in place. Play again and compare how the same push moves each object. Rebuild the demo only when you want to regenerate its setup.
3. For an Entities scene, install the [Unity package and Playground sample](UNITY.md#install). Choose **py Playground > Build Scene** and open the generated SubScene. Find the world, character, vehicle and body definitions. Duplicate a shared asset before changing just one instance.
4. On the character asset, enable **Step Handling**, change **Max Step Height** and approach the same obstacle with WASD. Compare grounded movement and a jump with Space. On the vehicle asset, adjust suspension and use the arrow keys on the ramp. On a body asset, compare friction on a slope and restitution on a drop. Reset the starting pose between runs.

If the Game view shows only sky after stopping and restarting, try the [tested Editor reload setting](UNITY.md#repeated-play-sessions).

The Studio demo and the package sample have different authoring workflows. The [baker and system table](UNITY.md#authoring-bootstrap-and-the-playground-sample-py_entities) lists the four asset families. Mechanics beyond those assets require host code. The [offline lab](SHOWCASE.md) lets a designer inspect recorded trajectories without opening an Editor.

## Choose the building blocks

| Player action | Compose these blocks | Executable starting point |
|---|---|---|
| Knock down a stack or bank a shot | Shape, mass, friction, restitution and impulse | [FirstScene and BodyBlocks](../tests/Py.Examples/Start.cs) |
| Slide on ice, grip grass or bounce off a metal band | Material IDs per mesh triangle, heightfield cell or compound child, per-wheel surface grip and material pair overrides | [SurfaceMaterials.AddTerrain](../tests/Py.Examples/Gameplay.cs) and [heightfield and compound tests](../tests/Py.Tests/SurfaceMaterialTests.cs) |
| Pick a nearby target, test sight or check clearance | Filter by layer, ignore the acting body, cast a ray or a shape, collect overlaps and distances | [QueryBlocks](../tests/Py.Examples/Start.cs) and [point distances](../tests/Py.Tests/PointQueryTests.cs) |
| Open a door or power a winch | Limited hinge, motor, distance constraint and rope | [JointBlocks](../tests/Py.Examples/Start.cs) and [Joints.MotorAndRope](../tests/Py.Examples/Gameplay.cs) |
| Carry, swing and drop an item | Bone pose, local grip pose, kinematic following or a breakable weld | [BoneBlocks](../tests/Py.Examples/Start.cs) |
| Grapple, hang a crate or pull a chain | Rigid links for collision, a rope joint for maximum distance or pinned cloth particles for a flexible line | [RopeBlocks](../tests/Py.Examples/Start.cs) and [two-way pin tests](../tests/Py.Tests/ClothCouplingTests.cs) |
| Grab, carry or tow an object | Force-limited spring toward a moving point, with optional torque-limited rotation | [Grab guide](GETTING_STARTED.md#grab-carry-or-tow-a-body) and [grab tests](../tests/Py.Tests/GrabTests.cs) |
| Run, jump, dash, climb or glide | Capsule, grounded controller, player buttons and platformer state | [Platforming](../tests/Py.Examples/Gameplay.cs) and [movement tests](../tests/Py.Character.Tests/PlatformerMovementTests.cs) |
| Jump, dash, float or ghost through a wall from a timeline clip | One-tick velocity set, held acceleration or velocity, and a scoped override that restores when the clip ends | [TimelineBlocks](../tests/Py.Examples/Timeline.cs) and [docs/TIMELINE.md](TIMELINE.md) |
| Ride a moving platform with other players | Kinematic deck, tracked transform, platform-relative control and stateful hits | [PlatformRollback](../tests/Py.Examples/PlatformRollback.cs) |
| Drive, brake and tune grip | Wheel contact, tyre model, suspension, engine, chassis and reactions | [Cars.Drive](../tests/Py.Examples/Netcode.cs) and [driving tests](../tests/Py.Vehicles.Tests/DrivingTests.cs) |
| Float, get blown away or orbit a planet | Water, wind, gravity region and radial impulse | [Volumes](../tests/Py.Examples/Gameplay.cs) and [volume tests](../tests/Py.Tests/VolumeTests.cs) |
| Shoot a fast object | A swept bullet body for a physical impact or a projectile for a scripted hit response | [Shooting](../tests/Py.Examples/Gameplay.cs) and [projectile tests](../tests/Py.Tests/ProjectileTests.cs) |
| Check a hit against an earlier frame | Bounded pose history, fractional tick, filter, owner and target generation | [LagCompensation](../tests/Py.Examples/Netcode.cs) and [respawn tests](../tests/Py.Vehicles.Tests/LagGenerationTests.cs) |
| Break a wall or knock over a character | Fractured boxes, breakable bonds, ragdoll and joint limits | [Destruction and Ragdolls](../tests/Py.Examples/Gameplay.cs) |
| Make a character react physically to hits while animating | Powered ragdoll, per-bone gains, tick-based strength blend and optional force-limited pelvis pull | [Powered ragdoll](../tests/Py.Examples/PoweredRagdoll.cs) |
| Make a checkpoint or a timed hit region | Trigger enter and leave events, collision masks and tick spans | [Triggers](../tests/Py.Examples/Gameplay.cs) and [the combined simulation](../tools/Py.Golden/Soak.cs) |
| Rewind or correct a late command | Fixed tick, input log, snapshot ring, replay and digest comparison | [Loop](../tests/Py.Examples/Loop.cs) and [RewindBlocks](../tests/Py.Examples/Start.cs) |
| Predict, reconcile and render remote drivers | Per-client view, acknowledgements, redundant inputs, interpolation and spawn generations | [PredictedRace](../tests/Py.Examples/Netcode.cs), [adaptive loop](../tests/Py.Vehicles.Tests/Support/NetHarness.cs) and [input lifetime tests](../tests/Py.Vehicles.Tests/InputLifetimeTests.cs) |

## Put two mechanics together

For a shared jumping platform, use one world for all riders. Apply a command per player and tick. Move the deck, step physics, update the tracked transforms and run the controllers in a fixed order. A late jump changes who rides the deck and when the previous contact exits.

[PlatformRollback.Run](../tests/Py.Examples/PlatformRollback.cs) keeps one checkpoint per tick in a ring with one more slot than the input delay. A checkpoint owns the world bytes, packed character contacts and platform transforms, platformer states and the seed that drives the deck. The command log lives outside that ring. When an input arrives late, rewind to the start of its tick, replace that command and replay through the last simulated tick. Delay visible one-shot effects until confirmed or deduplicate them by tick and actor.

Run the cases from the Py repository root.

```sh
dotnet test tests/Py.Examples -c Release --filter 'FullyQualifiedName~PlatformRollback'
dotnet test tests/Py.Vehicles.Tests -c Release --filter 'FullyQualifiedName~InputLifetime|FullyQualifiedName~ProxyPose|FullyQualifiedName~LagGeneration'
```

The platform cases compare all 100 corrected ticks for 1, 4, 8 and 2 riders with 1, 6, 17 and 100 ticks of delay respectively. They use reliable delivery, fixed geometry and a fixed roster. The harness keeps the trace for assertions. Budget production histories for peak contacts, delay and jitter. A character snapshot alone cannot restore a complete match.

### Change decks, ropes or the player roster

Before removing a body, call `PlatformerSystem.ReleaseBodyReferences(ref characters, bodyId, ref bodyAnchors)`. A game using only the character controller can call `CharacterSystem.ReleaseBodyReferences(bodyId)`. Run after finishing the jobs that read those buffers and before reusing the slot. Riders lose their old support, contacts and attachments. A later spawn in the same slot cannot pick them up through an old handle. For a group, pass a byte mask indexed by body ID with nonzero entries for retiring bodies. Clear those entries before the next retirement.

For a changing roster, pair each world snapshot with a [PlatformerSnapshot](../src/Py.Character/PlatformerSnapshot.cs). Save both at the same tick boundary after applying deferred impulses. Check `TrySave` before publishing a slot. Restore the world **first**, then call `TryRestore` using the same character contact capacity. Rebuild `PlatformerEnv` from the restored anchor buffers. If restoration fails, discard the mismatched pair and fetch a complete checkpoint. Keep the shape and material catalogue immutable. The slot and pose checks catch a mismatched world but cannot identify changed contents of external assets. The game still owns the input log, zones, pads and any one-shot effects. Dispose each snapshot when its history expires.

[Retirement tests](../tests/Py.Character.Tests/BodyRetirementTests.cs) cover reused IDs. [Rollback tests](../tests/Py.Character.Tests/PlatformerSnapshotTests.cs) exchange character and deck slots. On one Linux x64 host with 4,096 actors, retiring 16 bodies took 202.42 µs individually and 17.18 µs in one pass. With 32 platforms and one contact per actor the richer checkpoint retained 1,952,512 native bytes and cost 88.15 µs to save and 75.49 µs to restore, compared with 37.80 and 38.52 µs for a fixed roster. Reusing the warmed buffers allocated no additional managed or native memory. Measure your own contact density with `BodyRetirementBench` and `PlatformerSnapshotBench` in `benchmarks/Py.Micro`.

## Choose a host and a budget

- On .NET, reference Py and only the optional controllers you use. No Unity installation is required. Own each unmanaged buffer once. Dispose it after the last reader finishes.
- In Unity, write input components before the [fixed-step controller jobs](UNITY.md#controller-jobs). Characters, vehicles and the world step share a dependency chain. Large groups split across workers. Complete the `PyWorld` dependency before reading its pointer on the main thread.
- For a server, [choose a replication mode](MULTIPLAYER.md#26-clock-and-input-notes) and size prediction history separately from packet buffers. Use [measured costs](PERF.md) for the closest scenario and repeat with your own contact density and input trace.
- Check [known limits](MULTIPLAYER.md#6-known-limits) before promising a mechanic. Examples include cloth self-collision, non-convex sweeps, very long joint chains and shape-specific fracture. The [method audit](AUDIT.md) counts benchmark references, which alone cannot establish behavior or platform support.
