# py plan

Every item from here to production readiness, in order. Anyone can take an item: read [AGENTS.md](AGENTS.md) and studio's `libs/README.md` and `libs/BRIEF.md` first, branch, open a pull request, and keep this file current.

## Built against

| Repo | Commit | Date |
|---|---|---|
| studio | `48f3445` | 2026-12-17 |
| tl | `0601b140` | studio pin |
| sv | `9930787c` | studio pin |
| grid-influence | `51737340` | studio pin |
| sa-motion | `d40b10e0` | studio pin |
| com.sa.unity | `3e1434ee` | studio pin |
| bond | `b1d55073` | studio pin |
| Unity Character Controller (reference) | 1.4.5 | needle-mirror |
| Unity Vehicles (reference) | 0.1.1-exp.1 | needle-mirror |
| Unity Physics (reference) | 1.5.0 | needle-mirror |

Pull studio and the library mains before each item, and update this table when a bridge or a test is checked against newer commits.

## Owners

| Area | Who | Branch prefix |
|---|---|---|
| Core: math, shapes, filters, broadphase, queries, rigid bodies, contacts, snapshots | lead thread | `core/` |
| Characters (`src/Py.Character`) | character thread | `character/` |
| Vehicles (`src/Py.Vehicles`) | vehicle thread | `vehicle/` |
| Bridges and synergy (`docs/SYNERGY.md` here; the bridges in bond) | synergy thread | `synergy/` here, `exp/bond-*` in bond |

## 0. Gates for every pull request

The gate in AGENTS.md (build, tests, netstandard tests) plus its performance rules: pure static kernels, a benchmark for every public method with numbers before and after, zero warm allocation, perf counters and JIT output read for hot paths, SoA and cache-line packing, and SIMD paths that match their scalar paths bit for bit. The lead reviews every pull request against this list before merging.

- [ ] Audit main against these rules: every public method listed with its benchmark, purity and allocation status (`docs/AUDIT.md`).

## 1. Core (done in the first push)

- [x] Math: `V3`, `Q`, `Pose`, `M3`, `Aabb` with Unity.Mathematics layout (float3, quaternion, RigidTransform), deterministic `M.SinCos`, `Atan2`, `Acos`, `Asin`.
- [x] `Buf<T>`: unmanaged growable buffer, netstandard2.1 and net10.0.
- [x] `Filter` and `Material` with Unity Physics semantics (BelongsTo, CollidesWith, GroupIndex; combine policies; collision response).
- [x] Shapes: sphere, capsule, box (bevel), cylinder, convex hull, triangle, quad, mesh with BVH, heightfield, compound with BVH. Mass properties for the primitives.
- [x] Binned-SAH BVH with a depth cap, deterministic.
- [x] GJK distance with witness points, EPA penetration, conservative-advancement shape cast, analytic rays for sphere, capsule, box and triangle.
- [x] World: bodies (static, dynamic, kinematic) with stable ids and a sorted free list, static and dynamic trees, materials, per-body base and effective filter and mode.
- [x] Mode spans: per-body filter and mode overrides active for `[StartTick, EndTick)`, applied by `World.ApplySpans(tick)`, a pure function of the tick.
- [x] Pushes: external forces, impulses and velocity changes queued for the next step (Gi pushing, explosions, game code).
- [x] Queries: `CastRay`, `CastShape`, `Distance`, `OverlapAabb` with generic struct collectors (closest, any, all), filters, an ignored body, and the `NoQuery` mode.

## 2. Core, next

1. [x] **Specialised narrowphase.** `Gjk.Distance` dispatches to closed forms (`Gjk.ClosedForm`) for sphere-sphere, sphere-capsule, capsule-capsule, sphere-triangle, capsule-triangle, sphere-box and capsule-box, with the GJK contract (signed distance, normal from B to A, surface witness points) and either argument order. Penetrating cores use exact SAT axes; a capsule lying in or crossing a triangle plane gets the triangle normal facing the capsule. Narrowphase: capsule-triangle 85 ns (generic GJK 173 ns), sphere-sphere 4.4 ns. A whole capsule-vs-mesh distance query is 6.5 µs over 23.6 triangles in reach (275 ns each): the BVH walk is memory bound, see item 11.
   - Found and fixed in GJK: a stalled step returned the new, worse simplex (distances off by up to 0.3); a flat tetrahedron was taken as containing the origin (false overlaps of separated segments). GJK now also reports a guaranteed lower bound (`Lower`, `Axis`).
   - Shape casts step on that lower bound and stop on a separating axis, so conservative advancement never tunnels or lands inside: over 72,000 fuzzed casts no penetration, no late or missed contact; generic pairs (cylinder, hull) may stop up to 2.5 mm early.
2. [x] **Convex hull builder.** Quickhull with vertex welding, coplanar triangles merged into polygon faces (`HullFace` normal, distance, `FaceIndices` local to the hull's vertices), collinear boundary points dropped, only hull vertices stored (`Data`/`Count` vertices, `Data2`/`Count2` faces). Exact volume, centre of mass and inertia (double-precision covariance, fixed-sweep Jacobi, principal frame in `InertiaFrame`). Flat input gives two opposite faces, collinear input two points.
3. [x] **Heightfield DDA.** Rays and casts walk only the columns and rows the inflated path crosses, front to back, and stop at the current hit. A 2,048-cell ray across a 2,048² heightfield costs about 70 µs, dominated by height-row cache misses: see item 12.
4. [x] **Contact manifolds.** `Contacts.ConvexPair` and `Contacts.Collide` give up to 4 points per manifold (position on B, signed distance, feature id), normal from B to A. Box-box has its own 15-axis SAT with face clipping or a single edge point (about 0.7 µs per pair inside the step including setup, against 5 µs on the generic path). Other convex pairs take the GJK normal, pick the best-aligned support face (box, hull polygon, cylinder cap polygon or side segment, triangle, quad, capsule segment, sphere point), clip Sutherland-Hodgman and reduce to 4 points; polyhedral pairs (box, hull, triangle, quad) refine the axis with face SAT when GJK reports touching, because EPA picked a wrong face on large boxes. Convex against mesh, heightfield and compound walks the shape tree and welds each triangle's normal (snap to the face normal when the point is inside or on an edge or vertex shared with a neighbour), so boxes slide over internal edges. Feature ids come from reference face and incident vertex or clip edge, and key warm starting.
   - Gaps: mesh against mesh and heightfield against mesh are not collided; compound children must be convex; hull SAT has face axes only (edge-edge hull contacts come from GJK); cylinder caps are polygons (`sideCount`).
5. [x] **Rigid bodies.** `World.Step()` runs a fixed order: `ApplySpans(Tick)`, `Pushes` (impulse, force times dt, velocity change, angular impulse and torque; cleared after), damping and `MaxLinearSpeed`, a tight broadphase, swept pair finding (dynamic bodies ascending, static and dynamic trees, each dynamic-dynamic pair once from the lower id, filters, `Modes.NoCollide`, `CollisionResponse` None and trigger), manifolds, solve, integrate, writeback, events, broadphase, `Tick++`. Pair keys are radix sorted and the solve walks pairs in that order, so a 200-body mixed pile gives identical bits over 600 ticks.
   - Solver: soft-step TGS after Box2D v3 rather than plain sequential impulses with Baumgarte or split impulses. Each of `Substeps x SolverIterations` substeps (default 1 x 4) integrates gravity, warm starts, solves with a soft bias (contact 30 Hz capped at a quarter of the substep rate, damping ratio 10, static contacts twice as stiff, push-out at most 3 m/s), integrates positions, then relaxes without bias so no position correction becomes velocity. Separation is tracked linearly from substep deltas; speculative points (distance > 0) only stop the gap from closing. Restitution runs once after the substeps for points that closed faster than 1 m/s. Friction has two tangents clamped to a disc, material combine policies from Unity Physics. Warm starting is keyed by (bodyA, bodyB, subKey A, subKey B, feature) in a flat buffer sorted by pair (`World.WarmContacts`). Tunables in `World.Solver` (`SolverSettings`, 0 means default). Kinematic bodies move by their velocity with infinite mass and push dynamics; kinematic bodies flagged `Character` are left to the character controller.
   - Measured (tests): a box rests 10 s with under 1 mm drift and 1 mrad rotation; a 10-box stack stands 10 s within 2 cm; a sphere dropped with e = 0.5 bounces to 25 % of its height within 5 %; mu = 0.7 holds on 30 degrees, mu = 0.2 slides at g(sin - mu cos) within 5 %; head-on collisions keep linear and angular momentum; a kinematic platform carries and pushes a box; box, capsule, cylinder, hull and a compound table rest on box, mesh and heightfield ground; a warm step allocates 0 bytes.
   - Benchmark (`dotnet run -c Release --project benchmarks/Py.Bench -- solver`, 1 thread, shared 4-core Xeon at 2.1 GHz, boxes dropped in 4 layers onto a ground box, 300 ticks at 60 Hz, mean ms per step while falling (ticks 0-30) and once settled (last 60 ticks)): 1,000 boxes 13.6 falling, 8.1 settled (2,598 manifolds, 7,832 points); 10,000 boxes 70.0 and 98.4 (27,097 manifolds, 80,992 points); 100,000 boxes 803 and 1,087 (273,791 manifolds, 817,284 points). Every box ends between 0.3 and 6 m high with speed under 0.07 m/s. 0 bytes allocated per warm step at every size. At 10k a settled step splits roughly: solve 37 ms, manifolds 18, pair finding 12, prepare 9, two broadphase builds 7 each.
   - Performance pass (`core/perf`, numbers and method in [docs/PERF.md](docs/PERF.md)): the dynamic tree is refit and rebuilt only on add/remove or when its surface area passes 1.2x; contacts are solved as 4-lane SoA `ContactBlock`s per graph colour (64 colours plus a lane-by-lane overflow colour) with a Vector128 path that matches the scalar path bit for bit; islands sleep (`Solver.SleepVelocity`, `Solver.SleepTime`, `World.IsSleeping`, `Wake`, `WakeAll`, `AwakeCount`; negative `SleepVelocity` turns it off). 10,000 boxes settled: 89.7 ms on main, 54.3 ms on one worker, 20.5 ms on 4.
   - Gaps: `SolverIterations` means TGS substeps, not velocity iterations; a span that changes a sleeping body's mode wakes it only at the span's start and end ticks; moving a sleeping body by writing its pose needs `Wake`; tree rebuilds still cost a spike on the tick they happen; no persistent contacts.
6. [x] **Joints.** `World.AddJoint(in Joint)` with `Joint.Ball`, `Joint.Distance` (min and max, rigid when equal), `Joint.Rope` (max only), `Joint.Hinge` (with limits and a motor: `EnableMotor`, `MotorSpeed`, `MaxMotorTorque`) and `Joint.Fixed`; either side may be `Joint.World`. `Enabled`, `BreakImpulse` (0 never breaks, otherwise compared with the impulse of one step) and `Broken`; a `JointDrive` (target rotation, stiffness, damping, max torque) on ball joints. Joints are soft (120 Hz capped at half the substep rate, damping ratio 2) and use exact rotated anchor arms each substep, with world inertia refreshed per substep. Tested: rope pendulum period within 2 %, a 70 kg capsule swinging from a static anchor by its hand (0.5 m off centre) never stretches the rope more than 1 mm, a 6-link ball chain stays connected within 2 cm, hinge limit and motor, fixed joint under gravity, break above the threshold, drive to a target.
   - Gaps: no prismatic joint; no cone or twist limits on ball joints; a rope to a kinematic character works through the kinematic body's velocity but has no character-side hook yet.
7. [x] **Events.** `World.Events` (`Buf<ContactEvent>`, cleared at the start of each step) gets Enter, Stay and Leave (`ContactKind`) per body pair, sorted by (BodyA, BodyB, Kind) with BodyA < BodyB, when either body has `BodyFlags.ReportContacts` (contacts, with deepest point, normal, first collider key and total normal impulse) or `BodyFlags.ReportTriggers` (pairs with a trigger material: no impulse, no response). `World.Touching` keeps the pairs that touched last step.
8. [x] **Snapshots.** `World.SnapshotSize`, `Capture(byte*)`, `Capture(byte*, workers)`, `Restore(byte*)`, `Digest()` and `Digest(workers)`. A snapshot holds a header (magic `0x32535950`, tick, static stamp, gravity, delta, tolerance, iterations, substeps, `Solver`) and `Bodies`, `Motions`, the six force columns, `MassDirty`, `Spans`, `Pushes`, `Joints` (with their warm impulses), `WarmContacts`, `Touching`, `Materials` and the free list, each segment zero-padded to 64 bytes (`World.Layout(SnapshotLayout*)` gives every segment's source, length and offset), so capture is one straight `memcpy` per segment and a range of 64-byte blocks can go to any worker.
   - Digest definition (changed on `core/proof`; bond and anything that stores py digests must use the new values): `Digest()` is `PyHash.Of(snapshot bytes, SnapshotSize)`, computed straight from the live buffers without a copy. `PyHash` reads the bytes as 64-byte blocks of eight little-endian `ulong` lanes. Lane j starts at a fixed prime and, for block b, adds `lo32(k) * hi32(k) + d[j ^ 1]` (mod 2^64) where `d` is the block's lanes and `k = d[j] ^ (secret[j] + b * 0x9E3779B97F4A7C15)`, `secret` being the first eight splitmix64 outputs from seed 0. The last partial block is zero-padded. The result is `h = length * 0x9E3779B185EBCA87`, then `h = fmix64(h ^ lane[j])` for j = 0..7 (murmur3 finalizer). Lanes only add, so blocks split across threads and summed give the same value; the AVX-512, AVX2, SSE2, AdvSimd and scalar paths are bit-identical (tested, `SnapshotTests`). Fixed vectors: 0 bytes `0x574866067B6489E1`; bytes `i*31+7` for i < 1000: `0x5BC8F03B2EAE8262`. It replaces byte-wise FNV-1a 64 (`World.Fnv1a` is gone): old and new digests are not comparable.
   - `Restore` keeps the static tree when the snapshot's static stamp (an XOR over `(id, shape, pose)` of every static body, kept up to date by `AddStatic`, `Remove` and `SetStaticPose`) equals the stamp the tree was built for, copying the static bounds back; otherwise it rebuilds it. It always recomputes bounds for every alive dynamic body, sleeping ones included, and rebuilds the dynamic tree, so queries see the restored world at once. Fixed on the way: restore used to skip sleeping bodies' bounds, so restoring a sleeping pile into another world diverged (test `RestoringASleepingPileIntoAnotherWorldResimulatesBitForBit`). The tree builder now bins with Vector128 min/max and a branchless partition and carries child bounds down instead of rescanning ranges (same trees bit for bit on every path, tested): 4,096 items build in 0.77 ms (was 2.8), 65,536 in 16.2 ms (was 53.8).
   - Fuzzed rewind test (`HookTests.RewindAndResimulateGivesSameDigestsEveryTick`): 100 boxes, spheres and capsules with ball and distance joints, pushes, force columns, mass changes, spans, a removal and two additions, 300 ticks captured every tick; eight restores (into the same world and into another world) from random ticks resimulate with raw-bit equal digests at every tick.
   - Measured (BenchmarkDotNet short job, `benchmarks/Py.Micro`, shared 4-core Xeon 2.1 GHz, a settled 4,096-box pile with joints, about 1.6 to 2.1 MB; main then this branch, two rounds each): capture 131/141 µs then 139/135 µs (memcpy bound, unchanged), restore 2.61/2.80 ms then 0.87/0.88 ms, digest 3.03/2.98 ms then 61/57 µs; with 20,000 static posts and nothing static changed, restore 13.7/14.8 ms then 1.35/1.35 ms; 100 bodies: capture 1.1 µs, restore 22.6 µs then 14.8 µs, digest 53.5 µs then 1.1 µs. 0 B allocated. Per method (`HashBench`, `SnapshotBench`): `PyHash` 0.023 ns per byte on 64 KB in L2 (scalar path 0.110, SSE2 0.054, AVX2 0.029, AVX-512 0.023; `BlocksNeonPerByte` measures the dispatcher on x86 because AdvSimd exists only on ARM); `Layout` 57 ns; `CaptureRange` and `HashRange` over a whole 4,096-body snapshot 139 µs and 60 µs; `RestBounds` 61 µs for 4,096 bodies.
   - Gaps: shapes are treated as immutable assets and are not captured (the header records the shape count only); `Events` are cleared on restore, not captured; single-thread capture misses the 50 µs target at 4,096 bodies (the copy is about 1.6 to 2.1 MB, mostly `WarmContacts`, and a 2.1 MB memcpy alone takes 125 to 158 µs on this machine). `Capture(dst, workers)` meets it when the workers have free cores: on the 2.1 MB pile 50.9 µs on 2 workers, 26.0 µs on 3 and 22.2 µs on 4 (`Py.Bench -- snapshot`, Stopwatch median of 400). When other processes keep every core busy, the pool's barrier waits for a descheduled worker and 4 workers took about 200 µs in one such run. Shrinking `WarmContacts` would need a solver change.
9. [x] **Parallel stepping.** Range APIs (`UpdateBroadphase`, pair finding, character and vehicle updates by index range) so hosts split work across threads or Unity jobs without changing results.
   - `World.Step(workers)` (`World.MaxWorkers` 64) runs bounds, pair finding, narrowphase, contact preparation, gravity, integration, write-back and each contact colour on a reused pool of plain threads; the kernels are public statics (`StepKernels.Pairs`, `Narrow`, `Prepare`, `Gravity`, `Integrate`, `WriteBack`, `Broadphase.DynamicBounds`, `ContactSolver.WarmStartBlocks`, `SolveBlocks`, `WarmStartLanes`, `SolveLanes`) over job structs of native pointers, and `World.UpdateBounds(start, end)` with `UpdateStaticBroadphase` and `FinishBroadphase` split the broadphase for hosts. Any worker count gives the same bits as one (tested); warm steps allocate nothing (tested).
   - Gaps: colouring, the pair-key sort, warm-start storing, sleep islands, events and the tree refit are serial; one world steps on the pool at a time; workers beyond the free cores slow the step down.
10. [x] **Continuous collision** for fast bodies (speculative contacts first, like Unity Physics). Pairs are found with bounds swept by velocity, gravity and angular extent; manifolds keep points out to that margin and the solver lets a speculative gap close by exactly its distance in a substep, so fast boxes and spheres land without tunnelling (tested: a sphere and a box at 150 m/s, 2.5 m per tick, stop at a 10 cm wall). Gap: no time-of-impact sub-stepping, so a thin, fast spinning body can still miss a thin wall.
11. **Cache-friendly BVH.** Random rays against a 1M-triangle mesh take 1.29 µs (774k rays/s on one core of a shared 2.1 GHz Xeon; 1.5M rays/s for a coherent patch), with only 3.9 triangles tested per ray: the time is node cache misses. Next: 4-wide nodes with quantized bounds and leaf-ordered triangle vertices (keep the original triangle index as the sub key). Also a closed-form swept capsule against a triangle for casts (capsule cast vs mesh is 8.6 µs).
12. **Heightfield min/max blocks.** A coarse min/max height grid (for example 8 x 8 cells) so the DDA skips blocks the path clears.


## 3. Characters (character thread)

After `docs/ref/character.md`: properties, update steps in order, grounding, step handling, slopes, ground snapping, collide-and-slide with velocity projection, decollision, moving platforms and parent momentum, character-vs-dynamic impulses, character-vs-character, control helpers. Then the 38 tests listed in that file's section 10, rollback state, and a scale benchmark.

## 4. Vehicles (vehicle thread)

After `docs/ref/vehicle.md`: wheel casts, suspension, tyre friction curves and combined slip, sub-steps, anti-roll bars, slope anchor, engine, gearbox, Ackermann steering, drag and downforce, netcode state. Fix the two Unity bugs the spec names (zero forward speed divides by zero; anti-roll direction). Then the 26 tests in that file.

- [x] `src/Py.Vehicles`: wheel ray and shape casts, spring and damper suspension, sub-steps, 12 longitudinal slices, piecewise friction curve, friction circle, anti-roll bars, static anchor, engine torque curve, automatic and manual gearbox with reverse, Ackermann, drag and downforce, speed and rev limiters. Notes in [docs/vehicles.md](docs/vehicles.md).
- [x] Both Unity bugs fixed: lateral slip clamps the forward speed to the virtual scale, and the anti-roll impulse acts along the contact normal.
- [x] Stepping against `World`: casts with `Filter`, triggers and non-solid materials skipped, ground point velocity from dynamic and kinematic bodies, reactions sent as `World.AddPush` in index order. Range API for threads; parallel and serial runs give the same digest.
- [x] Under `World.Step` (the real TGS solver): a car rests on static ground without drift, drives straight, pushes a free 150 kg crate, and parks on a free 4000 kg platform that rests on the ground; parallel vehicle steps give the same world. Checked by `WorldStepTests`.
- [x] Rollback state is `VehicleBody`, `VehicleState` and `WheelState`; rewind and resimulate gives the same digest.
- [x] The 26 behaviours of the reference, 29 tests in `ReferenceTests`, plus driving, determinism, world, spin, lane, hook and world-solver tests: 79 pass on .NET 10 and on the netstandard2.1 build.
- [x] Every method has a benchmark (`--methods`), and the solver runs four wheels at once on SIMD lanes (x86 SSE/AVX, ARM NEON through `Vector128`; plain four-float structs on netstandard2.1). The lane solver, the scalar solver and both builds give bit-identical results, checked by `LaneTests`.
- [x] Hooks for bridges: per-wheel `Surface` (ground material id) and `Landed`/`Lifted` events on `WheelContact`, grounded state kept in `WheelState` for rollback, `VehicleSpec.Disabled`, and a per-material grip table on `VehicleWorld.Step` (ice at 0.25 stops in 4 times the distance, tested).
- [x] Cylinder wheels: core now clips huge boxes before GJK, so cylinder casts onto the ground slab are exact and `CylinderWheelsSettleLikeRayWheels` passes. A very large single triangle or quad as ground can still lose precision; use a box, heightfield or mesh with smaller triangles under cylinder wheels until core covers it.
- [ ] Unity adapter and a Burst compile check (item 8).

Divergences from Unity Vehicles 0.1.1-exp.1, each covered by a test:

- The slice loop stops each slice's friction at the point where tread and ground speed match, and the drive clamp uses the wheel and body as one coupled pair. Unity's explicit slices chatter at low sub-step counts, and its post-slice clamp throws the drive away, so a car under throttle crawled at 1 to 2 sub-steps. Drive is now the same within 3% from 1 to 48 sub-steps, so the car preset uses 2.
- The 12 slices are solved in closed form instead of looped in three cases: slip on the straight first part of the friction curve (a geometric series), a stiff wheel whose first slice already stops the slip, and slip past the tail of the curve (an arithmetic series). Each form is checked at the first and the last slice, so a wheel that would leave its region falls back to the loop. `SpinTests` checks all three against the loop over 120,000 random wheels.
- Friction never overshoots: longitudinal and lateral friction are clamped to the impulse that stops the slip in one sub-step, split over grounded wheels. The parked car no longer chatters.
- The static anchor is damped (bias 0.2) and replaces slip friction while it holds.
- Spring stiffness is in N/m (Unity uses N/mm). The reverse ratio is negative. A stopped engine has zero speed. The engine on/off input applies in the same step. An airborne wheel, or one whose ground faces away, goes to full extension.

## 5. Movement beyond walking

Each is a test scene in .NET first:

- Swinging (rope or web): a distance joint with a max length between a character and a world point, released on input.
- Flying (Superman): a span sets `Modes.NoGravity` for its ticks; the character integrates thrust with drag.
- Climbing, wall running and gliding as character modes driven by spans.
- Ragdoll handoff: a character turns into a set of rigid bodies and joints and back (SA owns the pose; py owns the bodies).

## 6. Synergy (synergy thread)

`docs/SYNERGY.md` plans how py meets tl, sv, Gi, SA and bond. Bridges live in bond, beside its sv, tl, Gi and SA bridges, because studio keeps glue in bond and studio only and bond already owns the shared frame and rewind; py references none of them. Hooks py provides for them: mode bits and filters, pushes, per-body mass and material changes, events, snapshots and digests, and user ids on bodies.

- [x] Synergy map: every pattern, who owns what, one frame, the hook list (`docs/SYNERGY.md`).
- [x] Bond.Bind in bond (`exp/bond-bind`): the binding table that moves sv lanes, tl spans and Gi fields into py's columns or struct fields, tested against slow forms and measured at 4M bodies.
- [x] Hot columns, first part: external force and torque columns (`World.ForceX/Y/Z`, `TorqueX/Y/Z`, world space, indexed by body id, length padded to 64) read after pushes and cleared each step by `WorldKernels.ApplyForces` (8 bodies per AVX2 instruction with gathers, 4 per Vector128 on ARM, scalar on netstandard; bit-identical to `ApplyForcesScalar`, tested; no FMA in the JIT output). Mass dirty bits (`World.MassDirty`, `SetMassDirty`, `RefreshMasses`) let a binding write `Motion.InvMass` in place and have inertia follow. Measured: 4,096 bodies all with force and torque 8 to 9 ns per body vector, 12 ns scalar; force only about 5 ns; no forces 0.37 ns per body (a SIMD scan of the six columns); `RefreshMasses` with no dirty bits 59 ns at 4,096 and 0.98 µs at 65,536 bodies, 1 % dirty 0.26 µs and 6.4 µs. A whole step is unchanged (1,000 boxes settled 8.0 ms before and after, 10,000 boxes 93 ms and 92 ms).
- [ ] Hot columns, rest: inverse mass, filter, mode and velocity as SoA columns. The force kernel is bound by reading the 64 B `Body` and 88 B `Motion` per body; columns would let it stream.
- [ ] Py ports and contact and trigger edge kinds in bond.
- [ ] `Py.Bond`: py as a bond host bridge, after events and snapshots.

## 7. Scale and proof

Targets, measured on one core and on all cores of a stated machine, with 0 B warm allocation. Measured on `core/proof` (17 Dec 2026) on a shared Firecracker VM: Intel Xeon Processor @ 2.10 GHz, 4 vCPUs (1 thread per core), 2 MB L2 per core, AVX-512, .NET 10.0 (SDK 10.0.116). Other agents' processes ran on the same VM (load average 1 to 4), so multi-thread numbers are noisy and a fifth busy thread slows any 4-thread run sharply. Every row's benchmark verifies its output first and reports 0 B allocated in warm runs.

| Work | Target | Measured, 1 core | Measured, 4 cores | Met |
|---|---|---|---|---|
| Raycasts against a 1M-triangle static mesh | 1M rays/s per core | 0.83M rays/s (`Py.Bench`, 4,096 random rays reused, 1,210 ns); 0.55M rays/s for a batch of 262,144 random rays through `World.CastRays` (1,817 ns) | 2.21M rays/s (0.55M per thread) | no |
| Simple kinematic agents (sphere on terrain, one shape cast and one ground ray each) | 1M agents per 16.6 ms frame across cores | 1M agents: 1,579 ms per tick (1,579 ns per agent) | 405 ms per tick, about 41k agents per 16.6 ms | no (about 24 times short) |
| Full characters (collide-and-slide, grounding, steps) | 100k per frame across cores | 100k: 321 ms per frame | 95.0 ms per frame (1.21M updates/s) | no |
| Vehicles (4 wheels, 12 sub-steps) | 10k per frame across cores | 22.9 ms (earlier run, below) | 7.5 ms | yes |
| Rigid bodies with contacts (stacks and piles) | 50k per frame across cores | 50k boxes settled: 309 ms (falling 243) | 112.7 ms settled (was 139.6), falling 102 | no |
| Snapshot capture, 4,096 bodies | under 50 µs | 151.5 µs (2.1 MB, memcpy bound) | 22.2 µs (2 workers 50.9, 3 workers 26.0) | yes on 3 or 4 workers, no on 1 |
| Resimulate 30 frames, 4,096 kinematic agents | under 2 ms | 165 ms (restore plus 30 ticks of cast and probe) | 45.4 ms | no |

How to rerun: `dotnet run -c Release --project benchmarks/Py.Bench` (mesh rays, one core), `-- rays w=4`, `-- agents n=1000000 w=4 frames=5`, `-- snapshot w=4` (capture, digest and restore at 1 to 4 workers, then resimulation), `-- solver 50000 w=4`; `benchmarks/Py.Character.Bench 100000 60`. The agent kernel is `tools/Py.Golden/Crowd.cs` (the same code the `crowd` golden checks): per agent one `World.CastShape` of a 0.3 m sphere along its horizontal velocity from 0.35 m up, a reflection on a hit, and one `World.CastRays` ground ray per chunk of 64; agents walk a heightfield with one post per 50 agents and four walls, and 1 and 4 threads give the same bits. Snapshot digests on the same 2.1 MB: 60.6 µs on 1 worker, 24.0 µs on 4; restore 868 µs.

Where the time goes (perf, `cpu-clock`, 65,536 agents, one thread): 46 % is static-tree traversal (`Bvh.Sweep`, 31 % for the shape casts and 15 % for the ground rays), 17 % the cast and ray visitors, 13 % `HeightfieldSweep`, 4 % `World.CastShape` itself, and the GJK cast and the agent kernel under 2 % each. The heightfield and the walls have bounds as large as the world, so every query walks the tree from the root down to them as well as to the nearby posts. To get near the agent target: hoist world-sized statics out of the tree (test them first, then traverse), a closed-form sphere and capsule sweep against heightfield cells instead of the generic visitor, and batched casts that keep a traversal stack per chunk of nearby agents. Even then 1M agents per frame needs about 66 ns per agent on 4 cores, so it most likely needs more cores as well. The ray row is limited by node cache misses on the 538k-node mesh tree (item 2.11). Rigid bodies and characters are covered in 2.5 and section 3; neither was changed here.

Vehicles, measured on a 4-thread Xeon at 2.30 GHz with `benchmarks/Py.Vehicles.Bench` (flat ground, 0 B warm allocation, rewind verified first): at 12 sub-steps, 10k vehicles take 22.9 ms on one core (was 37.9) and 7.5 ms median on 4 threads (was 11.9), which meets the target. At the preset's 2 sub-steps, 10k take 9.0 ms on one core (was 13.0) and 3.8 ms on 4 threads (was 4.3), and 100k take 29.0 ms on 4 threads (was 41.9). Against the core `World` (`--world`: one static ground box, 10k dynamic chassis, ray wheels that hit the ground layer only, test integrator), 2 sub-steps take 28.2 ms on one core and 13.0 ms on 4 threads, and 12 sub-steps take 42.1 ms and 17.4 ms. In world runs most of the frame is `UpdateBroadphase` (serial today) and the 40k wheel ray casts; the 12-sub-step in-world target needs either more cores or a range-parallel broadphase (item 2.9). Per method (`--methods`, 1024 cars): `Step` 824 ns per car at 2 sub-steps and 2172 ns at 12, `Prepare` 397, `Solve` at one sub-step 229, the digest 18 ns per car.

Rigid bodies, measured on the shared 4-core Xeon at 2.10 GHz with `benchmarks/Py.Bench -- solver` (boxes dropped in 4 layers, settled, 1 x 4 TGS, 0 B warm allocation, see [docs/PERF.md](docs/PERF.md)): 10,000 boxes take 54.3 ms on one core and 20.5 ms on 4 workers; 100,000 take 620.7 ms and 213.3 ms. The 50k-per-frame target is not met yet: 50,000 boxes take 139.6 ms settled on 4 workers (re-measured on `core/proof`: 112.7 ms on 4 workers, 309 ms on one).

Each row gets a benchmark that verifies its output before timing, paired A/B runs as BRIEF.md says, and an honest result in this file, met or not.

Also: determinism across .NET JIT, NativeAOT and the netstandard2.1 build (same digests), and an allocation test on every warm path.

- [x] Cross-runtime determinism (`tools/Py.Golden`, goldens in `tests/Py.Tests/Golden`, checked in process by `GoldenTests` on 1 and 4 workers, also under the netstandard2.1 build). Four scenarios print, every tick, `World.Digest` and a scenario digest of raw bits: `pile` (600 ticks: 180 boxes, spheres, capsules, cylinders, hulls and compound tables on a ground box, a heightfield and a mesh, ball, rope, hinge-with-motor and fixed joints, materials, spans, pushes, force columns, a removal and an addition, about 30 bodies asleep by the end; digest of 64 batched rays, contact events and the awake count), `crowd` (300 ticks: 2,048 kinematic spheres on a 65 x 65 heightfield with walls, posts and rocks, one shape cast and one batched ground ray each; positions and velocities), `town` (300 ticks: 196 `CharacterSystem` capsules with steps, ramps, pillars, crates and a moving platform; states), `cars` (300 ticks: 24 cars with ray and round wheels through `VehicleWorld` on a `World` with bumps and crates; `VehicleDigest`). `dotnet tools/Py.Golden/bin/Release/net10.0/Py.Golden.dll -w 4 -o dir` writes them. Every run below gave byte-identical files for all four scenarios at 1 and at 4 workers (2 and 3 workers too for the default JIT), on .NET 10.0 (SDK 10.0.116), Intel Xeon at 2.1 GHz with AVX-512:

| Runtime or flag | Result |
|---|---|
| JIT default (tiered, PGO, R2R framework) | match |
| `DOTNET_TieredCompilation=0` | match |
| `DOTNET_TieredPGO=0` | match |
| `DOTNET_ReadyToRun=0` | match |
| `DOTNET_EnableAVX512F=0` | match |
| `DOTNET_EnableAVX2=0` | match |
| `DOTNET_EnableAVX=0` | match |
| `DOTNET_EnableHWIntrinsic=0` (all scalar) | match |
| NativeAOT (`-p:PyAot=true`, default x64 baseline) | match |
| NativeAOT with `IlcInstructionSet=native` | match |
| netstandard2.1 build of Py, Py.Character and Py.Vehicles on a net10 host | match |
| netstandard2.1 build with `DOTNET_EnableHWIntrinsic=0` | match |

  No mismatch was found, so no core fix was needed for this part (the restore bug in 2.8 was found by the snapshot tests).
  - ARM64 could not be run here. The code that takes a different path by ISA, and why it gives the same bits: `PyHash.Blocks` (AVX-512, AVX2, SSE2, AdvSimd, scalar: integer multiply, add and shuffle only, tested against scalar); `Bvh.RangeBounds` and `SplitVector` (min and max use `Sse.Min`/`Max`, which equal the scalar `a < b ? a : b`, or `ConditionalSelect(LessThan)` on ARM, never `AdvSimd.Min`, whose NaN and signed-zero rules differ; sums are per lane in the scalar order; trees tested equal); `ContactSolver` Vector128 blocks (`SimdSupported` needs SSE or ARM64 AdvSimd; transposes use `Sse.Unpack` or `AdvSimd.Arm64.Zip`, which only move bits; min and max use `ConditionalSelect` and `Vector128.Sqrt` is correctly rounded like `MathF.Sqrt`; tested bit-equal to the lane-by-lane path); `WorldKernels.ApplyForces` (Vector256 or Vector128 with an AVX2 gather or plain loads: element-wise multiply and add in the scalar order); `CandidateBlocks` in Py.Character (Vector128 with the same min and max rule) and the wheel lanes in Py.Vehicles (Vector128 element-wise arithmetic and selects). None uses FMA, reciprocal estimates or horizontal adds, and RyuJIT does not contract `a * b + c` into a fused multiply-add on either ISA. Only `MathF.Abs`, `Sqrt`, `Floor` and `Ceiling` are used from `MathF`, which are exact on every platform; sines, cosines and the rest come from `M`. What remains unproven on ARM: that the AdvSimd paths match in practice (they are covered by the same bit-equality tests, which have not run on ARM hardware) and that NativeAOT for linux-arm64 or Apple silicon makes the same choices; running `GoldenTests` there is the check.

- [x] Query fuzzer (`tests/Py.Tests/QueryFuzzTests.cs`, own xorshift): world rays against brute force over every body (closest, any, all collectors), closed forms against GJK and EPA (70,000 pairs, penetrations checked by moving along the reported normal), shape casts against a stepped and bisected brute force (4,000 casts over spheres, capsules, boxes, cylinders, hulls, meshes, heightfields) and world casts against per-body casts. Runs in about 2 s.
- [x] `benchmarks/Py.Bench`: verifies every output, then times ray, capsule distance and capsule cast against a 1M-triangle terrain, capsule-triangle closed form against GJK, sphere-sphere, and a long heightfield ray; all report 0 B allocated.

## 8. Unity adapter (later)

A thin package that maps py's types to Unity.Mathematics by layout, reads and writes ECS components, can run py's world on Burst, and can swap py's query backend for Unity Physics' `CollisionWorld` behind the same collector interfaces. No logic lives there.
