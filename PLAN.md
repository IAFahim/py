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
4. **Contact manifolds.** Box-box and hull-hull with face clipping (up to 4 points), convex-vs-mesh with welding of internal edges, persistent ids for warm starting.
5. **Rigid bodies.** Integration (semi-implicit Euler, gravity factor, damping, max speed), dynamic-tree vs static and dynamic pair finding in a fixed order, contact Jacobians, sequential impulses with friction and restitution, `Pushes` applied at the step start, sleeping. Optional warm starting from the previous step's impulses, captured by snapshots.
6. **Joints.** Ball and socket, distance with min and max (ropes and Spider-Man swinging), hinge, fixed, prismatic, motors and limits. Character-attached constraints (a rope tied to a kinematic character).
7. **Events.** Collision and trigger events (hurt boxes, hit boxes) in a flat buffer per step, ordered by body pair, for bond and game code.
8. **Snapshots.** `Capture(frame)`, `Restore(frame)`, a per-frame digest of every body, motion, span and warm-start cache; rewind and resimulate equal a straight run (fuzzed).
9. **Parallel stepping.** Range APIs (`UpdateBroadphase`, pair finding, character and vehicle updates by index range) so hosts split work across threads or Unity jobs without changing results.
10. **Continuous collision** for fast bodies (speculative contacts first, like Unity Physics).
11. **Cache-friendly BVH.** Random rays against a 1M-triangle mesh take 1.29 µs (774k rays/s on one core of a shared 2.1 GHz Xeon; 1.5M rays/s for a coherent patch), with only 3.9 triangles tested per ray: the time is node cache misses. Next: 4-wide nodes with quantized bounds and leaf-ordered triangle vertices (keep the original triangle index as the sub key). Also a closed-form swept capsule against a triangle for casts (capsule cast vs mesh is 8.6 µs).
12. **Heightfield min/max blocks.** A coarse min/max height grid (for example 8 x 8 cells) so the DDA skips blocks the path clears.


## 3. Characters (character thread)

After `docs/ref/character.md`: properties, update steps in order, grounding, step handling, slopes, ground snapping, collide-and-slide with velocity projection, decollision, moving platforms and parent momentum, character-vs-dynamic impulses, character-vs-character, control helpers. Then the 38 tests listed in that file's section 10, rollback state, and a scale benchmark.

## 4. Vehicles (vehicle thread)

After `docs/ref/vehicle.md`: wheel casts, suspension, tyre friction curves and combined slip, sub-steps, anti-roll bars, slope anchor, engine, gearbox, Ackermann steering, drag and downforce, netcode state. Fix the two Unity bugs the spec names (zero forward speed divides by zero; anti-roll direction). Then the 26 tests in that file.

- [x] `src/Py.Vehicles`: wheel ray and shape casts, spring and damper suspension, sub-steps, 12 longitudinal slices, piecewise friction curve, friction circle, anti-roll bars, static anchor, engine torque curve, automatic and manual gearbox with reverse, Ackermann, drag and downforce, speed and rev limiters. Notes in [docs/vehicles.md](docs/vehicles.md).
- [x] Both Unity bugs fixed: lateral slip clamps the forward speed to the virtual scale, and the anti-roll impulse acts along the contact normal.
- [x] Stepping against `World`: casts with `Filter`, triggers and non-solid materials skipped, ground point velocity from dynamic and kinematic bodies, reactions sent as `World.AddPush` in index order. Range API for threads; parallel and serial runs give the same digest.
- [x] Rollback state is `VehicleBody`, `VehicleState` and `WheelState`; rewind and resimulate gives the same digest.
- [x] The 26 behaviours of the reference, 29 tests in `ReferenceTests`, plus driving, determinism, world, spin, lane and hook tests: 74 pass on .NET 10 and on the netstandard2.1 build.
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
- [ ] Hot fields as columns (inverse mass, filter, mode, external force, velocity), so bindings run at column speed (section 6 of the map has the numbers).
- [ ] Py ports and contact and trigger edge kinds in bond.
- [ ] `Py.Bond`: py as a bond host bridge, after events and snapshots.

## 7. Scale and proof

Targets, measured on one core and on all cores of a stated machine, with 0 B warm allocation:

| Work | Target |
|---|---|
| Raycasts against a 1M-triangle static mesh | 1M rays/s per core |
| Simple kinematic agents (sphere or capsule on terrain, one cast and one ground probe each) | 1M agents per 16.6 ms frame across cores |
| Full characters (collide-and-slide, grounding, steps) | 100k per frame across cores |
| Vehicles (4 wheels, 12 sub-steps) | 10k per frame across cores |
| Rigid bodies with contacts (stacks and piles) | 50k per frame across cores |
| Snapshot capture | under 50 µs for 4,096 bodies; resimulate 30 frames under 2 ms for 4,096 kinematic agents |

Vehicles, measured on a 4-thread Xeon at 2.30 GHz with `benchmarks/Py.Vehicles.Bench` (flat ground, 0 B warm allocation, rewind verified first): at 12 sub-steps, 10k vehicles take 22.9 ms on one core (was 37.9) and 7.5 ms median on 4 threads (was 11.9), which meets the target. At the preset's 2 sub-steps, 10k take 9.0 ms on one core (was 13.0) and 3.8 ms on 4 threads (was 4.3), and 100k take 29.0 ms on 4 threads (was 41.9). Against the core `World` (`--world`: one static ground box, 10k dynamic chassis, ray wheels that hit the ground layer only, test integrator), 2 sub-steps take 28.2 ms on one core and 13.0 ms on 4 threads, and 12 sub-steps take 42.1 ms and 17.4 ms. In world runs most of the frame is `UpdateBroadphase` (serial today) and the 40k wheel ray casts; the 12-sub-step in-world target needs either more cores or a range-parallel broadphase (item 2.9). Per method (`--methods`, 1024 cars): `Step` 824 ns per car at 2 sub-steps and 2172 ns at 12, `Prepare` 397, `Solve` at one sub-step 229, the digest 18 ns per car.

Each row gets a benchmark that verifies its output before timing, paired A/B runs as BRIEF.md says, and an honest result in this file, met or not.

Also: determinism across .NET JIT, NativeAOT and the netstandard2.1 build (same digests), and an allocation test on every warm path.

- [x] Query fuzzer (`tests/Py.Tests/QueryFuzzTests.cs`, own xorshift): world rays against brute force over every body (closest, any, all collectors), closed forms against GJK and EPA (70,000 pairs, penetrations checked by moving along the reported normal), shape casts against a stepped and bisected brute force (4,000 casts over spheres, capsules, boxes, cylinders, hulls, meshes, heightfields) and world casts against per-body casts. Runs in about 2 s.
- [x] `benchmarks/Py.Bench`: verifies every output, then times ray, capsule distance and capsule cast against a 1M-triangle terrain, capsule-triangle closed form against GJK, sphere-sphere, and a long heightfield ray; all report 0 B allocated.

## 8. Unity adapter (later)

A thin package that maps py's types to Unity.Mathematics by layout, reads and writes ECS components, can run py's world on Burst, and can swap py's query backend for Unity Physics' `CollisionWorld` behind the same collector interfaces. No logic lives there.
