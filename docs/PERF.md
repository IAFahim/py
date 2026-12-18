# Performance pass on the core step (`core/perf`)

## Method

- Machine: shared Firecracker VM, Intel Xeon at 2.10 GHz, 4 cores, AVX2 and AVX-512, Linux 6.18, .NET 10. Other agents built and tested on the same machine during the runs, so single numbers move by about 5 % and multi-thread numbers by much more; every table below was taken back to back in one quiet window unless it says otherwise.
- Scenario: `dotnet run -c Release --project benchmarks/Py.Bench -- solver [sizes] [w=N] [nosleep]`. Boxes dropped in 4 layers onto a ground box, 300 ticks at 60 Hz, default solver settings (1 substep x 4 TGS iterations). "Falling" is the mean of ticks 0 to 30 (it includes first-call JIT), "settled" the mean of the last 60 ticks. Every run verifies positions and speeds before it prints and reports 0 B allocated per warm step.
- Characters: `benchmarks/Py.Character.Bench 10000`.
- Profiles: `perf record -e cpu-clock -g` with `DOTNET_PerfMapEnabled=1 DOTNET_EnableWriteXorExecute=0` and `perf report -f`. JIT output read with `DOTNET_JitDisasm`.
- Hardware counters: `perf stat -e cycles,instructions,cache-misses,branch-misses` reports `<not supported>` for all four in this VM, with and without root, so there are no IPC or cache-miss numbers here. Software sampling (`cpu-clock`) works and is what the profiles use.

## Results

Main is `origin/main` at 8f01a55, measured in the same window (the 50,000 row in a later, quieter window). All rows 0 B warm allocation.

| Bodies | main settled ms | branch, 1 worker | branch, 4 workers | main falling ms | branch falling, 1 / 4 workers |
|---|---|---|---|---|---|
| 1,000 | 8.03 | 4.33 | 2.16 | 13.06 | 13.92 / 14.06 |
| 10,000 | 89.72 | 54.27 | 20.48 | 67.48 | 40.77 / 16.16 |
| 50,000 | not run | not run | 139.63 | not run | not run / 132.74 |
| 100,000 | 1079.03 | 620.74 | 213.33 | 842.43 | 475.54 / 189.97 |

Same scene with sleeping off (`nosleep`): 1,000 boxes 4.93 ms on 1 worker and 2.27 on 4; 10,000 boxes 55.87 and 20.42. In this scene few bodies sleep (757 of 1,000 and 9,056 of 10,000 stay awake: the pile is one connected island and some boxes keep sliding at 2 to 6 cm/s), so the gain is mostly the solver and broadphase work below. A resting stack sleeps fully and then costs only its bounds check.

While another agent's build held about one core, 10,000 boxes took 39.4 ms on 2 workers, 27.9 ms on 3 and 52.3 ms on 4: the spinning barrier falls back to blocking after about 160 spins, but four workers on three free cores still lose. Run with at most as many workers as free cores.

Characters, 10,000 capsules on a course (`Py.Character.Bench`):

| | main | branch |
|---|---|---|
| 1 worker, total ms per frame | 57.43 (broadphase 8.75) | 50.18 (broadphase 0.92) |
| 4 workers, total ms per frame | 24.18 (broadphase 8.62) | 16.70 (broadphase 0.97) |

### Step by step (1 worker, settled, same scene)

| Change | 1,000 | 10,000 |
|---|---|---|
| main at fee7bdc | 7.99 | 94.83 |
| Refit the dynamic tree, rebuild only on add/remove or when its surface area grows past 1.2x | 6.9 | 81 |
| SoA contact blocks of 4 manifolds, graph colouring, Vector128 solve | 5.10 | 60 to 64 |
| Islands and sleeping | 4.33 | 56.5 |
| Range kernels and `Step(workers)` at 1 worker | 4.33 | 54.3 |

### Tried and reverted

- 8-wide solver (pairs of 4-wide blocks in Vector256 with AVX unpack and shuffle): 10,000 boxes settled at about 69 ms against about 60 ms for 4-wide in three interleaved A/B runs. The gather/scatter and the doubled transposes cost more than the wider math saves. Reverted.
- Vector128 AABB test with child pre-test in `Bvh.Overlap`: its share of samples went from 9.67 % to 9.09 %, inside the noise. The traversal is bound by node cache misses, not by the compares. Reverted.
- Rebuild ratio 1.5 for the refit tree: the character frame got slower (48 to 50 ms against 45 ms at 1 worker) because the queries walk a looser tree. 1.15 was noisy; 1.2 kept.

## Profile, 10,000 boxes settled, 1 worker

| Before (main) | % | After (branch) | % |
|---|---|---|---|
| SolveContacts (scalar AoS) | 29.8 | ContactSolver.SolveBlocks (Vector128) | 24.6 |
| Bvh.Split (rebuild twice a step) | 9.8 | Contacts.BoxPair | 10.0 |
| PrepareContacts | 7.4 | Bvh.Overlap | 9.1 |
| Contacts.BoxPair | 6.5 | Contacts.Clip | 8.3 |
| WarmStart | 6.4 | StepKernels.Prepare | 5.7 |
| Bvh.Overlap | 6.3 | StepKernels.Pairs | 5.0 |
| Contacts.Clip | 5.6 | ContactSolver.WarmStartBlocks | 4.7 |
| Bvh.Build | 3.8 | Contacts.BoxFace | 3.1 |
| FindPairs | 3.4 | StepKernels.Integrate | 2.7 |

At 4 workers about a quarter of the samples are the barrier's spin (`Thread.SpinWait`, unsymbolised), waiting for the serial parts of the step.

## Sizes (bytes)

| Struct | Before | After |
|---|---|---|
| Solver data per manifold | `ContactConstraint` 76 + 4 x `SolverPoint` 184 = 812 | `ContactBlock` 1,344 per 4 manifolds = 336 |
| Per solver body, hot | `SolverBody` about 184 (one struct) | `BodyState` 64, one cache line: V, InvMass, W, Dp, Th |
| Per solver body, cold | | `SolverBody` 124 (inertia, rotations, com; read by prepare, joints and integrate) |
| `Motion` | 88 | 96 (`SleepTicks`, `SleepIsland`) |
| `TouchPair` | 12 | 40 (keeps the last point, normal and impulse so a sleeping pair can still report Stay) |
| `Body` 80, `Manifold` 112, `ContactPoint` 20, `TreeNode` 40, `PairInfo` 52, `WarmContact` 36 | | unchanged |

`ContactBlock` stores 4 manifolds as SoA lanes: body indices, normal, first tangent, inverse masses, the 6 unique entries of each inverse inertia, friction and restitution, then 15 per-point columns of 16 floats (4 points x 4 lanes). The second tangent is recomputed as n x t1. `StepShared` (832 B, cache-line aligned) and one 128 B `WorkerScratch` per worker are allocated once and grow only with the worker count.

## What changed

- Broadphase: `Bvh.Refit` walks nodes in reverse order (children have higher indices than parents), unions leaf items and children, and sums internal surface area; `World.FinishBroadphase` rebuilds only when bodies were added or removed or the cost passes 1.2x the built cost. `Broadphase.DynamicBounds` is the range kernel for bounds.
- Contact solver: greedy first-fit graph colouring over 64 colours with per-body 64-bit masks (static and kinematic bodies do not take a colour), manifolds packed into 4-lane `ContactBlock`s per colour, the rest solved lane by lane in an overflow colour. Within a colour no two lanes write the same body, so the Vector128 path (4x4 transposes with SSE unpack or AdvSimd zip, select-based clamps that mirror the scalar `a > b ? a : b`, no FMA) gives the same bits as the scalar path. Jacobians are recomputed from anchors each substep; padded lanes write nothing.
- Sleeping: per-body timers in `Motion`, deterministic union-find in solver order over touching contacts and joints, an island sleeps when all its bodies stayed under `Solver.SleepVelocity` (default 0.05 m/s with angular extent) for `Solver.SleepTime` (0.5 s) and none touches a moving kinematic body. Sleeping bodies skip bounds, pair finding, gathering, solving and integration; their warm contacts and touching pairs carry over. Islands wake on pushes, span edges, a moving body's swept bounds, joints to awake bodies, `Remove` of a neighbour and `SetStaticPose`.
- Parallel step: the wide phases are static range kernels (`StepKernels.Pairs`, `Narrow`, `Prepare`, `Gravity`, `Integrate`, `WriteBack`, `Broadphase.DynamicBounds`, `ContactSolver.*Blocks/*Lanes` per colour) that take job structs of native pointers. `World.Step(workers)` runs them on a static pool of plain threads with a generation barrier that spins, yields and then blocks on `Monitor.Wait`. Each worker writes into its own scratch and the main thread concatenates in range order; colours run with a barrier between them, and colours under 16 blocks per worker run on the main thread with no barrier. Any worker count gives the same bits as one (tested with 1 against 4, 1 against 3 on the scalar solver with an overflow colour, and a worker count that changes every step).

## Remaining hot spots and limits

- `SolveBlocks` is a quarter of a 1-worker step. The JIT keeps about 111 stack references in the Tier1 body even with 32 EVEX registers; splitting normal and friction passes or keeping fewer live tangents would cut the spills.
- Box-box narrowphase (`BoxPair`, `Clip`, `BoxFace`, `Convex.FromShape`) is about 23 %: no persistent manifolds, every pair is collided from scratch every step.
- Pair finding queries both trees per body (`Bvh.Overlap` 9 %, `Pairs` 5 %) and visits every dynamic pair twice; a tree-against-tree self traversal would halve it.
- Serial parts at 4 workers: colouring, the key sort, `StoreWarm`, sleep islands, events, gathering, tree refit and rebuild. They and the per-colour barriers cap 10,000 boxes at about 2.7x on 4 cores.
- No hardware counter data (see Method).

# Query pass (`core/queries`)

## Method

- Same shared VM as above (Xeon 2.10 GHz, 4 cores, AVX-512, .NET 10). Other agents built and tested during every run (load average 2 to 8), so one-thread numbers move by about 5 % and 4-thread numbers by up to 2x. Main and branch were run alternately, twice each, in one session (main at 85f1ba6 built in a separate worktree).
- Scenarios: `dotnet run -c Release --project benchmarks/Py.Bench` (random and coherent rays, capsule distance and cast against a 1M-triangle mesh), `-- rays w=4` (262,144 random rays through `World.CastRays`), `-- agents n=1000000 w=4 frames=5` (the crowd golden's kernel). Every scenario verifies its output first; the agents run also checks the crowd digest `D1285CE0266B696C` on 1 and 4 threads.
- Profiles: `perf record -k 1 -F 2000 -g` with `DOTNET_PerfMapEnabled=1`, `perf inject -j`, then `perf annotate` on the JIT code. Hardware counters are still not supported in this VM.

## Results

| Work | main | branch |
|---|---|---|
| `World.CastRay`, random ray vs 1M-triangle mesh | 1,206 to 1,234 ns | 813 to 821 ns (1.22M/s) |
| `Narrow.RayShape` vs the same mesh | 1,130 to 1,166 ns | 767 to 772 ns |
| `World.CastRay`, coherent 16 m patch | 568 to 582 ns | 277 to 281 ns |
| `World.CastRays`, 262,144 random rays, 1 thread | 1,531 to 1,558 ns per ray | 751 ns (1.33M/s) |
| `World.CastRays`, 4 threads | 1.42M to 1.65M rays/s | 2.42M to 2.69M rays/s |
| Capsule distance vs mesh | 4,564 to 4,567 ns | 3,596 to 3,687 ns |
| Capsule cast vs mesh | 7,050 to 7,158 ns | 6,395 to 6,689 ns |
| 2048² heightfield ray | 66.3 µs | 53.1 to 54.0 µs |
| 1M agents, 1 thread | 1,585 to 1,591 ms per tick | 576 to 585 ms |
| 1M agents, 4 threads | 410 to 642 ms (405 on `core/proof`) | 151 ms quietest, 237 to 300 ms under load |
| Characters, 10,000, 1 worker | 29.4, 27.9 ms per frame | 24.8, 24.9 ms |
| Boxes, 10,000 settled, 1 worker | 54.6, 55.5 ms | 51.9, 51.2 ms |

All rows 0 B warm allocation. Every golden digest (pile, crowd, town, cars) is unchanged on 1 and 4 workers.

### Step by step (one thread, taken as each change landed, so the load differs between rows)

| Change | agents ns | `CastRay` ns | `CastRays` ns |
|---|---|---|---|
| main | 1,598 | 1,197 | 1,807 |
| Branchless `M.Min`, `M.Max` (`minss`, `maxss`) | 1,005 | 1,100 | |
| 4-wide SoA nodes for world, mesh and compound trees | 758 | 907 | 1,424 |
| `[SkipLocalsInit]` on the query path | 704 | 894 | 1,326 |
| Interleaved mesh traversal in `CastRays` | about 720 | | 797 |
| Sweep vectors by reference, visitors built in place | 579 | 813 | 751 |

## What the profiles showed

- The ray-box slab test and `Aabb` unions were branchy: `M.Min`/`M.Max` compiled to compare-and-jump, and random rays mispredicted them. `Sse.MinScalar`/`MaxScalar` return exactly `a < b ? a : b` and `a > b ? a : b` (NaN and signed zero included, tested over specials and random bit patterns), so the change is bit-identical and the scalar fallback stays.
- The binary trees cost 24.5 node tests per agent query, each a likely cache miss on a 32-byte node. Collapsing the SAH tree into 4-wide nodes (largest-area child expanded first, children contiguous, 128-byte nodes) cut that to 9.9 pops per agent query. Rays push children near-first only inside shape trees; the world trees push children in the binary tree's left-to-right order and re-check each entry's distance at pop, so the leaves come out in the old order and the order-dependent results (`AllCollector`, first-hit collectors, tie-breaks) do not change.
- `CastVisitor.Visit` zeroed about 1 KB of stack per call (locals for the inlined `Narrow.CastShape`); `[SkipLocalsInit]` removed it.
- Passing three `V3` by value to `ShapeTraverse.Sweep` made the JIT build each vector with 4-byte stores and reload it with an 8-byte load for the register pair: a failed store forward on each of three instructions that held about 19 % of the visitor's samples. Passing them by `in` removed the reloads. Visitors built with an object initializer went through a stack temporary and a second 192-byte copy whose load also missed store forwarding; they are now built field by field.
- Mesh rays are bound by DRAM latency (538k nodes). `CastRays` defers each ray's mesh bodies, then runs up to 16 rays' traversals round robin, prefetching the next node or the next leaf's vertices before switching, so misses overlap. The closest hit and its tie rule (smallest fraction, then lowest body) do not depend on visit order, and a test compares every batched result with single-ray brute force bit for bit.

## Tried and reverted

- World-sized statics (the heightfield and the walls) in a separate list tested before the tree: 768 against 758 ns per agent with the wide tree, inside the noise, and it changed the order in which `AllCollector` sees bodies, which moved the `town` golden at tick 38. Reverted.

## Remaining (1M agents, one thread)

33 % `Bvh.Sweep`, 23 % `HeightfieldSweep`, 22 % the cast and ray visitors, 7 % `World.CastShape`, 2 % each `CastRays` and `Convex.FromShape`. The vertical ground ray tests two heightfield triangles through the generic leaf visitor; a closed form that matches the triangle path bit for bit would remove most of that 15 %. The tree walk is now about 9 ns per node pop and limited by misses on the posts' part of the tree.
