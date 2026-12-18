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

- 8-wide solver, first try (pairs of 4-wide blocks in Vector256 with AVX unpack and shuffle): 10,000 boxes settled at about 69 ms against about 60 ms for 4-wide in three interleaved A/B runs. The gather/scatter and the doubled transposes cost more than the wider math saves. Reverted.
- Vector128 AABB test with child pre-test in `Bvh.Overlap`: its share of samples went from 9.67 % to 9.09 %, inside the noise. The traversal is bound by node cache misses, not by the compares. Reverted.
- Rebuild ratio 1.5 for the refit tree: the character frame got slower (48 to 50 ms against 45 ms at 1 worker) because the queries walk a looser tree. 1.15 was noisy; 1.2 kept.

## Solver scale pass (`core/solver-scale`, 50,000 boxes)

Same machine and scenario. Main is `origin/main` at 3eaa272; the two builds ran interleaved in one quiet window (load average 1 to 2.5), two rounds each, settled ms per step. Every run printed the same digest of the 50,000-box pile after 300 ticks (`388B16830CF9FF58`), and the goldens are unchanged: nothing here changes a result bit.

| Bodies | main, 1 worker | branch, 1 worker | main, 4 workers | branch, 4 workers |
|---|---|---|---|---|
| 1,000 | 4.39 / 4.38 | 3.63 / 3.64 | 2.42 / 2.23 | 2.13 / 1.63 |
| 10,000 | 56.67 / 56.16 | 50.51 / 48.76 | 23.30 / 25.05 | 18.45 / 17.79 |
| 50,000 | 288.32 / 303.83 | 245.16 / 264.01 | 101.74 / 107.67 | 78.45 / 82.51 |

Per phase, 50,000 boxes, settled, ms per step. The phase laps are compiled in only with `-p:PyPhases=true` (`World.Lap` is `[Conditional("PY_PHASES")]`). Main's column comes from the same laps applied to main in an earlier window (settled 113.2 ms at 4 workers and 313 ms at 1); the branch column from the quiet window above (78.6 ms and 249 ms).

| Phase | main, 4 workers | branch, 4 workers | main, 1 worker | branch, 1 worker |
|---|---|---|---|---|
| bounds and start-of-step refit | 2.33 | 0.35 | | 0.84 |
| swept bounds | 1.49 | 0.39 | | 1.37 |
| pairs (tree queries) | 15.60 | 15.20 | 53.97 (with merge) | 47.52 |
| pair merge and sort | 6.76 | 1.17 | | 1.15 |
| gather solver bodies | 2.14 | 0.59 | | 1.84 |
| narrowphase | 26.05 | 22.61 | 84.32 | 81.40 |
| narrow concat | 2.60 | 0.77 | | 0.00 |
| colouring | 3.37 | 1.77 | 25.99 (with prepare) | 2.64 |
| prepare | 6.41 | 5.65 | | 22.34 |
| solve (warm start, solve, relax) | 28.85 | 19.76 | 111.90 | 61.40 |
| integrate and write back | 2.77 | 2.37 | 9.83 | 8.96 |
| restitution and warm store | 10.21 | 3.13 | 13.11 | 11.52 |
| events | 0.62 | 0.32 | | 0.57 |
| end-of-step refit | 2.34 | 2.29 | | 2.75 |
| sleep islands | 4.12 | 1.47 | 4.40 | 3.82 |

What changed, each bit-identical to main (digests checked after every commit):

- Serial parts made parallel range phases: swept bounds, per-worker key sort plus a k-way merge by key range (replaces one serial radix sort over all keys), solver body gathering (count then fill), the narrowphase concat, the warm-contact store (per-worker offsets from the prepare partition) and the keep-and-merge of sleeping pairs' warm contacts, and the sleep islands (a lock-free union-find that always links the larger root under the smaller, so the root is the island's smallest index on any worker count).
- Contact blocks are 8 lanes wide (`ContactBlock` 2,688 B) with a Vector256 path on AVX (`WarmStartWide`, `SolveWide`), the 4-wide Vector128 path as two halves, and the scalar lane path, all tested bit-equal (`EightWideFourWideAndScalarContactSolversGiveTheSameBits`). The earlier 8-wide try (see Tried and reverted) paired two 4-lane blocks and paid for the extra transposes; this one stores 8 lanes natively, so a load is one Vector256.
- Within a regular colour, manifolds are placed by point count (4, 3, 2, 1) and each block loops only to its largest point count (`ContactSolver.BlockPoints`). Lane order inside a colour does not change the result because no two lanes share a moving body; the overflow colour keeps manifold order. This is most of the 1-worker solve drop (111.9 to 61.4 ms).
- Restitution runs only when some prepared contact has a non-zero restitution (`PrepareJob` reports it per worker).
- The start-of-step tree refit is skipped when no dynamic body's bounds changed since the end-of-step refit (bounds compared bit by bit).
- `PairsFor` tests the candidate's body flags before its swept bounds, so a sleeping or filtered candidate costs one read.
- Tried and dropped here: prefetching the next block's bodies in the wide solve (13.8 to 13.6 ms per substep, inside the noise), and preparing contacts per block instead of per manifold (prepare went from about 22 to about 40 ms on 1 worker because of scattered warm-start lookups).

Pluggable allocator: `PyMemory.SetAllocator(alloc, free)` takes `delegate* unmanaged[Cdecl]<nuint, nuint, void*>` (bytes, alignment) and `delegate* unmanaged[Cdecl]<void*, void>`, so a Unity host can pass Burst function pointers over `UnsafeUtility.Malloc` and `Free`. `Buf<T>`, `AlignedBuf<T>` and the step's shared block allocate through it; the default stays `Marshal.AllocHGlobal`. Each block carries a 16 B header (or the requested alignment, if larger) that records its free function, so the allocator can change while worlds are alive and every block still goes back to the allocator that made it. Cost: 65 ns for an alloc and free of 4 KB by default against 94 ns through a custom `NativeMemory.AlignedAlloc` pair (`AllocatorBench`); warm steps allocate nothing, so a step does not call it.

Why 50,000 boxes are still at about 80 ms and not 33 on 4 workers: narrowphase (23 ms), the pair queries (15 ms) and the solve (20 ms) are 74 % of the step, and none of them can lose much more while results stay bit-identical.

- Narrowphase is box-box SAT plus clipping for 125,000 pairs (650 ns per pair on one core). Without persistent manifolds every pair is collided from scratch each step; reusing a manifold when neither body moved more than a tolerance would cut most of it in a settling pile, but it changes results and needs the cache in snapshots (rewind tests require the state to round-trip).
- Pair finding is one dynamic-tree query per body (950 ns per body on one core), visiting each dynamic pair twice. A tree-against-tree self traversal would roughly halve it; it was left alone because `core/queries` is rewriting the tree and broadphase at the same time.
- The solve is 3.1 times faster on 4 workers than on 1, with a barrier per colour and per pass; at 125,000 manifolds and 372,000 points it is memory bound (two `BodyState` lines per lane gathered and scattered per point pass).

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
| Solver data per manifold | `ContactConstraint` 76 + 4 x `SolverPoint` 184 = 812 | `ContactBlock` 2,688 per 8 manifolds = 336 (was 1,344 per 4) |
| Per solver body, hot | `SolverBody` about 184 (one struct) | `BodyState` 64, one cache line: V, InvMass, W, Dp, Th |
| Per solver body, cold | | `SolverBody` 124 (inertia, rotations, com; read by prepare, joints and integrate) |
| `Motion` | 88 | 96 (`SleepTicks`, `SleepIsland`) |
| `TouchPair` | 12 | 40 (keeps the last point, normal and impulse so a sleeping pair can still report Stay) |
| `Body` 80, `Manifold` 112, `ContactPoint` 20, `TreeNode` 40, `PairInfo` 52, `WarmContact` 36 | | unchanged |

`ContactBlock` stores 8 manifolds as SoA lanes: body indices, normal, first tangent, inverse masses, the 6 unique entries of each inverse inertia, friction and point count, then 15 per-point columns of 32 floats (4 points x 8 lanes). Restitution sits with the relative normal velocities in a cold array. The second tangent is recomputed as n x t1. `StepShared` (832 B, cache-line aligned) and one 128 B `WorkerScratch` per worker are allocated once and grow only with the worker count.

## What changed

- Broadphase: `Bvh.Refit` walks nodes in reverse order (children have higher indices than parents), unions leaf items and children, and sums internal surface area; `World.FinishBroadphase` rebuilds only when bodies were added or removed or the cost passes 1.2x the built cost. `Broadphase.DynamicBounds` is the range kernel for bounds.
- Contact solver: greedy first-fit graph colouring over 64 colours with per-body 64-bit masks (static and kinematic bodies do not take a colour), manifolds packed into 4-lane `ContactBlock`s per colour, the rest solved lane by lane in an overflow colour. Within a colour no two lanes write the same body, so the Vector128 path (4x4 transposes with SSE unpack or AdvSimd zip, select-based clamps that mirror the scalar `a > b ? a : b`, no FMA) gives the same bits as the scalar path. Jacobians are recomputed from anchors each substep; padded lanes write nothing.
- Sleeping: per-body timers in `Motion`, deterministic union-find in solver order over touching contacts and joints, an island sleeps when all its bodies stayed under `Solver.SleepVelocity` (default 0.05 m/s with angular extent) for `Solver.SleepTime` (0.5 s) and none touches a moving kinematic body. Sleeping bodies skip bounds, pair finding, gathering, solving and integration; their warm contacts and touching pairs carry over. Islands wake on pushes, span edges, a moving body's swept bounds, joints to awake bodies, `Remove` of a neighbour and `SetStaticPose`.
- Parallel step: the wide phases are static range kernels (`StepKernels.Pairs`, `Narrow`, `Prepare`, `Gravity`, `Integrate`, `WriteBack`, `Broadphase.DynamicBounds`, `ContactSolver.*Blocks/*Lanes` per colour) that take job structs of native pointers. `World.Step(workers)` runs them on a static pool of plain threads with a generation barrier that spins, yields and then blocks on `Monitor.Wait`. Each worker writes into its own scratch and the main thread concatenates in range order; colours run with a barrier between them, and colours under 16 blocks per worker run on the main thread with no barrier. Any worker count gives the same bits as one (tested with 1 against 4, 1 against 3 on the scalar solver with an overflow colour, and a worker count that changes every step).

## Remaining hot spots and limits

- `SolveBlocks` is a quarter of a 1-worker step. The JIT keeps about 111 stack references in the Tier1 body even with 32 EVEX registers; splitting normal and friction passes or keeping fewer live tangents would cut the spills.
- Box-box narrowphase (`BoxPair`, `Clip`, `BoxFace`, `Convex.FromShape`) is about 23 %: no persistent manifolds, every pair is collided from scratch every step.
- Pair finding queries both trees per body (`Bvh.Overlap` 9 %, `Pairs` 5 %) and visits every dynamic pair twice; a tree-against-tree self traversal would halve it.
- Serial parts at 4 workers (after `core/solver-scale`): colouring, events and the tree refit, about 4.4 ms of a 78.6 ms step at 50,000 boxes.
- No hardware counter data (see Method).
