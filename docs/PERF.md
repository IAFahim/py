# Py performance

## Sharing job threads with other systems, 22 December 2026

py's step used to hold every Unity job thread it borrowed for the whole step: helpers spun on `Common.Pause()` between phases and never gave the thread back, and `PyWorld.Workers = 0` took every job thread. While py ran a serial phase no Gi, tl or SA job could run. The character and vehicle passes were split into exactly one range per worker, so one thread busy with something else doubled the pass.

### What changed

- Unity: `PyWorld.Workers = 0` and `PyJobs.ScheduleStep(world)` now take at most `JobsUtility.JobWorkerCount - 1` job threads; `-n` leaves `n` free and a positive number is used as given (`PyJobs.Team`).
- Unity: a helper that finds nothing to claim for `StepHelpers.IdleSpins` pauses (default 16,384) leaves the step (`StepPool.Wait` returns false). The leader already runs every id nobody claimed, so this never changes results. .NET keeps its threads, which park.
- Unity: the character and vehicle passes are split into four pieces per worker (at least 16 characters or 4 vehicles a piece), each character piece with its own query scratch.
- .NET: `Py.Character.Bench` claims its character pieces dynamically, four per worker by default (fifth argument: a list of pieces per worker to alternate in one process).

### How long are py's serial gaps?

A helper that leaves ends its job index, so its idle budget has to outlast py's serial gaps or the rest of the step runs on fewer threads. Unity can hand the same thread another join index of the step while indices remain, and it then spins a new budget there, so a thread can spend up to one budget per index before other jobs get it (py#141). Measured in .NET (leader timestamps around every `StepTeam.Phase`, 4 workers, a falling and settling box pile, shared Xeon VM):

| Boxes | Step | Phases | Median gap | 90th percentile | Longest gap | Gaps per step |
|---:|---:|---:|---:|---:|---:|---:|
| 1,000 | 6.5 ms | 98 | 0.2 µs | 19 µs | 64 µs | 0.46 ms |
| 4,000 | 10.5 ms | 122 | 0 µs | 1.9 µs | 271 µs | 0.55 ms |
| 10,000 | 35–52 ms | 123 | 0.1 µs | 1.5 µs | 782 µs | 1.2 ms |

The longest gap is the serial work before `Prepare`, and it grows with the body count. 16,384 `Thread.SpinWait(1)` calls took 0.72 ms here, so the default keeps helpers through every gap up to about 10,000 boxes on this machine; larger scenes, and processors whose `pause` is shorter (ARM), lose helpers at that gap. Running the Unity host on .NET with the stub job system (`World.Step(4)` on 4,000 boxes) gave the same digest at every budget; with a budget of 0 or 1,024 the process used about one core and the step ran nearly serially, as expected. The timings of that run were too noisy (load average 2–11 from other jobs) to quote.

### Character pieces under contention

`Py.Character.Bench 10000 20 <workers> "" 1,4`: one process alternates one and four pieces per worker, six rounds of 20 frames each, median character ms per frame. Each round swaps which variant runs first, so both meet the same input changes and jumps. Measured 24 December 2026 on a Ryzen 5 8500G with the process pinned to cores 0 to 3 (`taskset -c 0-3`); "busy core" adds a spinning process pinned to core 3, the case where another system holds a thread. Separate runs:

| Workers | Busy core | 1 piece per worker | 4 pieces per worker |
|---:|---|---|---|
| 4 | no | 3.56, 3.41, 3.33, 4.20 | 3.36, 3.37, 3.19, 3.11 |
| 4 | yes | 5.37, 5.36, 5.32, 5.25 | 4.22, 4.44, 4.25, 4.30 |
| 3 | no | 4.07, 3.94 | 4.03, 3.87 |
| 3 | yes | 4.62, 5.14 | 4.56, 4.49 |

Four pieces were faster in all 12 pairs: 17 to 21% with 4 workers and a busy core, 1 to 26% otherwise. Eight pieces per worker were about the same as four (3.03 against 2.98 ms idle, 4.34 against 4.09 ms busy). An earlier measurement on a shared VM ran the two variants on different ticks; these runs replace it. The digest is the same for 1 worker, 4 workers with 1 piece and 4 workers with 4 pieces (`a2273ac260f6876a` at 3,000 characters).

## Closed-form ground probe on boxes (opt-in), 22 December 2026

`CharacterSystem.PlanarGround` is off by default. When it is on, the ground probe in `GroundDetection` computes its hit on a box in closed form instead of running the capsule–box sweep. Nothing else changes: every other body the probe meets, and every other query of the update, goes through the same path as before. With the setting off, every golden and digest is unchanged.

The setting works on the character's own scoped queries. With `UseWorldQueries` on, the probe always runs the full sweep, so those two query modes give different bits when the setting is on. A box face more than 256 m from the box centre also uses the full sweep, because float rounding there can exceed the probe tolerance. `PlatformerSnapshot` saves and restores the setting along with `Rest`. With the setting off, the cast loop is a separate copy that never tests it.

### What it computes

`PlanarBoxCast.Cast` takes the moving capsule or sphere, the sweep and one box at its current pose (static, kinematic or dynamic). It answers only when the whole capsule segment lies outside exactly one face slab of the box and inside the other two slabs, which means the closest feature is that face. Then the first contact is where the lowest end of the segment reaches the face plane plus both radii. The fraction uses the same step as the sweep, `(gap − tolerance / 2) / closing speed`, and the lowest end must still be over the face at that fraction. A sweep that moves away from the face, or stops short of it while staying over it, is a miss. In every other case it returns "unknown" and the full sweep runs. Those cases include touching or penetrating starts, a level capsule, leaving the face during the sweep, and two or more outside slabs.

This is not a reuse of last frame's hit. It needs no per-character state, nothing in snapshots and no invalidation. The probe still gathers its region, so the gather happens no matter what. The full sweep needed about 2 distance calls per ground hit, and the closed form replaces them with three quaternion rotations and a few multiplies.

### Correctness bounds

- Over 20,000 random box, capsule and sphere sweeps, 14,067 were decided: 8,944 hits and 5,123 misses. Every decided case agreed with `Narrow.CastShape` on hit or miss. The largest differences were 5.2e-7 m along the sweep, 1.4e-6 in `1 − n·n'` and 2.2e-5 m in the contact point. The boxes include rotated, bevelled, axis-aligned and very flat ones, up to 200 m from the origin.
- One update from the same saved state, done 20 times in `Town` (100 characters), with the setting on and off: no character changed its grounded flag, and the largest position difference was 0. Snapping rounds both results to the same position. The runs do diverge over hundreds of frames, because the ground normal differs in its last bits, so `town-planar` has its own golden.
- Determinism: `town-planar` gives the same digests at 1 and 4 workers and with `DOTNET_EnableHWIntrinsic=0`. `PlanarGroundTests` checks shuffled batches on 4 contexts, a 4-thread update, rollback and resimulation, and 0 B on warm ticks.

### Results

`Py.Character.Bench ab N F planar` runs two worlds in one process, one with the setting off (A) and one with it on (B). Their frames alternate. It was pinned to one core (`taskset -c 2`) of the shared 4-core Xeon, with other workers busy, and the bench reports ns per character update.

| Characters | Rounds | A ns | B ns | B/A |
|---|---|---|---|---|
| 10,000, 60 frames per round | 5 | 1,056 to 1,101 | 981 to 1,029 | 0.912, 0.929, 0.935, 0.937, 0.941 |
| 10,000, 60 frames per round, another run | 6 | 1,354 to 1,562 | 1,264 to 1,455 | 0.919, 0.925, 0.931, 0.931, 0.931, 0.934 |
| 100,000, 20 frames per round | 3 | 1,147 to 1,281 | 1,071 to 1,239 | 0.918, 0.933, 0.967 |

An A/A run (both off) gave 0.990 to 1.005. In the bench scene, the closed form answers 86% of ground-probe box tests, almost all of them hits. The other 13% fall back to the sweep. The default path is unchanged: processes alternating main and this branch, `Py.Character.Bench 10000 120 1`, gave 9.98, 9.98, 10.01, 9.94 and 11.44 ms on main, against 10.16, 9.91, 10.05, 10.73 and 11.76 ms on the branch.

The earlier estimate of 20 to 30% assumed the probe also skipped a region gather. It cannot, because the movement casts need the same region in the same update. A temporary build that cast against the floor twice measured the floor sweep at 107 to 120 ns per update (0.93 floor sweeps per update), so 7% is close to the most this saves.

```sh
dotnet build py.slnx -c Release
taskset -c 2 dotnet benchmarks/Py.Character.Bench/bin/Release/net10.0/Py.Character.Bench.dll ab 10000 60 planar 1 6
taskset -c 2 dotnet benchmarks/Py.Character.Bench/bin/Release/net10.0/Py.Character.Bench.dll ab 100000 20 planar 1 3
```

## Region reuse across frames and the rigid-body step: measured, not changed, 22 December 2026

### Reusing a character's region across frames

A character's candidate list could be kept from one frame to the next with the same bits. Candidates are sorted by id in `CandidateBlocks.Pack`, and every query tests them again with `DynamicGrid.Accept`. So any kept list that is a superset of this frame's list gives identical hits. The list stays a superset while each body's bounds have moved less than the fat margin, minus the character's own movement. Proving that needs a drift bound: the largest change in any dynamic body's bounds since the list was gathered. That bound could be computed in the grid build.

Measured in the bench scene (`Py.Character.Bench`, after 60 warm frames, 60 frames sampled), the largest per-frame bounds displacement of any dynamic body was:

- 10,000 characters: median 0.25 m, range 0.18 to 0.71 m.
- 100,000 characters: median 0.46 m, range 0.22 to 1.09 m.

The median body moves 0.12 m per frame and the 95th percentile 0.165 m, so even a drift bound per grid cell grows by about 0.12 to 0.17 m per frame near a moving character. Add the character's own movement of about 0.12 m, and a kept list needs a fat margin of at least about 0.3 to 0.6 m to survive a single frame. The query-margin sweep in `character-query-margin` already measured what a fatter region costs: a 0.75 m margin is 6 to 9% slower than 0.1 m because every query carries more candidates. That is about as much as reuse would save (the whole gather is about 210 ns of a 1 µs update, run 1.17 times). In a moving crowd it does not pay. Where bodies are still it would, but resting characters already skip the work (`CharacterSystem.Rest`). No code was added.

### Rigid-body step, `solver 10000`, one worker

Laps from a `-p:PyPhases=true` build of main, settled ms per step (`taskset -c 2`, shared VM):

| Stage | persistent off, sleeping on (the bench default) | persistent off, `nosleep` | persistent on, `nosleep` |
|---|---:|---:|---:|
| step (settled) | 37.3 | 39.3 | 28.6 |
| narrow | 14.3 (38%) | 14.5 (37%) | 5.1 (18%) |
| solve | 9.3 (25%) | 12.2 (31%) | 10.9 (38%) |
| prepare | 4.6 (12%) | 5.0 (13%) | 5.2 (18%) |
| pairs | 3.1 (8%) | 3.1 (8%) | 3.5 (12%) |
| store warm | 2.5 (7%) | 1.1 (3%) | 1.1 (4%) |

The bench turns persistent contacts off, although they are the library default since PR 87. With them on and sleeping on (`solver 10000 persist`), the pile sleeps completely and a settled step takes 2.0 ms. Persistent contacts reuse 97.3% of the manifolds there. So "skip settled islands" is already what the default does. In the bench default the pile is one island in which 9,056 of 10,000 boxes keep sliding at 2 to 6 cm/s, so no island can be skipped without changing results. Once narrowphase is reused, the contact solve is the largest stage: 10.9 ms for 81,300 points: about 134 ns per point per step, or 34 ns per point for each of the 4 substeps. It already runs 4-lane SoA blocks in `Vector128`. The earlier 8-wide attempt was slower (see `core/perf`). No same-bits change was tried in this pass.

## Long ropes in blocks, 22 December 2026

A joint group is solved in index order on one worker, so one long rope used to stay on one worker. Now a group of 128 joints or more is cut into blocks of 32 consecutive joints. The blocks are coloured greedily so that no two blocks of a colour write the same body (a rope gets two colours), and each colour is one stage: stage 0 holds every small group and the first colour's blocks, stage 1 the next colour's, with a barrier between stages. Blocks of a stage are spread over the workers and fed to the ball-joint lanes like groups. The block plan depends only on the scene, and it is used on every worker count, one included (also on netstandard2.1), so a long rope gives the same bits on any worker count.

This changes the results of groups of 128 joints or more against main: their joints are no longer solved strictly in index order (inside a block they are). Groups under 128 joints keep main's bits, and so do all goldens (byte-identical on 1 and 4 workers) and the 50-chain bench (`7E4B866A7FC20468`). How well a rope holds is unchanged within the printed precision: a free-hanging rope of 1,000 links after 600 ticks has a worst gap of 26.15 cm and a mean gap of 10.57 cm on both main and the branch, 200 links 5.06 and 1.86 cm on both, two ropes of 400 links 10.34 and 4.09 cm on both. Up to 8 colours are tried; a group that needs more stays one unit, in index order.

`ParallelJointTests` runs a 300-link rope with a hinge weight and six short fixed chains on 1, 2, 4 and a changing worker count, lanes and scalar, and gets the same digest every tick; putting all blocks in one stage makes it fail. `AHangingRopeOfAThousandLinksHolds` checks the gaps above.

`dotnet run -c Release --project benchmarks/Py.Bench -- chains hang free chains=<n> links=<n>` (new options: `hang` starts the links straight down, `free` drops the ground). Same VM, main `9811e99` (groups and ball-joint lanes) against this branch, two alternating rounds of one run each, median ms:

| Scene | main 1 worker | branch 1 worker | main 4 workers | branch 4 workers |
|---|---|---|---|---|
| 1 rope of 1,000 links | 2.069, 2.067 | 0.892, 0.834 | 2.318, 2.361 | 0.518, 0.503 |
| 1 rope of 200 links | 0.410, 0.429 | 0.439, 0.415 | 0.502, 0.508 | 0.240, 0.250 |
| 2 ropes of 400 links | 1.636, 1.644 | 0.613, 0.588 | 1.147, 1.151 | 0.607, 0.597 |
| 50 chains of 20 (unchanged path) | 1.160, 1.198 | 1.158, 1.189 | 0.576, 0.578 | 0.561, 0.580 |

On one worker the gain is the ball-joint lanes, which can now take four blocks of one rope at a time (on main a single rope is one group, so the lanes never fill). Four workers add the rest. Two ropes of 400 links stay at about 0.6 ms on four workers: each of the two stages has only 13 blocks, and there are two barriers per pass.

One worker with the lanes off (scalar joints, or no SIMD) used to skip the joint plan. It now runs the group search every step once 128 joints are active, because a coloured group must give the same bits there as on many workers. On 1,000 separate one-joint chains with SIMD off that costs about 6% of the step (median of 7 paired runs). With more workers or the lanes on, main already ran the same search.

## One pool for py, Gi and tl, 22 December 2026

A game frame runs py, Gi `Process` pieces (Gi PR #215), tl and bond on the same cores. Until now py's step held its own team for the whole step: `Step(workers)` woke py's own threads, and `Open`/`Join` blocked every joined thread until the step ended. A host that also ran Gi or tl on its own threads had to pick between running them one after the other (py's serial phases leave the other cores idle) and running them at once (more threads than cores, which py measured as up to 1.9x slower, see "Barrier: short spin, then park" below).

`World.Help(World* world)` lets any thread give py one piece of work and leave. It claims one free worker id of the phase that is open now, runs that id's range, and returns at once: 1 if it ran a piece, 0 if a step is open but nothing is free right now (py is in a serial part, or every id of the phase is taken), and -1 if no step is open (never opened, already finished, or the world never stepped). It never waits on a barrier, never sleeps and allocates nothing. The leader still runs every id that nobody claimed, so a step never depends on a helper showing up, staying or coming back.

### Why the bits stay the same

Every phase of the step is split into `Workers` ids, fixed when the step is opened. Id `k` always runs the same range, `Count * k / Workers` to `Count * (k + 1) / Workers` (or takes pieces from a shared counter, for the tree and bullet pieces, whose output does not depend on the thread), and writes only into `Scratch[k]` or its own part of the output. The leader merges the per-id results in id order after the phase. One compare-exchange on the phase's 64-bit mask hands each id to exactly one thread, and the leader does not move on until every claimed id has reported back. `Help` calls the same `StepShared.Run(s, phase, id)` as the leader, `Join` and py's own threads, so a helper changes which thread runs an id and nothing else. That is why `StepHelpTests.HelpersAtRandomGiveTheSameBits` (0 to 8 helper threads that call `Help` in bursts with random spins, yields and 1 ms sleeps between them, while every tick picks a worker count from 1 to 64 and leads through `Open`/`Join`, `Step(workers)` or `Open` with a second `Join`, and digests through `Digest()` or `Digest(workers)`, which the helpers also help) gets the single-thread digest on every tick.

Two small changes make a call at any time safe:

- `Open` used to clear the whole team (`Team = default`), so for a moment the claim mask read 0 and a thread calling in could have taken id 0 of the previous step's last phase. `Open` now marks every id taken first and then resets the counters; the mask only ever opens inside a phase. A new world's team starts closed with every id taken, and the shared block is filled before its pointer is published.
- `Close` marks every id taken too. After a step that threw, a helper can no longer pick up the rest of the abandoned phase.

A helper that arrives late to one step may take an id of the next step's phase: that is a correct piece of the step that is open, and the leader waits for it as for any other.

Tests (`tests/Py.Tests/StepHelpTests.cs`): random helpers as above with 0, 1, 2, 3, 5 and 8 threads; helpers that each run 1 to 3 pieces and then leave for good never hold a step (4 helpers on 4 ids, 8 on 64, 3 on 2, 60 ticks each, digests equal); `Help` returns -1 before a world first steps, after `Step()`, `Step(4)` and a finished `Join`, and 0 while a step is open (also with 1 worker, where every phase runs on the leader); 0 B allocated on the helper thread and on the leader over 40 warm steps, and no native memory kept.

### Sharing one pool

The host owns `cores - 1` threads (one core stays for the main thread and rendering). For each frame:

1. One pool thread opens py and leads it: `World.Open(world, poolSize)` then `World.Join(world)`. Open py before the other threads start polling, so that 0 means "come back" and -1 means "py is done".
2. Every other pool thread loops: `Help` py first, because py's step is usually the longest chain in the frame; when `Help` returns 0, run one piece of other work instead (a Gi `ProcessPiece`, a tl chunk, a Bond.Bind range); when nothing else is left, pause briefly and try py again; stop when `Help` returns -1 and nothing else is left.
3. The leader joins the other work once `Join` returns.

```csharp
for (int idle = 0; ; idle++)
{
    int r = World.Help(world);
    if (r > 0 || TakeOtherPiece())
    {
        idle = 0;
        continue;
    }
    if (r < 0) return;
    if (idle < 64) Thread.SpinWait(16);
    else Thread.Yield();
}
```

Gi (#215) already has this shape: `World.BeginProcess(world, pieces)` once on one thread, `World.ProcessPiece(world, piece)` from any threads for each piece in any order (hand them out with an atomic counter), then `World.FinishProcess(world)` once after the last piece. tl's `TlWorkers` still starts its own threads; until it takes a host runner (planned as a `TlWorkers` constructor that takes the host's chunk runner), give tl `new TlWorkers(1)` and run its tick as one piece of the frame, so it does not add threads beside the pool. Gi `Process(f)` is only read by frame f+1, so its pieces can also fill py's serial phases of the next frame.

Rules:

- Keep one pool. py's own threads (`Step(workers)`), tl's and the host's together must not outnumber the cores.
- `Help` takes one id at a time and gives the thread back after it, so a piece of other work should be short (Gi uses about 8 pieces per worker); a long piece taken while py waits on its next phase delays the step by up to that piece.
- Read, change, restore or dispose the world only after every `Help` call on it has returned, as for `Join`. After a step that threw, wait for helpers that were inside a piece before you restore and reopen.
- In .NET an exception inside a helped piece reaches the caller of `Help` and the leader's `Join` throws as before. Under Burst it ends the program, as for any Burst job.
- In Unity, `PyJobs.ScheduleStep` still lends job threads for the whole step. A host scheduler can instead schedule one job that leads (`Open`, `Join`) and an `IJobParallelFor` whose jobs run the loop above over py and its own Burst pieces.

### Measured

`benchmarks/Py.SharedPool.Bench`: a 4,000-box pile with ball joints, 90 steps in, restored from a snapshot before every frame so that each frame steps the same state (the digest is checked on every frame), plus a synthetic job set of 32 integer pieces, about 2.2 ms on one thread, standing in for Gi and tl pieces (the job results are checked on every frame too). Five ways to run a frame on `workers` threads, interleaved: each round runs every mode for 30 frames, in a different order each round, 6 rounds; medians over the 180 frames of each mode:

- separate pools, py then jobs: `world.Step(workers)` on py's own threads, then the jobs on a pool of `workers` threads;
- separate pools, at the same time: the jobs on their own `workers` threads while py steps on its own (twice as many threads as workers);
- one pool, `World.Help`: one pool of `workers` threads, as in the loop above;
- py alone on its own pool, and py alone on one pool with `World.Help` (no jobs), to compare the two ways of stepping.

The busy column adds one thread that spins for the whole run (a core taken by something else). This VM's 4 cores were shared with other agents' builds and tests during every run (load average about 4), with no cores reserved, so treat these as indicative. Two runs of each case, a few minutes apart:

| Workers, busy threads | py then jobs | at the same time | one pool, Help | py alone, own pool | py alone, Help |
|---|---|---|---|---|---|
| 4, 0 | 3.58, 3.74 | 3.29, 3.41 | **3.12, 3.17** | 2.89, 3.05 | 2.91, 2.93 |
| 4, 1 | 4.22, 4.36 | 4.17, 4.30 | 4.16, 4.31 | 3.12, 3.23 | 3.23, 3.24 |
| 3, 0 | 3.41, 3.36 | 3.16, 3.08 | **3.00, 2.98** | 2.63, 2.60 | 2.65, 2.64 |
| 3, 1 | 4.60, 4.38 | 4.30, 3.83 | **3.71, 3.61** | 3.61, 3.47 | 3.61, 3.41 |

- With free cores, the shared pool finishes py plus 2.2 core-ms of jobs in 0.1 to 0.4 ms more than py alone: most of the job set runs in py's serial phases and in the gaps of its phases. Against today's two pools it is 11 to 15 % faster than one after the other and 3 to 7 % faster than both at once.
- With a busy core and 3 workers (3 + 1 threads on 4 cores), the shared pool is 6 to 14 % faster than two pools at once and 18 to 19 % faster than one after the other, and close to py alone.
- With a busy core and 4 workers (5 threads on 4 cores, plus the other agents), every way is oversubscribed and all three land within noise of each other. Size the pool to the cores that are really free.
- py alone steps as fast through `Help` as through its own threads (within noise in every case), so a host loses nothing by moving py onto its pool.

Run it with `dotnet run -c Release --project benchmarks/Py.SharedPool.Bench -- --workers 4 --busy 0` (also `--boxes`, `--rounds`, `--frames`, `--job-us`, `--pieces`).

## Contact solve against a C baseline, 22 December 2026

`benchmarks/c-baseline/solve.c` is the 8-wide contact solve (`ContactSolver.WarmStartWide` and `SolveWide`: gathers, 4x4 transposes, friction, normal, masked scatters) written in C with AVX intrinsics, operation for operation in the C# order, no FMA (`-ffp-contract=off`). `dotnet run -c Release --project benchmarks/Py.Bench -- solve-corpus N file` drops N boxes (sleeping off, library defaults otherwise), steps 240 ticks, writes the colour table, the soft parameters, the 64-byte body states and the contact blocks, runs one warm start, solve and relax over the regular colours in C#, writes the result, then times that trio (median of 21 after 250 warm-up runs). `benchmarks/c-baseline/solve.sh file` builds the C file with gcc and clang (`-O3 -march=native -ffp-contract=off -fno-math-errno`), runs the same trio from the same input, checks that every state and block byte equals the C# output, and times it the same way.

Every run printed `bits equal to C#` for gcc 13 and clang 18 at 1,000 and 10,000 boxes. Times, one core (`taskset -c 2`) of the shared 4-core Xeon VM with a load of 4 to 5 from other agents, processes alternated C#, C# with the `perf/solve-registers` kernel, gcc, clang; ms for one warm start plus solve plus relax:

| boxes (manifolds) | C# main | C# `perf/solve-registers` | gcc | clang |
|---|---|---|---|---|
| 1,000 (2,626), 8 rounds | 0.151 to 0.235 (four near 0.16, four near 0.22) | 0.145 to 0.222 (five near 0.15) | 0.134 to 0.191 (six at 0.134 to 0.138) | 0.129 to 0.217 (five at 0.129 to 0.134) |
| 10,000 (27,275), 4 rounds | 2.265 to 2.491 | 2.263 to 2.787 | 2.169 to 2.381 | 2.107 to 2.287 |

- Best against best, C# is 13 % behind clang at 1,000 boxes (57 against 50 ns per manifold for the three passes) and 7 % behind at 10,000 (83 against 77 ns), where the 8 MB of blocks stream from L3 and both are memory-bound. The JIT is not the 5x gap; it is a 7 to 15 % gap on this kernel, like the cast kernels (5 to 19 %).
- The C# process lands in one of two modes, about 0.15 or about 0.22 ms at 1,000 boxes, and stays there; gcc and clang do not. What makes the bad mode is not pinned down (stack padding of 0 to 48 bytes in front of the call did not decide it); it costs C# more than the JIT's code quality does. Compare C# runs over several processes.
- At 1,000 boxes everything is in L2 and the C build is the floor for this code, about 50 ns per manifold for the three passes; a bigger speedup needs less work per point (or fewer passes), not better code generation.

## Contact solve without spilled velocities, 22 December 2026

`SolveWide` (the 8-wide AVX contact solve, the hottest kernel of a rigid step) ran out of the JIT's inlining budget: its Tier1 code called `ScatterY` and `Vector128.Store` as functions, and because `ScatterY` takes the velocities by reference, `wA`, `vB` and `wB` lived on the stack for the whole block, so every point loaded and stored nine vectors (`DOTNET_JitDisasm`: a 1,352-byte frame, three `ScatterY` calls and two `Vector128.Store` calls per block). It is now one method per block, `SolveBlockWide`, written with plain vector locals and no small helpers, so everything inlines. Three more things keep the friction loop free of stack traffic: the inverse inertia and the first tangent are read from the block at each use (memory operands), the second tangent, the angular positions and the soft rates sit in a 32-byte aligned scratch, and the anchors are loaded again after the impulse stores. The friction clamp tests `l2 > mf` once as `GreaterThan` and once as `LessThan`, because with one shared mask the JIT spilled `mf` to the stack to feed a VEX compare from a register above 15. Every lane does the scalar code's operations in the same order, no FMA.

Bits: all seven goldens are byte-identical to main at `-w 1`, `-w 4` and with `DOTNET_EnableHWIntrinsic=0`; `EightWideFourWideAndScalarContactSolversGiveTheSameBits` passes; two worlds stepped side by side with the old and the new kernel print the same digests (`65CA2907805109A8` for 10,000 boxes without sleeping, `9E5B3C9D419AFCC3` with persistent contacts).

Speed, one worker pinned to one core on the shared 4-core VM (load 4 to 11 from other agents), the old and the new kernel alternated inside one process on the same world (`stages N nosleep`, warm start plus solve plus relax, median of 21, new/old):

| boxes | new / old, rounds |
|---|---|
| 1,000 | 0.877, 0.892, 0.935, 0.937 |
| 10,000 | 0.934, 0.943, 0.965, 0.947 |
| 50,000 | 0.969, 0.938 |

Whole steps, two worlds stepped alternately in one process, settled (last 60 of 300 ticks), 10,000 boxes: 0.977 and 0.986 with persistent contacts and sleeping off (solve is 38 % of that step), 1.000 and 1.020 with persistent contacts off. So about 5 % off the solve phase and 1 to 2 % off a step.

Found on the way: the same binary lands at about 0.15 or about 0.23 ms for the 1,000-box solve from one process to the next (main and this branch alike; a gcc build of the same kernel stays near 0.13 ms), and it moved when unrelated code changed its stack frame. Stack padding of 0 to 48 bytes in front of the solver did not decide it, so it is not just the frame's alignment; layout effects (4K aliasing between stack slots and block stores, code placement) are the suspects. Bench numbers for this kernel need several processes.

Tried and dropped (bit-identical, slower):

- Two blocks at once as `Vector512` (16 lanes, pairs of blocks with the same point count): 5 to 40 % slower. The solve is not latency-bound on one block's chain as expected; every field needs a 256-to-512 insert, and 512-bit math has two ports against three for 256-bit.
- Skipping the friction square root and divide when no lane clamps: 80 % of friction points in the sliding pile have a clamped lane, and the branch made the loop slower.
- Splitting the block into separate friction and normal methods that hand the velocities over by reference: everything inlined, but the hand-over cost more than it saved.

## Ball joints four at a time, 22 December 2026

Plain ball joints (no cone-twist limit, no drive) are now solved four at a time with `Vector128`, one joint from each of four joint groups per lane, in `JointLanes`. A lane that finishes its group takes the next group of the worker's range, and any step where one of the four joints is of another type runs those four on the scalar path. Each group still meets its joints in index order, every lane does the scalar code's operations in the same order with no FMA (negation flips the sign bit, the inverse keeps the `|det| < 1e-30` cut), and static, sleeping and kinematic sides are never written, so the bits are those of the scalar path and of main. With lanes on (`net10.0` with SSE or AdvSimd) the groups are planned on one worker too, once there are 64 active joints in at least four groups; the netstandard2.1 build keeps the scalar loop.

`ParallelJointTests.BallLanesGiveTheScalarBits` compares lanes against the scalar path (`World.ScalarJoints`) every tick on 1 and 4 workers, on 23 three-dimensional chains of 3 to 21 links (one hung from a moving kinematic body) and on the mixed rigs; reversing the sum order inside the lanes' matrix product makes it fail. The rigs still end on main's digest on 1 and 4 workers, the goldens are byte-identical on 1 and 4 workers, and the chain bench prints main's digest on every worker count.

Chain bench, same VM and method as in "Joints on the workers" below, `98b1ab3` (main with the groups) against this branch, three alternating rounds, median ms:

| Workers | before (3 rounds) | after (3 rounds) | median |
|---|---|---|---|
| 1 | 2.329, 2.337, 2.456 | 1.111, 1.051, 1.157 | 2.34 to 1.11 (−53 %) |
| 2 | 1.403, 1.382, 1.397 | 0.749, 0.775, 0.803 | 1.40 to 0.78 (−45 %) |
| 3 | 1.049, 1.018, 1.058 | 0.611, 0.616, 0.624 | 1.05 to 0.62 (−41 %) |
| 4 | 0.887, 0.864, 0.878 | 0.570, 0.543, 0.561 | 0.88 to 0.56 (−36 %) |

From the first measurement in this file (`e6faa30`, 3.13 ms on 1 worker and 3.47 ms on 4) that is about 2.8x on one worker and 6.2x on four, measured in different windows. Before the lanes, stopwatches around the joint passes put them at 69 % of a one-worker chain step (warm start 0.14 ms, solve 0.74, relax 0.75 of 2.35). 0 B warm.
## Tall stacks, 22 December 2026

Without sleeping, a tower of 20 unit boxes (1 kg) on a static ground ended with its top box 4.5 m to the side and 0.72 m lower after 600 ticks; with sleeping on it stood (13 mm). Friction and persistent contacts are not the cause (persistent contacts off is worse, 6.9 m).

Cause: a soft contact point is a spring of stiffness `m_n * omega^2`, where `m_n` is the point's effective mass (0.125 kg for a corner of two unit boxes) and omega comes from `ContactHertz` (30 Hz). Its steady sag is load over that stiffness, about 10 mm per interface at the bottom of the tower, and its tilt stiffness does not grow with the load. A column of such springs is an Euler buckling problem: a 20 box column is unstable at 30 Hz, marginal at 45 Hz and stable at 60 Hz; 30 boxes are unstable even at 60 Hz. The measured runs match this model at every point tried.

Contacts cannot simply be stiffer at 4 substeps: at 60 Hz (the quarter-rate cap) the 20 box tower stands but the 465 box pyramid and the 1,000 box pile keep jittering at 0.1 to 0.4 m/s and never sleep. Scaling each contact's stiffness by its warm-started load, capped at the same rate, has the same result. Stiffness works only when the substep rate rises with it, so `ContactHertz` at 0 now means 30 Hz or an eighth of the substep rate, whichever is higher (60 Hz at 8 substeps), still capped at a quarter of it. Every substep count up to 4 gives the same bits as before. An explicit `ContactHertz` is kept as set.

600 ticks at 60 Hz, sleeping off unless noted, 1 worker (1 and 4 workers give the same bits):

| Scene | 4 iterations (default, unchanged) | 8 iterations |
| --- | ---: | ---: |
| Tower of 20, top box sideways / lower | 4.51 m / 0.72 m | 0.004 m / 0.027 m |
| Tower of 25 | 0.31 m / 0.17 m | 0.015 m / 0.042 m |
| Tower of 20, sleeping on | 0.013 m / 0.106 m | 0.003 m / 0.028 m |
| Pyramid of 465, sleeping on, top box moved | 0.075 m, asleep | 0.016 m, asleep |
| Pile of 1,000 boxes, sleeping on, all asleep at tick | 106 | 119 |
| 10 kg box on two 1 kg boxes, lower interface sag | 56 mm | 14 mm |

Before this change 8 iterations alone left the 20 box tower 1.6 m to the side, because contacts stayed at 30 Hz.

Cost of 8 iterations on a shared 4-core Linux box (.NET 10), 300 ticks of the falling pile, sleeping off, settled step: 10,000 boxes 30.4 against 39.6 ms on 1 worker and 12.6 against 17.1 ms on 4. Sleeping scenes cost the same once asleep. The default stays at 4 iterations; set `SolverIterations = 8` for tall stacks.

The change itself adds one `M.Max` per step. `solver 1000 10000` (default settings) gave the same digests on main and this branch, and settled medians within run-to-run noise (1,000 boxes 2.87 to 3.36 ms main against 2.91 to 2.92 ms branch on 1 worker; 10,000 boxes 34.5 to 39.6 against 35.9 to 36.7 ms).

## Character casts against a C baseline, 22 December 2026

The question was whether py runs several times slower than the same code written in C. For the hottest kernel, the capsule sweep against boxes and against other capsules, it does not. The C# code and a C port of the same math take about the same time and return the same bits.

### What was built

- `Py.Character.Bench cast-corpus [characters] [frames] [file]` runs the character scene, then for each character casts its capsule down by its snap distance and along its velocity against every sphere, capsule and box within reach. It times `Narrow.CastConvex` on those casts and writes inputs and outputs to a file.
- `benchmarks/c-baseline` holds a C port of `CastRoundBox`, `CastRoundRound` and every helper they call (`SweptMissesBox`, `CapsuleBoxLocal`, `SphereBoxLocal`, `ClipSegmentBox`, `SegmentBoxClosest`, `BoxEdges`, `SegmentSegment`, `CapsuleBoxDeep` and the closed forms). It keeps the operation order and uses `-ffp-contract=off`, so it has no FMA. `run.sh file` builds it with gcc and clang at `-O3 -march=native`, checks every output bit against the C# result and times the same loop.

Both programs replay the casts five times per round and keep the best of 15 rounds. Rounds alternated C#, gcc and clang on one pinned core (`taskset -c 2`) of the shared 4-core Xeon VM at 2.3 GHz, .NET 10.0.16, gcc 13.3 and clang 18.1.

### Results

56,205 scene casts from 10,000 characters after 60 frames: 24,999 against boxes, 31,206 round against round and 12,438 hits. No output bit differed between C# and either C build.

| Round | C#, all | gcc, all | clang, all | C#, capsule–box | gcc, capsule–box | clang, capsule–box | C#, round–round | gcc, round–round | clang, round–round |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 47.3 | 45.4 | 47.8 | 87.2 | 80.6 | 78.0 | 37.6 | 36.9 | 47.6 |
| 2 | 54.1 | 47.8 | 47.2 | 93.9 | 84.6 | 79.9 | 42.5 | 43.0 | 41.1 |
| 3 | 46.8 | 44.7 | 43.7 | 81.9 | 76.5 | 68.8 | 31.7 | 32.5 | 37.7 |

Times are ns per cast. The capsule–box sweep in C# takes 5 to 19% longer than in C. The round–round sweep takes the same time. A second corpus of 400,000 casts was recorded from inside the update with a temporary hook. That hook is not in this change. On it, all three builds agreed bit for bit. They took 89 to 130 ns per cast, depending on the round, with no consistent leader.

The JIT emits similar amounts of code. Tier-1 `CastRoundBox` is 4,321 bytes and `CapsuleBoxLocal` is 772 bytes. gcc emits 6,368 bytes for `cast_round_box` with those helpers inlined. `SegmentBoxClosest` is 3,725 bytes in C# and 3,008 bytes in C.

The casts also do little redundant work. On the recorded corpus, a capsule–box hit makes 2.04 distance calls on average, and a round–round hit makes 2.22. Of the 73,005 capsule–box misses, 56,964 are rejected before any distance call. Exact time of impact would save at most about one distance call per hit, and it would change the output bits.

### Where a character update goes

`phases 10000 120` on one core, uninstrumented `UpdateCharacter` 990 ns:

| Stage | ns per character | Share |
|---|---:|---:|
| Grounding: region gather, down cast, ground test | 444 | 40% |
| Movement and decollision: collide-and-slide casts, overlap fix, hit dynamics | 414 | 37% |
| Future slope rays | 85 | 8% |
| Stateful hits | 77 | 7% |
| Control velocity | 51 | 5% |
| Everything else | 46 | 4% |

A temporary counter build of the same scene gave the work inside the queries. Its numbers carry timer error of a few ns each:

| Work per update | Calls | ns per call | ns per update | C floor |
|---|---:|---:|---:|---|
| Region gather: cached static region | 1.19 | 43 | 51 | not ported |
| Region gather: dynamic grid, 2.4 candidates | 1.19 | 108 | 129 | not ported |
| Candidate sort and SoA pack | 1.19 | 28 | 33 | not ported |
| Capsule–box sweep kernel | 1.44 | 70 to 120 | 100 to 170 | 69 to 85 ns per call |
| Round–round sweep kernel | 0.64 | 32 to 70 | 20 to 45 | 33 to 48 ns per call |
| Ray kernel | 1.06 | 37 | 39 | not ported |

The kernels and gathers account for about half of the update. The remaining half is character logic spread over many small functions, and no single function exceeds 8% of the update. The JIT code is close to C where C could be measured, so a whole C rewrite should not make the update five times faster. That conclusion extends the kernel measurements to code that was not ported.

### Memory per character

Columns in `CharacterSystem` hold 920 bytes per character with the default 8 stateful hits: `CharacterState` 156, `CharacterProperties` 32, `CharacterCollider` 16, `StoredCharacterData` 32, `CharacterRestState` 48, 8 × `StatefulHit` 68 = 544, `StaticRegion` 32 plus 32 bytes of ids, `DeferredRange` 12, and 16 bytes of body indexes and hit counts. Its world body adds `Body` 80, `Aabb` 24 and `Motion` 96 plus force and grid columns. That puts a character at about 1.2 KB, or about 120 MB for 100,000 characters. Stateful hits are the largest part. `CharacterSystem.Create(capacity, statefulCapacity)` already takes a smaller capacity. A character that touches more bodies than the capacity reports only the first ones, so changing it can change hit events.

### Rigid bodies

On the same VM, `Py.Bench solver 10000` settled at 29.9 ms per step on one worker (digest `74228CCD738E91B2`, 0 B allocated). The per-phase split and the limits are in the solver passes below. This pass made no rigid-body change.

### Reproduce

```sh
dotnet build py.slnx -c Release
taskset -c 2 dotnet benchmarks/Py.Character.Bench/bin/Release/net10.0/Py.Character.Bench.dll cast-corpus 10000 60 /tmp/cast-corpus.bin
taskset -c 2 benchmarks/c-baseline/run.sh /tmp/cast-corpus.bin
taskset -c 2 dotnet benchmarks/Py.Character.Bench/bin/Release/net10.0/Py.Character.Bench.dll phases 10000 120
```

## Joints on the workers, 21 December 2026

Joints used to be solved on the calling thread in index order, three passes per substep (warm start, solve, relax), while contacts ran on the workers by graph colour. The 50 ball-joint chains of the Unity head to head (no contacts, sleeping off) therefore got slower with more workers. Now each step splits the active joints into groups that share a moving body (a union-find over solver slots, so a group is a chain, a ragdoll or a vehicle), lists the groups one after another with each group's joints in index order, and cuts that list into one range per worker at group boundaries. Each worker solves its range in index order, with a barrier per pass.

The results are main's bits on any worker count. Every moving body meets its joints in the same order as before, and no two workers touch the same moving body. Static, sleeping and kinematic sides are read from a private copy and never written: main wrote `V - p * 0` back to them, which changes at most the sign of a zero. The goldens (`pile`, `pile-persist`, `crowd`, `town`, `town-rest`, `cars`, `soak`) are byte-identical on 1 and 4 workers, the chain bench prints main's digest on 1 to 4 workers, and `ParallelJointTests` checks 240 ticks of every joint type (ball, ball drive, cone-twist, hinge with limits, motor and servo, fixed, prismatic with limits, motor and drive, distance, rope, DOF), anchored to the world, a static body and a moving kinematic body, with contacts, breaking joints, a removed body, a joint added between two chains and a disabled joint. Those runs give the same digest every tick on 1, 2, 3, 4 and a changing worker count, with and without sleeping, and end on the digest main gives.

Fewer than 64 active joints or one group keep the old single-thread loop, and so does one worker unless the ball-joint lanes apply or a group has 128 joints or more (see the sections above).

Same shared 4-core Xeon VM (2.10 GHz, AVX-512, .NET 10, load 2 to 4). Main is `e6faa30` built in a separate worktree with the same bench source; main and the branch ran alternately, three rounds each of three 600-tick runs. Median step, ms:

| Workers | main (3 rounds) | branch (3 rounds) | median, main to branch |
|---|---|---|---|
| 1 | 3.096, 3.141, 3.132 | 2.400, 2.429, 2.518 | 3.13 to 2.43 (−22 %) |
| 2 | 3.199, 3.294, 3.416 | 1.433, 1.468, 1.788 | 3.29 to 1.47 (−55 %) |
| 3 | 3.252, 3.366, 3.365 | 1.062, 1.109, 1.102 | 3.37 to 1.10 (−67 %) |
| 4 | 3.344, 3.647, 3.469 | 0.928, 1.045, 0.909 | 3.47 to 0.93 (−73 %) |

Worst joint gap 4.12 cm and mean gap at the end 3.2 mm in every run, as on main (the Unity bench measured the same 4.1 cm and 3 mm). 0 B allocated in warm steps. The one-worker gain comes from the joint passes becoming static kernels over raw pointers (`World.WarmStartJointRange`, `World.SolveJointRange`) instead of instance loops that reload the world's buffers, and from folding the per-substep joint impulse totals into the relax pass. `perf` is not available on this VM (kernel 6.18 without matching tools), so there is no profile here.

```sh
dotnet run -c Release --project benchmarks/Py.Bench -- chains w=1,2,3,4
```

## Ray batches, world storage and vehicle prediction, 21 December 2026

The ray batch reuses the transformed convex shape when one static collider passes the common filter and the dynamic tree cannot contribute. A mixed batch still visits dynamic bodies. A lone static item goes through the same bounds, response and shape tests without a tree walk. Shape data, collision transitions, contacts, forces and vehicle columns reserve space as needed. Initial body columns round up to a multiple of 64 and can still grow.

The comparison ran on a Ryzen 5 8500G with .NET 10 Release on Linux x64. It used 12 alternating process pairs, one pinned core, tiered compilation off and the same drivers for `e663fe2` and `2046e88`. Times below are medians. The last column is the median within-pair change. Checksums matched, with zero managed bytes in each measured loop.

| Work per sample | Before | After | Time change |
| --- | ---: | ---: | ---: |
| Static ground, 32 rays per batch | 85.01 ns/ray | 32.26 ns/ray | −62.7% |
| Ground filter rejects 64 moving boxes | 95.67 ns/ray | 32.73 ns/ray | −66.0% |
| Dynamic hits | 187.40 ns/ray | 169.61 ns/ray | −9.9% |
| Mixed filters | 98.97 ns/ray | 78.87 ns/ray | −20.2% |
| Many static boxes | 160.75 ns/ray | 159.25 ns/ray | −0.8% |
| Create and step 256 idle spheres | 89.76 µs | 67.00 µs | −25.3% |
| Create and step 256 touching spheres | 324.53 µs | 271.36 µs | −16.6% |
| Warm step with 256 touching spheres | 94.62 µs | 94.29 µs | −0.6% |
| Eight cars, eight clients, median tick | 1,000.48 µs | 881.90 µs | −11.7% |
| Same workload, p99 tick | 1,781.82 µs | 1,620.66 µs | −9.8% |

Cold construction depends on the allocator. One 128-contact run took 12.5% longer after the last capacity change. Varying allocation order reversed that regression. Changing heap trimming in a control run removed most of the page faults. The library leaves process allocator settings alone. The 8- and 256-body warm steps changed by less than 1%.

For the eight-car simulation alone, Py native memory after 672 ticks fell from 93,048 to 69,632 bytes and the peak fell from 95,736 to 72,320. The default eight-client harness with a 128 KiB prediction slot retained 71,565,456 bytes, down from 71,776,200. Both returned to zero on disposal. This measures allocator requests and excludes process, driver and Unity memory. To reduce the prediction allocation further, see the opt-in history setting below.

Use `StaticRayBatchBench` and `SmallWorldBench` in `benchmarks/Py.Micro` for the fixtures. Ray timing used 100 warm-up batches and 18,000 measured batches per layout. The network driver uses 160 warm-up and 512 measured ticks with 5% loss and two ticks of jitter. Replay counts, entity traffic and state digests were identical.

```sh
export DOTNET_TieredCompilation=0
dotnet run -c Release --project benchmarks/Py.Micro -- --filter '*StaticRayBatchBench*' '*SmallWorldBench*'
dotnet run -c Release --project benchmarks/Py.Vehicles.Bench -- --net-loop 128
```

## Body removal and response changes, 21 December 2026

When you call `World.Remove`, Py clears pending inputs, forces, mass updates and cached contact data, detaches joints and wakes sleeping partners. The next event pass closes the old owner's overlap before reporting a new one even if the body ID has already been reused. A change from solid to trigger or back during contact also closes the old interaction and opens the new one. Keep an application-level generation with each replicated actor ID so you can distinguish the previous owner of a leave event.

This extra work is measurable. On a Linux x64 machine, eleven alternating Release pairs with 512 active contacts measured 63.9 ns to remove and revive an unrelated slot before the cleanup and 1,665 ns after it. A complete tick including removal of a linked body increased 3.32% in the paired comparison. The warm loop retained no new native blocks and allocated no managed bytes. `SlotRetirementBench` and `JointRetirementBench` reproduce the routines. The implementation scans active contacts and constraints on removal. A game with frequent mass despawns should measure that separately from normal ticks.

### Replay compatibility

Use the same simulation version on predicting clients and servers. The previous pile fixtures let a new body inherit a constraint from a removed body. Both pile digests first change at tick 300. In the soak scene two broken walls left stale gaps associated with the reused body slots. Only the world digests at ticks 128 and 600 change there. The subsystem digests agree at all 1,200 ticks. The four remaining fixtures stay identical. All seven scenarios matched on one and four workers in .NET, CoreCLR and a clean Linux x64 IL2CPP build. The first incremental IL2CPP build crashed during Burst static initialization. Moving the scratch Burst cache and player output aside and rebuilding fixed both subsequent launches.

## ECS character and vehicle ticks, 21 December 2026

Unity 7000.0.0a23 on Linux x64, Ryzen 5 8500G, four Unity job workers, Burst forced to compile synchronously, no graphics. The baseline is the controller and step systems in `3c7377e`. The candidate schedules input and output as chunk jobs, splits larger groups across workers, and applies the deferred writes in simulation order. Both use automatic Py worker selection in this table.

Times are microseconds. **Submit** ends when the three systems return to the caller. **Tick** includes waiting for all their jobs. Each cell shows the baseline and candidate medians. The change column uses the median of the ratios in matched trials, so it can differ from a ratio of the two medians.

| Characters | Cars | Submit | Tick | Tick change | p95 tick |
|---:|---:|---:|---:|---:|---:|
| 0 | 0 | 3.96 → 3.90 | 9.61 → 9.25 | −3.4% | 10.76 → 11.21 |
| 1 | 1 | 19.45 → 13.37 | 28.02 → 23.06 | −16.5% | 31.26 → 30.14 |
| 8 | 8 | 53.81 → 14.03 | 65.16 → 40.14 | −36.0% | 70.38 → 48.31 |
| 128 | 0 | 262.45 → 11.54 | 279.43 → 73.67 | −73.8% | 306.57 → 92.27 |
| 0 | 32 | 105.80 → 11.77 | 116.80 → 63.98 | −45.4% | 129.03 → 80.51 |
| 192 | 48 | 212.91 → 12.61 | 240.77 → 148.45 | −40.4% | 288.21 → 180.12 |
| 512 | 128 | 548.25 → 11.65 | 597.62 → 269.05 | −55.4% | 666.10 → 303.59 |

### How to check the controller timings

Run [MixedControllerChunksKeepInputsAndWheelState](../unity/com.iafahim.py/Py.Unity.Tests/PySetupSystemsTests.cs) in Play Mode with `-job-worker-count 4 -burst-force-sync-compilation`. It prints a `PY_CONTROL` line for each workload. To compare revisions use the same fixture in each, set the last case argument to 0 for automatic workers and use a floor half-width of 1600 metres for 512 runners. Alternate input directions and split each group between two archetypes. Warm 60 ticks and measure the next 120. Keep the measured window clear of structural edits.

For this comparison a temporary local package included the original systems, a scheduled single-range variant and the candidate. Each trial started in a fresh world. After discarding one warm trial per variant, rotate the order for nine trials in the same process. CPU affinity excluded logical CPUs 2 and 8. The 192/48 row pools two sets of nine pairs. Their individual paired tick changes were −59.9% and −38.0%. The other rows use nine pairs each. All final world digests matched and the calling thread allocated 0 managed bytes in the measured windows. A separate instrumented run found zero managed executions in 4,800 chunk and range calls. Disabling Burst put all 4,800 through the managed path.

A second 192/48 test moved runners 100 metres farther away to keep them off the road for 420 ticks. Over the last 360 ticks the paired reduction was 40.9%. With the original lane spacing a runner hits a car around tick 390, so the test for wheels turning forward no longer describes the scene. A separate replay checks the collision. Editor timings vary with other work on the machine. They exclude rendering and networking. The empty case had a slightly higher p95, and one early run under heavy load also regressed at the tail for one character and one car.

### Packing vehicle inputs

The Unity adapter validates the torque and gear ranges within each vehicle's own table before adding the offset into the shared array. It reserves each wheel column once for the car, then writes all its wheels. Wheel counts from 1 to 32 are tested together.

Against `0982bd9` on the same Linux machine, nine paired .NET 10 runs pinned to one logical CPU gathered 48 four-wheel cars 20,000 times per iteration, with tiered compilation off. The median fell from 49.86 to 40.21 ns per car. The median paired change was −18.5% in time, −15.4% in cycles and −13.5% in retired instructions. Cache and branch misses changed by +0.1% and +1.1%. The checks alone increased instructions by 13.5%. The improvement came from moving the capacity checks out of the wheel loop.

The separate BenchmarkDotNet short run measured 34.93 ns to gather and 11.99 ns to scatter per car with no managed allocations. This measures the compiled C# adapter against the Unity check assemblies. Use the Play Mode timings above for the complete ECS path.

```sh
dotnet run -c Release --project benchmarks/Py.Adapter.Bench -- --job short --filter '*VehicleBufferBench*'
```

## Multiplayer and world budgets, 21 December 2026

Start with the cost of the whole simulation. A faster queue, smaller history or cheaper setup does not scale every frame by the same factor. These are x64 .NET 10 Release numbers on Ryzen 5 8500G Linux PCs, with tiered compilation off. All measurements are specific to their workloads.

### Driving under delay and loss

[NetLoop](../benchmarks/Py.Vehicles.Bench/NetLoop.cs) drives eight cars in one authoritative simulation plus one predicted simulation per client. The local network simulator uses three ticks of latency, up to two more ticks of jitter and 5% loss in each direction. Each direction has 96 slots of 1,200 bytes. The test runs 160 ticks before timing 512 more. It includes resimulation, encoding, delivery and decoding. No socket, renderer or external transport runs in this test.

The baseline is 21939aa with the new benchmark driver. The updated runtime is the one shipped with this report. The comparison used nine alternating pairs pinned to CPU 5 on a second Linux machine. The tables give medians across runs. Percentage changes use the median of the paired ratios. The memory column counts live Py native bytes across server, clients and simulated links, including Py allocator headers. It excludes the managed heap, the harness packet pointer and process overhead.

| Clients | Median µs per tick, before → after | Paired time change | p99 µs, before → after | Native bytes, before → after | Native calls during timed ticks |
|---:|---:|---:|---:|---:|---:|
| 1 | 163.90 → 155.45 | −4.78% | 810.03 → 838.36 | 26,131,280 → 9,103,408 | 41 → 46 |
| 4 | 525.30 → 502.26 | −4.19% | 1,020.83 → 988.75 | 78,685,544 → 35,971,176 | 112 → 118 |
| 8 | 1,006.03 → 965.49 | −4.36% | 1,731.57 → 1,671.13 | 148,744,392 → 71,776,200 | 215 → 190 |

Each pair matched final server and client simulation digests, entity bytes and resimulation counts. With eight clients, the run replayed 32,570 ticks and emitted 1,167,950 bytes of entity packets. The timed thread allocated zero managed bytes. New peaks in contacts and solver scratch still caused native allocations. One-client p99 rose 3.54% in paired comparisons. A separate seven-pair run on a shared developer PC saw 4.12% fewer instructions across the three loops and greater timing variance.

### Tune the memory budget

Use the optional argument to `--net-loop` to set the per-tick prediction budget in KiB. The configured history is 64 ticks. Choose a budget that fits peak solver state as well as the initial vehicle state. The harness fails on any capture failure.

| Per-tick budget | Live native bytes at eight clients | Result for this trace |
|---:|---:|---|
| 128 KiB | 71,776,200 | Reference run |
| 32 KiB | 21,444,552 | Same digest |
| 16 KiB | 13,055,944 | Same digest |
| 8 KiB | 8,861,640 | Same digest |
| 4 KiB | — | Failed at one client with 621 capture failures |

Keep margin for new geometry, more bodies and harder impacts. These smaller budgets are configuration changes. The default benchmark remains 128 KiB.

### Replication setup

[NetMemory](../benchmarks/Py.Vehicles.Bench/NetMemory.cs) isolates constructor requests to the Py allocator after creating a vehicle simulation. It uses `Production`, 128 KiB per tick, a 50 m view and a 600-byte packet budget. Each of nine paired runs takes the median of 11 creates after three warm-ups. The client cost is for one client. Initialization times depend on allocator reuse and page faults.

| Cars / connected clients | Server native bytes, before → after | Server setup µs | Client native bytes, before → after | Client setup µs |
|---|---:|---:|---:|---:|
| 1 / 1 | 8,441,216 → 46,036 | 106.2 → 3.1 | 16,805,456 → 8,410,240 | 209.9 → 104.1 |
| 8 / 8 | 9,574,496 → 918,096 | 137.3 → 24.9 | 16,938,704 → 8,514,816 | 6,480.5 → 105.8 |
| 32 / 8 | 13,007,008 → 3,568,880 | 214.1 → 81.5 | 17,403,664 → 8,872,256 | 6,534.9 → 112.1 |

The one-car server needs about 1/183 of its former replication allocation. The advertised snapshot buffer shrank from 229,440 bytes to 327 for one car or 600 for eight or 32. This is a bound for the caller's buffer. Wire traffic stayed the same. Lifecycle mode skips unused channels. The other presets still support full joins.

### Smaller kernels and trade-offs

- In seven alternating pairs, the simulated NetLink queue got 1.41× faster for a single client, 1.69× for 64 bursty clients and 2.39× for 32 saturated clients. With 64 mostly idle links reserving 4,096 slots each, sparse traffic reached 320×. A 96-byte payload with 4,096 slots uses 622,784 bytes per link, up from 606,384 because of the index. At 1,200 bytes and 96 slots, each link fell from 133,808 to 120,000 bytes.
- In five pairs, tracking 4,096 ascending hitbox IDs changed append time from 741.72 to 6.66 ns per ID, lookup from 1,116.25 to 66.33 ns and reverse removal from 750.21 to 4.55 ns. At 64 IDs, append fell from 16.30 to 6.82 ns. Inserting in the middle still moves entries. This measures registration and lookup, excluding raycasts.
- Pooled target identity costs memory and some hit-test time. In seven pairs with 64 cars and 64 ticks, adding generation checks took cached shots from 143 to 152 ns, fresh interpolated shots from 1,537 to 1,548 ns and server setup from 1,213,008 to 1,229,904 native bytes. The two-argument pose history retains its original native storage. A vehicle's shot result now carries the target generation. Input packet layouts are unchanged.
- In five runs, saving and restoring 10,000 characters with 12,520 active contacts took 467.8 µs with dense snapshots and 135.5 µs with packed hits. Snapshot payload capacity fell from 12,845,056 to 5,046,272 bytes. Both profiles used zero managed bytes after warm-up. The packed representation is opt-in. It can grow as the peak contact count increases. Skipping unused slope work in movement also cut instructions by 1.69% across a separate 120-frame character run.

### World scratch and collision trees

Seven alternating pairs isolated world scratch changes at fixed scene capacity. The worlds matched digests. After 32 warm-up steps, the updated worlds made no more native allocations in these fixed-contact scenes. Warm timings use one worker unless indicated.

| Workload | Retained native bytes, before → after | Paired step time change |
|---|---:|---:|
| 128 empty worlds | 136,326,144 → 36,307,968 | −45.33% |
| 128 worlds, eight moving bodies, capacity 16 | 19,186,688 → 8,301,568 | −15.40% |
| 128 worlds, eight moving bodies, default capacity | 143,541,248 → 39,758,848 | −15.96% |
| Eight worlds, eight moving bodies out of 4,096 | 40,496,448 → 15,641,408 | −2.34% |
| Eight busy worlds, 511 moving bodies each | 9,532,352 → 6,790,080 | −1.10% |
| 32 small worlds, four workers | 13,680,080 → 2,693,888 | −17.83% |

A separate allocation trace found a short-lived task stack on every binary-to-wide tree conversion. Pending nodes now hold their own work links until their four source lanes are written. The regression case dropped from 150 native allocations to zero over 50 rebuilds. Seven alternating pairs measured 70.09 → 27.14 ns for eight items and 22.74 → 18.75 µs for 4,096. Across the four tree sizes, retired instructions dropped 22.22% and cycles dropped 24.86%. The x64 JIT emitted 1,139 bytes for the new collapse method versus 1,233 for the original entry point.

### Reproduce

Build in Release. On Linux pin repeated runs to the same idle core and alternate revisions. Check the digest, capture failures and memory counters alongside time. For a historical baseline, copy the benchmark drivers into a separate checkout while keeping its original runtime.

```sh
export DOTNET_TieredCompilation=0
dotnet run -c Release --project benchmarks/Py.Vehicles.Bench -- --net-loop 128
dotnet run -c Release --project benchmarks/Py.Vehicles.Bench -- --net-loop 16
dotnet run -c Release --project benchmarks/Py.Vehicles.Bench -- --net-memory
dotnet run -c Release --project benchmarks/Py.Character.Bench -- rollback 10000 400
dotnet run -c Release --project benchmarks/Py.Bench -- hitbox-ids
dotnet run -c Release --project benchmarks/Py.Bench -- memory default 128 384
dotnet run -c Release --project benchmarks/Py.Bench -- memory small 32 128 4
dotnet run -c Release --project benchmarks/Py.Micro -- --filter '*NetLinkBench*' '*LagGenerationBench*' '*WideBench.Collapse*'
```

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

Pluggable allocator: `PyMemory.SetAllocator(alloc, free)` takes `delegate* unmanaged[Cdecl]<nuint, nuint, void*>` (bytes, alignment) and `delegate* unmanaged[Cdecl]<void*, void>`, for a .NET host with its own allocator. The Unity package does not use it: its `Host/PyMemory.cs` calls `UnsafeUtility` directly. `Buf<T>`, `AlignedBuf<T>` and the step's shared block allocate through it; the default stays `Marshal.AllocHGlobal`. Each block carries a 16 B header (or the requested alignment, if larger) that records its free function, so the allocator can change while worlds are alive and every block still goes back to the allocator that made it. Cost: 65 ns for an alloc and free of 4 KB by default against 94 ns through a custom `NativeMemory.AlignedAlloc` pair (`AllocatorBench`); warm steps allocate nothing, so a step does not call it.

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

# Rewind pass (`core/rollback`)

Same shared VM (Xeon 2.10 GHz, 4 cores, AVX-512, .NET 10); other agents built and tested during every run (load average 4 to 12), so single-thread numbers move by about 10 % and 4-worker numbers by much more. Main is `origin/main` at c6d3dc7, built in a separate worktree with the same benchmark source; the two ran alternately.

Scenario: `dotnet run -c Release --project benchmarks/Py.Bench -- rewind n=<boxes> w=4`. A box pile with ball joints steps 60 ticks, is captured (A), steps 10 more and is captured again (B). Each repetition captures B, restores A, restores B and restores A on 4 workers, checking every restore's digest and that A resimulates to B bit for bit. Median of 30, ms.

| Boxes | Snapshot bytes | Capture | Restore 10 ticks back, main | Restore, branch, 1 thread | Restore, branch, 4 workers |
|---|---|---|---|---|---|
| 4,096 | 2,107,264 | 0.16 | 1.29 / 1.31 | 0.26 / 0.27 | 0.52 to 1.2 |
| 65,536 | 33,930,880 | 3.0 to 4.1 | 19.2 / 19.8 | 4.7 / 5.0 | 2.3 to 6.9 |
| 262,144 | 135,866,176 | 21 to 23 | 93.4 / 94.6 | 28.4 / 30.1 | 18.6 to 26.5 |

BenchmarkDotNet short job (`Py.Micro`, main then branch): `SnapshotBench.Restore` 15.3 to 3.1 us at 100 bodies and 919 to 212 us at 4,096 (restoring the state just captured); `StaticSnapshotBench.Restore` (4,096 boxes and 20,000 static posts) 1.45 to 0.64 ms; `RestBounds` 61 us and `RestoreRange` 134 us at 4,096; `RewindBench.RestoreBackAndForth` 0.42 ms at 4,096 and 9.1 ms at 65,536 against `CaptureTwice` 0.28 and 5.3 ms. All 0 B.

Where a 262,144-box restore goes on one thread (Stopwatch, quiet window, 9.8 ms capture): copy 11.5 ms, bounds of every alive dynamic body 4.1 ms, tree refit 1.7 ms. Before, the dynamic tree was rebuilt (about 70 ms at this size).

What changed:

- Restore refits the dynamic tree instead of rebuilding it when the snapshot's alive dynamic ids are the ids the tree holds. `Broadphase.RestBounds` computes the bounds and compares the ids with the tree's sorted id list in the same pass; it works on any range (each range starts at the lower bound of its first id), so `Restore(src, workers)` runs it on the pool after `World.RestoreRange` copies the segments there. The refit still rebuilds when the tree's cost passes 1.2x, like the step. The refit stays inside `Restore` rather than moving to the next step, because hosts query between restore and step (vehicle wheel casts run before `World.Step`) and a stale tree would miss bodies. After the refit the next step's start-of-step refit is skipped (bounds are already exact).
- The static tree was already kept when the static stamp matches; it is unchanged here.
- No result depends on the tree's shape any more, so keeping a refit tree is safe: `WakeAround` and `OverlapAabb` test each candidate's exact bounds (they used to take every item of an overlapping leaf).
- `World.Transitions` indexes the Enter and Leave events: `EventsBench` on a 49,152-box pile with every body reporting (about 68,000 events, about 400 of them transitions): scanning `Events` for non-Stay events 81 us, walking `Transitions` 0.45 us. Building the index adds one store per Enter or Leave event to the step.
- `Restore(src, workers)` on a 100-body world costs the pool's wake-up (about 0.27 ms under load), like `Capture(dst, workers)`: use 1 worker for small worlds.

# Scale pass 2 (`core/scale2`)

## Method

Same shared 4-core Xeon VM (2.10 GHz, AVX-512, software perf counters only, other agents building on it). Main is `origin/main` (1486f51) built in a separate worktree; main and the branch ran interleaved in the same window, three rounds each, and the load average is given with each table. Profiles: `perf record -e cpu-clock -g` with `DOTNET_PerfMapEnabled=1` and `perf inject -j`. Every run printed the same digests as main (50,000-box pile `388B16830CF9FF58`, 10,000-box pile `74228CCD738E91B2`, 1M agents `D1285CE0266B696C`), and `tools/Py.Golden` wrote byte-identical `pile`, `crowd`, `town` and `cars` files on 1 and 4 workers.

## Results

50,000 boxes, `solver 50000 w=4`, phases build (`-p:PyPhases=true`), load average 3 to 4.7, ms per step:

| | main | branch |
|---|---|---|
| settled | 80.0 / 82.3 / 85.4 | 76.1 / 69.4 / 75.4 |
| median step | 78.7 / 82.4 / 81.2 | 72.8 / 71.6 / 74.4 |
| pairs | 11.86 / 12.08 / 12.08 | 5.07 / 4.78 / 4.99 |
| pair merge and sort | 1.16 / 1.23 / 1.19 | 1.35 / 1.35 / 1.37 |
| narrowphase | 23.4 / 24.0 / 25.0 | 24.2 / 22.5 / 23.9 |

Pair stage alone on one thread (`stages 50000 pairs`, median of 21): main 35.7 to 37.9 ms, branch 16.7 to 18.9 ms (of which the tree walk is about 12.4 ms and the key sort 3.7 ms).

1M kinematic agents, `agents n=1000000 frames=15`, load average 1.2 to 1.8, ms per tick:

| | main | branch |
|---|---|---|
| 1 thread | 590.1 / 591.5 / 582.7 | 540.6 / 550.7 / 546.4 |
| 4 threads | 159.2 / 155.7 / 149.5 | 159.0 / 146.6 / 142.3 |

## What changed

- Pairs come from one walk of the dynamic tree against itself and against the static tree (`TreePairs`), split into tasks at the top of the tree and taken by workers with an atomic counter. Each leaf's bodies are gathered once into a 4-lane SoA block with a role byte per body (active, kinematic, wakes others, moving, asleep, reports triggers, default filter), the swept tree is refit bottom-up from those blocks, and a node pair is skipped unless at least one side holds an active body. The rule for which body owns a pair, the leaf-granularity test against `swept ± grow`, the wake marks and the filter checks are the old per-body query's, so the sorted keys and the wake marks are the same bits; `TreePairTests` compares both paths over 240 ticks of five scenes with kinematic movers, triggers, filters, spans and sleepers, and fails if the grow margin is halved or the wake rule dropped.
- The per-worker key sort packs each key into the bits it needs and sorts only the varying 11-bit windows, with all histograms built in one pass (`SortKeyTests` against `Array.Sort`).
- Heightfield queries hand triangles to a small sink instead of building a 128-byte `Convex` per triangle. A ray straight up or down goes to its cell directly (`ShapeTraverse.HeightfieldDown`), and a sphere cast runs the same conservative advancement as `Narrow.CastConvex` on `Gjk.SphereTriangle` without the generic convex (`Narrow.CastSphereTriangle`). `HeightfieldPathTests` compares raw bits of fraction, point, normal and sub-key against the triangle path over 120,000 rays (vertical, nearly vertical, on cell edges, rotated fields, radius 0 and 0.04) and 24,000 sphere casts, and catches a changed cell bound or a changed advancement step.

## Tried and reverted

- `BoxPair` without its stackalloc arrays (15 axes unrolled into locals, same operation order, `[SkipLocalsInit]` on `Clip`, `Reduce` and `ConvexPair`): same digest, narrow stage 84.1 to 88.6 ms against main's 83.5 to 87.0, so no gain. Counts from an instrumented run: 2.07M pairs rejected on the first three axes, 0.28M on the B faces, 4.4k on edges, 2.64M clipped. Rejects are already cheap, and most of the narrowphase time is real contacts that must be clipped, so an early reject or a separating-axis hint can not cut much. A bounding-sphere reject was not tried because clipping keeps points within the margin that a Euclidean test would drop.

## Remaining

- 50,000 boxes are about 73 ms settled on 4 workers, still short of 16.6 ms. The step is now narrowphase (24 ms, 125,000 box pairs from scratch every step), the solve (about 20 ms, memory bound) and prepare (6.6 ms). Neither moves much without persistent manifolds, which change results.
- 1M agents, one thread, after this branch: 36 % `Bvh.Sweep` (19 % the casts, 17 % the ground rays), 15 % the cast visitor (sphere against posts and walls), 11 % the vertical heightfield ray, 9.5 % the heightfield sphere sweep, 7 % the ray visitor, 7 % `World.CastShape`. The ray cost is now the two `RayTriangle` tests (six divisions and a normalize), which must stay to keep the bits. Packet traversal of the static tree for a chunk of coherent agents was not done: `Wide.RayMask` already tests four children in one SSE pass, so a packet saves only the loop and stack work (an estimated 4 % of the tick), and the casts would need a batched `World.CastShape`. 4 threads scale 3.7 times over one.

# Agents pass (`core/agents`)

## Method

Same shared 4-core Xeon VM (2.10 GHz, AVX-512, software perf counters only, other agents building and testing on it, load average 2 to 8). Main is `origin/main` (78d36fa) built in a separate worktree; main and the branch ran interleaved in the same window. Profiles: `perf record -k 1 -e cpu-clock` with `DOTNET_PerfMapEnabled=1 DOTNET_EnableWriteXorExecute=0`, `perf inject -j`, `perf annotate` on the JIT code. Every agents run printed `D1285CE0266B696C` on 1 and 4 threads (also with `DOTNET_EnableHWIntrinsic=0`), and `tools/Py.Golden` wrote `pile`, `crowd`, `town` and `cars` byte-identical to main and to `tests/Py.Tests/Golden` on 1 worker, 4 workers and 4 workers with hardware intrinsics off.

## Results

1M kinematic agents, `agents n=1000000`, ms per tick, three interleaved rounds:

| | main | branch |
|---|---|---|
| 1 thread | 550.8 / 540.7 / 560.4 | 277.9 / 279.6 / 281.5 |
| 4 threads | 276.2 / 218.6 / 433.0 (141.1 in a quieter earlier round) | 138.3 / 73.8 / 152.8 (71.8 in the same earlier round) |

One thread is 1.97x; the 4-thread rows follow the load (the quiet pair was 141.1 against 71.8). Other scenarios, main then branch in the same window: `World.CastRay` against the 1M-triangle mesh 808.9 / 812.7 ns, coherent patch 307.3 / 285.1 ns, capsule distance 3,637 / 3,532 ns, capsule cast 6,535 / 6,454 ns, 2048² heightfield ray 54.8 / 53.3 µs, `rays w=1` 762, 754 / 765, 749 ns per ray, characters (100,000, 1 worker) 230.5, 231.0 / 226.1, 227.5 ms per frame, vehicles 1,000 to 1M with the same digests and 302 to 312 ns per wheel on both. All 0 B warm.

### Step by step (1 thread, ns per agent, taken as each change landed)

| Change | ns per agent |
|---|---|
| main | 551 |
| Static tree index: huge items merged by position, 2D entry grid | 404 |
| `HeightfieldClear` pre-reject for sphere casts | 351 |
| `World.CastShape` without the store-forward stalls | 339 |
| Vertical heightfield rays four at a time (`World.FieldRays`) | 302 |
| Per-cell huge-item mask (no huge `RayMask` on the cell path) | 278 |

## What changed

- The static tree keeps an index for world queries (`Bvh.Indexed`, set for `World.StaticTree`; built at the end of `BuildPrepared` and `Refit`). Up to 8 huge items (an extent of at least a quarter of the root on one of its two largest axes: the heightfield and the walls) are taken out of new "lean" child bounds, so a query near the ground no longer opens every node on the way down because the heightfield's box sits in it. A 2D grid over the lean root (about one cell per leaf, cells overlapping by half a cell on the high side, edge cells open to infinity) stores for each cell a `WideNode` of at most four subtrees or leaves that cover every non-huge item touching the cell, plus a byte mask of the huge items touching it. A query whose padded footprint fits in one cell starts at that cell's node; any other query starts at the root and tests the huge items with `Wide.RayMask` or `OverlapMask`. Huge items are visited by merging their tree positions into the leaf walk, so the visit order is still ascending tree position (the order `Bvh.Sweep` gives) and a huge item inside a visited leaf is skipped there. This is the separate list tried on `core/queries` without the order change that moved the `town` golden.
- The index is used only by `Bvh.SweepPruned` and `Bvh.OverlapPruned`, called from `World.CastRay`, `CastRays`, `CastShape`, `Distance` and `OverlapAabb`, whose visitors test each body's own bounds. `Bvh.Sweep` and `Overlap` are unchanged, because `StepKernels.PairsFor` relies on getting every item of an overlapping leaf. `PrunedQueryTests` checks over seven scenes (field with walls, mixed sizes, identical boxes, under 16 items, all huge, a 1e6 m slab, flat boxes), before and after a refit, with NaN and infinite inputs, shrinking max and early stops, that the pruned walk yields exactly the bodies the tree walk yields after the own-bounds test, in the same order. Static walk per agent query: 9.6 to 10.1 node pops before, 0.41 after.
- `ShapeTraverse.HeightfieldClear`: when both poses have identity rotation, a conservative box around the swept shape (padded by 2^-16 of the coordinates' magnitudes) is tested against the min and max height of each of at most 32 cells; if every cell is clear, `Narrow.CastShape` returns the no-hit outputs the full path would. The full path is `Narrow.CastShapeTraverse`; the test runs 20,000 casts (sphere, box, capsule, radius 0 and 0.2 fields, rotated starts) and checks that every pre-rejected cast misses on the full path with the same output bits.
- `World.CastRays` defers radius-0 heightfield bodies like meshes and runs them four rays at a time with `Vector128` (`World.FieldLanes`): local ray exactly vertical and inside one cell, the same operations in the same order as `HeightfieldDown`, `HeightfieldCell` and `RayTriangles`, column and row converted through `int` so a `-0` can not appear, the visitor's tie rule (smaller fraction, then lower body) applied at the end. Any other lane, and the scalar build, goes through `Narrow.RayShape`. `PrunedQueryTests.BatchedFieldRaysGiveTheBitsOfSingleRayQueries` compares 4,000 rays (identity, exact quarter turns and tilted fields, cell edges, short rays, ignored bodies) with single-ray brute force bit for bit; 1,731 of its field tests take the vector lanes.
- `World.CastShape` passed a just-written `CastInput` and the store by value into its visitor; the 32-byte copy reloaded what had just been stored in 4-byte pieces and missed store forwarding. The visitor now holds pointers.

## Found on the way (not changed)

- A ray parallel to an axis that starts exactly on a body's bounds face is missed by `World.CastRay` and `CastRays` but hit by `Narrow.RayShape`: the slab test computes `0 * inf = NaN` for that axis. Main does the same. Fixing it changes which rays hit, so it is left for a change that may move bits.

## Remaining (1M agents, one thread, about 278 ns)

29 % `Bvh.SweepPruned` (17 % the casts, 12 % the ground rays; mostly the cell lookup, the cell's `RayMask` and the posts' leaves), 13 % `HeightfieldClear`, 12 % `FieldLanes`, 11 % the cast visitor (sphere against posts and walls), 7 % `World.CastShape`, 5 % `CastRays`, 4 % the ray visitor, 2.5 % GJK. The heightfield parts read 4 MB of heights at random agent positions and are mostly cache misses; the agents are not sorted spatially and the kernel (`tools/Py.Golden/Crowd.cs`) was left as it is. 1M agents per 16.6 ms frame would need about 66 ns per agent on 4 cores; this VM gets about 72 ms per tick when it is quiet, so about 4.3 times short.

# Persistent contacts (`core/persistent-contacts`)

## Method

Same shared 4-core Xeon VM (2.10 GHz, AVX-512, software perf counters only, other agents building and benchmarking on it). Main is `origin/main` (78d36fa) built in a separate worktree. Main, the branch with the option off and the branch with `persist` ran interleaved in the same window, three rounds each; the load average is given with each table. Two windows were measured: one while another agent ran a benchmark at 100 % of a core (load 4 to 6), and one after it stopped (load 0.5 to 3.5). Profiles: `perf record -e cpu-clock -g -k 1` with `DOTNET_PerfMapEnabled=1`, `perf inject -j`, `perf annotate`. With the option off every run printed main's digests (50,000 boxes `388B16830CF9FF58`, 10,000 boxes `74228CCD738E91B2`) and the `pile`, `crowd`, `town` and `cars` goldens are byte-identical; `pile-persist` is a new golden and is byte-identical on 1 and 4 workers.

## Results

50,000 boxes, `solver 50000 w=4`, ms per step settled (mean of the last 60 of 300 ticks):

| window | main | branch, off | branch, `persist` |
|---|---|---|---|
| quiet, load 0.5 to 3.5 | 69.9 / 75.0 / 77.9 | 69.7 / 74.6 / 70.3 | 51.3 / 54.1 / 49.3 |
| busy, load 4 to 6 | 129.9 / 126.0 / 129.7 | 142.3 / 124.9 / 134.4 | 99.8 / 99.5 / 112.6 |

`solver 50000 w=1`, load 1.8 to 4.1: main 270.0 / 251.7 / 256.0, off 250.6 / 249.4 / 237.5, `persist` 183.2 / 170.2 / 168.4.

Narrow stage alone on one thread (`stages 50000 narrow`, median of 21, settled pile, load 2.9 to 3.1): main 82.6 to 85.6 ms, off 83.0 to 84.6 ms, `persist` 19.7 to 20.6 ms. `StepKernelBench` (BenchmarkDotNet short job, 4,096-box pile after 40 ticks): `Narrow` 6.71 ms, `NarrowCached` 2.04 ms, 0 B allocated.

Phases build (`-p:PyPhases=true`), `solver 50000 w=4`, load 3.0 to 3.3, one run each:

| phase | off | `persist` |
|---|---|---|
| settled step | 70.1 | 48.4 |
| narrow | 22.93 | 5.87 |
| narrow concat (now also the caches) | 0.87 | 1.52 |
| solve | 21.45 | 18.39 |
| prepare | 5.95 | 5.27 |
| pairs | 4.82 | 5.21 |

In the settled 50,000-box pile 122,578 pairs touch and 107,227 are separated but inside the swept bounds; per step 90 % of the manifolds and 97 % of the gaps are reused. The steps that pay are the ones where many pairs first touch: the largest single step (the first landing) is 366 to 379 ms against main's 344 to 352, because a full collide now also stores the cache entry in B's frame.

Stability, with `persist` (tests in `PersistentContactTests`): a 10-box tower stands 600 ticks; a 400-box pile settles and every island sleeps within 600 ticks on 2 workers; a sphere and a box at 150 m/s stop at a 0.1 m wall; a small box thrown at the top of a resting 3-box stack whose manifolds are cached never sinks more than 2 cm into it and pushes the top box over 0.3 m. The 10,000-box pile goes fully to sleep by tick 300 (settled 1.17 ms on 4 workers; with the option off 9,056 bodies are still awake at tick 300). The settled max speed in the 50,000-box pile is 0.033 m/s against 0.062 off, and 0.036 against 0.093 with sleeping off.

## What changed

- `Solver.PersistentContacts` (default off when it landed; on by default since PR 87, opt out with `Solver.DisablePersistentContacts`) with `PersistentDistance` (0.005 m, now 0.001 m), `PersistentAngle` (0.005 rad, now 0.001 rad) and `PersistentFrames` (32). Off, the step runs the old `StepKernels.Narrow` and the caches stay empty.
- On, `StepKernels.NarrowCached` walks the sorted pair keys with a cursor into last step's sorted `ContactCache` and `GapCache` (each worker finds its start with a binary search on its first key, so 1 and 4 workers read the same entries). An entry is reused when both shape ids are unchanged, its age is under `PersistentFrames`, A's pose in B's frame moved at most the distance and turned at most the angle since the entry was made. A reused manifold keeps its normal, features and points in B's frame and recomputes only the depths: the point on A is carried with the relative rotation and translation since the full collide and projected on the stored normal. Otherwise the pair is fully collided (`Contacts.Persist`) and a new entry is stored with age 0. Each worker appends to its own cache buffers in key order, and they are concatenated like the manifolds, so the cache is sorted for the next step.
- A separated box pair keeps a gap entry: the SAT separation over the 15 box axes at the last full collide (a lower bound on the distance) and the reach of A. The pair is skipped while `gap - (|dp| + 2 |dq.xyz| reach)` stays above the current contact margin, which bounds how far any point of A can have come closer, so no contact inside the margin is ever hidden (`AKeptGapNeverHidesAContactWithinTheMargin` checks it against GJK and `ConvexPair` over random poses).
- Snapshots. The header keeps 128 bytes: the `SolverSettings` copy is replaced by its nine float fields and two ints (`Persistent`, `Reserved`), so it has no padding. When the option is or was in use, a 64-byte `PersistentState` segment (distance, angle, frames, enabled, cache counts) follows the header and the `ContactCache` and `GapCache` segments follow the free list; all three have length 0 otherwise, so an off world has main's exact layout, size and digest. `Restore` reads the settings and caches back, so a rewind replays bit for bit (`RewindReplaysBitForBitInTheSameAndAnotherWorld`, 1 and 4 workers, digest every tick).

## Profile findings that shaped it

- 47 % of the 222,000 broadphase pairs in the settled 50,000-box pile are separated, and main collided all of them every step. A manifold cache alone took the one-thread narrow stage from 84 to 32.5 ms; the gap cache took it to 28.5 to 29.8.
- With a refresh every 8 frames, 12.5 % of the pairs went back to the full narrowphase every step. 32 frames gives 19 to 20 ms; what is left is the refresh math (two quaternion products and four point transforms per manifold), the margin square root and streaming the 140-byte entries.
- A reused manifold keeps the reference face of the full collide, so when A owns that face the refreshed depth can be off by up to the angle times the lever arm (as in Bullet and Jolt). `RefreshedDepthsFollowTheFullNarrowphase` holds it within 1e-4 m on flat ground and 4e-3 m box on box; the angle default went from 0.01 to 0.005 rad for that reason.

## Tried and dropped

- Refreshing every 8 frames (narrow 28.5 to 29.8 ms on one thread against 19 to 20 at 32 frames, same stability tests pass).
- Building each `PairInfo` on the stack and copying it into the output buffer, as `Narrow` does: `NarrowCached` writes the fields in place and commits the length only when the pair has points or reports.

## Remaining

- The caches add 140 bytes per touching pair and 56 per separated pair (about 23 MB at 50,000 boxes) to the step's memory traffic and to snapshots of a world that uses the option. Points could be stored in 16-bit fixed point in B's frame.
- Narrow concat now also copies the cache entries of workers 1 to 3 (0.9 to 1.5 ms); writing them in place needs the per-worker counts up front.
- The settled step is now the solve (18 to 21 ms, memory bound), narrowphase (6 ms), prepare (5 to 6 ms) and pairs (5 ms).

# Solver memory pass (`core/solve-mem`)

## Method

Same shared 4-core Xeon VM (2.10 GHz, AVX-512, software perf counters only, other agents on it). Main is `origin/main` (cb708cd) built in a separate worktree with the `SolverBench` stage fix below copied in. Main and the branch ran alternately in the same window, three rounds of `solver 50000` each for every configuration (`persist` on and off, 1 and 4 workers); the tables give each round and the median of the settled step (mean of the last 60 of 300 ticks). Phase times come from `-p:PyPhases=true` builds of both, run the same way. Profiles: `perf record -e cpu-clock -g -k 1`, `perf inject -j`, `perf annotate`. Every run printed main's digests at 1 and 4 workers (50,000 boxes `persist` `FFEE50EBF24A9C8E`, 10,000 boxes `persist` `B9D05D299C6704F2`, off `74228CCD738E91B2`), and the `pile`, `pile-persist`, `crowd`, `town` and `cars` goldens are byte-identical at 1 and 4 workers.

## Results

50,000 boxes, ms per step settled, three alternating rounds and the median:

| config | main | branch |
|---|---|---|
| 4 workers, `persist` | 57.7 / 59.2 / 64.6, median 59.2 | 52.7 / 57.5 / 60.7, median 57.5 |
| 4 workers, off | 92.8 / 71.5 / 78.8, median 78.8 | 73.7 / 70.7 / 68.1, median 70.7 |
| 1 worker, `persist` | 163.2 / 164.7 / 160.3, median 163.2 | 149.7 / 145.2 / 150.2, median 149.7 |
| 1 worker, off | 229.3 / 230.1 / 230.1, median 230.1 | 210.3 / 217.4 / 212.1, median 212.1 |

Phases builds, solve phase (warm start, solve, relax, restitution) in ms, settled:

| config | main | branch |
|---|---|---|
| 4 workers, `persist` | 20.8 / 21.0 / 20.5 | 19.1 / 20.1 / 17.8 |
| 4 workers, off | 23.2 | 20.0 |
| 1 worker, `persist` | 67.5 / 70.1 | 56.6 / 59.8 |

`stages 50000 solve` on one thread (warm start, solve and relax over the settled pile): main 12.8 to 13.6 ms, branch 11.3 to 11.6 ms.

## What changed

- `ContactBlock` points are row-major: one 416-float array where each of the four point rows holds 13 columns of 8 lanes (`ContactBlock.Row`, column offsets `RAx` to `T2imp`, `ContactBlock.At(slot)` for the scalar paths). A lane's arms, separation, masses and impulses for one point now sit in 416 contiguous bytes instead of 13 arrays 128 bytes apart, so a block with one or two points touches one or two rows.
- The per-block inverse masses `MA` and `MB` are gone. The SIMD gathers already load each body's 64-byte state, so they return its `InvMass` lane as well, and the scalar paths read it from the state. The block shrinks from 2,688 to 2,624 bytes and `Prepare` writes 64 fewer bytes per block.
- `MaxN` and `TotalN` are only for restitution and contact reports. `Prepare` tells the step whether any pair in the step is bouncy or reports (`ContactSolver.TrackMax`, `TrackTotal`), and the solver skips those stores when nothing reads them. The values stay as they were when something does, so restitution and events are unchanged.
- Each graph colour is split across workers by cost (4 plus the points of each block, from a per-colour point histogram made during colouring) instead of by block count. Every block is still solved by exactly one worker in the same colour order, so the bits do not depend on the split.
- `Integrate` refreshes the world inverse inertia only when the world has joints; contacts read it at prepare.
- `benchmarks/Py.Bench` `stages ... solve` measured the narrowphase because of a mapping slip; fixed.

## Tried and reverted

- Prefetching the next block's header and its bodies' states inside `SolveWide`: about 6 % slower on one thread.

## Remaining

- At 4 workers with `persist` the profile is `SolveWide` 22 %, `Prepare` 11.7 %, the colour barrier spin 6.9 %, `TreePairs` 5.2 %, `NarrowCached` 4.6 %. The solve still streams every block and both bodies' states 8 times per step (4 substeps of solve and relax).
- `Count` and the body index arrays could shrink to 16 bits per lane; `Prepare` could reuse last step's rows for manifolds that the persistent cache reused unchanged.

# Ray slab fix (`core/solve-mem`)

An axis-parallel ray whose origin lies exactly on a bounds face (for example a vertical ground ray starting on a box's side plane) computed `(face - origin) * inf = 0 * inf = NaN` in the slab test, and `Min`/`Max` let the NaN reject the box, so `World.CastRay` and `World.CastRays` missed bodies that `Narrow.RayShape` hits. The slab test now takes two origins: on an axis whose inverse direction is infinite the origin is moved one ulp (at least the smallest normal float) out of the min face and out of the max face, so `0 * inf` cannot happen and a ray on the face is accepted; on every other axis both are the exact origin, so every non-parallel result and every entry fraction is main's bit for bit. The scalar `Aabb.RayHit`, the SSE and AVX `Wide.RayMask` paths and the world visitors share it and agree bit for bit (`RaySlabTests`: every face, axis and spot of a box, then 20,000 random rays against 4-box nodes, at least a thousand of them axis-parallel and touching a box). It may accept a box one or two ulp outside the ray, which only costs a narrowphase test. `Aabb.RayHit(origin, invDir, ...)` keeps main's behaviour because Py.Character pins its `CandidateBlocks.RayLane` to it. No golden or digest changed; the 1M-agent digest is still `D1285CE0266B696C`. The agents bench (all its ground rays are parallel) is about 5 % slower on one thread (291 to 298 ns against 275 to 282); `rays` is unchanged within noise.

# Cast pass (`core/cast`)

## Method

`Narrow.CastConvex` is conservative advancement: up to 40 closed-form or GJK distance calls per cast. The character controller spends most of its grounding and sweep time there, and the vehicle mesh wheels spend theirs in ray against triangle. Every change below keeps the output bits.

- A corpus of 1,248,221 real casts was recorded from `Py.Character.Bench` (10,000 characters, 60 frames, every `CastConvex` call with its inputs and outputs), then replayed through the old and the new code in one process. Result: 0 differing casts (fraction, position and normal compared as raw bits, misses compared against the all-default outputs).
- `tests/Py.Tests/CastProofTests.cs` keeps a verbatim copy of the old loop and the old sphere/capsule against box distances, and compares raw bits on 1.1M random casts per run: sphere and capsule against rotated, flat, huge and bevelled boxes, a separate set placed at the swept-separation boundary (gaps from 1e-8 to 0.3 m and slight penetration), round against round, and the distance functions alone, including penetrating cases. A one-off run with 22M cases passed before the counts were set back.
- Goldens at `-w 1` and `-w 4` regenerate byte-identical; character `phases` digest F30F305295F0798E on main and branch; vehicle digests identical on `--world`, `--world --round`, `--world --solver`, `--world --solver --round`, `--verify`.
- Shared 4-core VM with other agents running (load 1 to 2.7), main and branch run alternately from the same build flags; numbers below are the pairs, not best-of.

## Results

| measure | main | branch |
|---|---|---|
| corpus replay, all casts (ns per cast, median of 21) | 206.6 | 160.5 |
| corpus replay, round against box | 222.8 | 190.3 |
| corpus replay, round against round | 108.6 | 80.7 |
| corpus distance calls (box / round / total) | 1,548,937 / 768,893 / 2,317,830 | 1,393,411 / 768,893 / 2,162,304 |
| `Py.Character.Bench` 100k, 1 worker, characters ms per frame | 185.7, 192.8 | 177.3, 179.6 |
| `Py.Character.Bench` 100k, 4 workers | 64.2, 73.1 | 62.9, 71.5 (noise) |
| `phases` uninstrumented `UpdateCharacter` ns | 1785.7 | 1654.6 |
| Py.Micro `CastConvexSphereBox` | 213.0 | 140.5 |
| Py.Micro `CastConvexCapsuleBox` (new) | 482.5 | 362.1 |
| Py.Micro `CastConvexCapsuleCapsule` (new) | 84.9 | 67.3 |
| Py.Micro `Narrow.CastShape` sphere box | 281.6 | 118.4 |
| Py.Micro `Gjk.SphereBox` | 13.3 | 8.5 |
| Py.Micro `Gjk.CapsuleBox` | 139.9 | 125.3 (unchanged code) |
| `World.CastRays` wheels mesh, ns per ray (6 alternating runs) | 625 to 918, median about 700 | 515 to 809, median about 548 |
| `WorldGround.CastWheel` mesh, ns per ray | 748 to 1080 | 671 to 923 |
| `VehicleWorld.Step` mesh, ns per car | 3819 to 5987 | 3479 to 5616 |

The mesh rows are bimodal from run to run on this VM on both builds; the lowest runs are the fairest pairing (625 against 515 for the batched ray).

## What changed

- Sphere or capsule against box casts no longer go through `Gjk.ClosedForm` each iteration. `CastRoundBox` works in the box frame: `Gjk.SphereBoxLocal` and `Gjk.CapsuleBoxLocal` return the core distance, the box-local normal and the box point, the normal is rotated each iteration for the closing speed, and the box point only on the hit. Every arithmetic expression on the path is the same as before (the world point is still `box.P0 + box.Rot * p`), so the bits match; the gain is fewer rotations and no `ConvexDistance` copies per iteration. The penetrating branch is a separate method so the separated path stays small.
- Before the loop, a separating-axis test on the box's three axes against the swept segment (both capsule ends, the start and end of the sweep) proves a miss without any distance call. The reach is `radii + CastTolerance + 1e-5 * (sum of |world inputs| + sum of |local inputs|)`, which covers the rounding of 40 accumulated world steps and of the local transform with a wide margin; NaN or infinite inputs make the reach NaN and skip the early exit. On the corpus it proves about 145,000 of the 222,804 box misses and removes 155,526 of 1,548,937 box distance calls; the remaining box misses are grazing or tangent sweeps that no bound with honest slack can prove.
- Sphere and capsule against sphere and capsule (`CastRoundRound`) call `SphereSphere`, `SphereCapsule` or `CapsuleCapsule` directly instead of dispatching through `Gjk.Distance`, with the same argument order and the same sign flip as `ClosedFormOrdered`.
- Both are `NoInlining`. With dynamic PGO the JIT inlined them into `CastConvex` next to the generic GJK loop and the sphere-box micro went from 213 ns to 605 ns; as separate methods it is 140 ns.
- `Gjk.SphereBox` now calls `SphereBoxLocal` (same expressions, 13.3 to 8.5 ns). `Gjk.CapsuleBox` keeps its old body: routing it through `CapsuleBoxLocal` lost the PGO layout main gets for penetrating segments (126 to 205 ns in the micro), so the cast uses the local function and the public distance keeps the old one.
- `Narrow.RayTriangle` is `AggressiveInlining`. A `perf annotate` of `World.CastRays` over the 449k-triangle mesh showed about a quarter of `RunDeferred`'s samples on store-forwarding stalls at the call: five `V3` arguments written as three 4-byte stores each and read back as 8-byte loads. Inlined, the vertices stay in registers.

## Flat mesh finding

The hypothesis was a degenerate BVH over a flat grid (zero-extent SAH, bad split axis or oversized leaves). It is not: the 449k-triangle grid builds 62,293 wide nodes and 118,416 leaves (105,984 of 4 triangles, 12,432 of 2), leaf areas sum to exactly the mesh area (no overlap), and a vertical 0.7 m ray visits 8.8 nodes, 1.0 leaf and 3.9 triangles. The single-ray path (`WorldGround.CastWheel`) is memory-latency bound: in `ShapeTraverse.SweepTree` the hottest instruction (13 % of its samples) is the first use of a freshly loaded node, and in `VisitItem` it is the load of the triangle's vertex indices. No tree change was made, so tree shape and query order are unchanged.

## Tried and reverted

- A slab reject of the segment before `ClipSegmentBox`, and unrolling `ClipSlab`: no measurable change.
- Routing `Gjk.CapsuleBox` through `CapsuleBoxLocal` (see above).

## Remaining

- The batched ray path (`World.CastRays`) still spends most of its time in `RunDeferred` and the dynamic car tree (`Bvh.Sweep`, about 14 %). The single-ray mesh path would need fewer cache lines per query (16-bit quantised child bounds, or vertex data stored in the leaf) to go faster; both change memory layout and need their own pass.
- Box misses the pretest cannot prove (about 78,000 of the 222,804 corpus box misses; about 60,000 stay unproven even with zero slack) still run the full loop.

# Stall pass (`core/stalls`)

## Method

A hunt for store-forwarding stalls and false sharing, read from `perf` (software `cpu-clock`, `DOTNET_PerfMapEnabled=1`, `perf inject -j`, `perf annotate`) and `DOTNET_JitDisasm`. On SysV x64 a `V3` passed by value travels in two registers (x, y in xmm0, z in xmm1); a callee that spills them writes 4-byte fields and reads them back as an 8-byte `vmovsd`, and a struct built with scalar stores and then copied with `ymm`/`zmm` moves cannot forward either. Both show in `perf annotate` as a hot load right after the stores. ARM64 passes `V3` as an HFA in three registers and has neither problem.

- Every change keeps the bits: goldens at `-w 1` and `-w 4` byte-identical, character `phases` digest `F30F305295F0798E`, vehicle digests on `--world`, `--world --round`, `--world --solver`, `--world --solver --round` and `--verify` identical to main, 1M-agent digest `D1285CE0266B696C`, falling pile 50k digest `388B16830CF9FF58`.
- Micro benchmarks were timed with the Py.Micro classes loaded by a small runner (global setup, then each `[Benchmark]` method in a timed loop, minimum of 15 batches per process, main and branch processes alternating, 2 to 6 rounds); BenchmarkDotNet short jobs on this VM had errors of 30 % and more. Shared 4-core Xeon, load 1 to 2.8 from other tenants.
- Each `in` change was measured on its own benchmark and reverted where it lost (below).

## Results

| measure (ns unless noted) | main | branch |
|---|---|---|
| `CastConvexCapsuleBox` | 327.1 | 265.1 |
| `CastConvexCapsuleCapsule` | 64.6 | 59.5 |
| `CastConvexSphereBox` | 135.7 | 136.0 |
| `Gjk.CapsuleTriangle` | 151.2 | 85.8 |
| `Gjk.CapsuleBox` | 175.6 | 119.7 |
| `ClosedFormCapsuleBox` | 98.7 | 84.1 |
| NarrowBench `DistanceSphereBox` | 185.9 | 130.5 |
| NarrowBench `CastSphereBox` | 119.9 | 113.3 |
| `Contacts.Face` box / hull | 41.6 / 75.2 | 37.4 / 64.3 |
| `CollideBoxBox` | 500.7 | 460.2 |
| `World.CastRays` per ray / `CastRay` closest | 179.6 / 177.5 | 158.3 / 154.9 |
| `World.CastRay` all / `World.Distance` closest | 179.5 / 575.1 | 158.4 / 517.5 |
| `World.CastShape` closest | 408 to 418 | 415 to 419 |
| `StepKernels.Narrow`, 4,096 boxes (ms) | 6.66 | 6.41 |
| `StepKernels.GatherFill`, 4,096 boxes (µs) | 601 | 566 |
| `Py.Character.Bench` 100k, 1 worker, ms (3 alternating rounds) | 193.5, 200.7, 201.5 | 213.6, 199.2, 186.4 |
| `Py.Character.Bench` 100k, 4 workers, ms | 67.5, 67.7, 67.2 | 65.3, 68.1, 67.9 |
| falling pile 50k, 4 workers, median ms | 106.3, 102.9, 101.9 | 107.8, 102.7, 103.8 |
| agents 1M, 1 thread, ns per agent (8 alternating rounds) | 290 to 438, mean 363 | 290 to 438, mean 343 |
| agents 1M, 4 threads | 113.6 to 125.0 | 106.5 to 122.4 |

The kernels gain 4 % to 43 %; the whole-frame benchmarks do not move outside this VM's noise. In a 50,000-character profile `CastRoundBox` plus `SegmentBoxClosest` fell from 3,657 to 3,390 samples. In the agents profile `CastVisitor.Visit` went from 10.7 % to 8.5 % and `World.CastRays` from 5.7 % to 4.6 %, and the 28 % of `World.CastShape` that sat on one `vmovdqu` is gone.

## What changed

- `Narrow.CastConvex` no longer copies `ConvexDistance` results: `Gjk.Distance`, `GjkDistance`, `CoreDistance` and `Epa` have internal `out` forms that write the caller's local, the reversed `ClosedForm` swaps and negates in place, and the public value-returning methods wrap them. `DOTNET_JitDisasm` of `CastConvex` shows no `vmovdqu` copies after the distance calls.
- `in V3` on the non-inlined query and contact kernels whose callers build their arguments field by field: `CastConvex`, `CastRoundBox`, `CastRoundRound`, `RayConvex`, `RayBox`, `RayShape`, `CastShape`, `CastShapeTraverse`, `CastSphereTriangle`, `ShapeTraverse.HeightfieldClear`, `Gjk.CapsuleTriangle`, `SegmentSegment`, `SphereBox`, `SphereBoxLocal`, `CapsuleBox`, `CapsuleBoxLocal` and its helpers, `Contacts.Face` and the manifold helpers. Callers are source compatible. Where a kernel keeps working on the values, it copies them into locals first (`SegmentBoxClosest`, `SegmentTriangleClosest`, the sweep in `CastRoundBox` and `CastRoundRound`), so the JIT keeps them in registers and does not reload them after every `out` write. `SegmentBoxClosest` is `NoInlining`: inlined into `CastRoundBox` it grew it from 837 to 1,393 instructions.
- `CastRoundBox` passes copies of the box-local segment to `CapsuleBoxLocal`, so the sphere path's locals are not address-exposed.
- Manifolds are written straight into the output buffer (`Contacts.Collide`, persistent `Persist`) instead of being built on the stack and copied with `zmm` moves, and `GatherFill` writes `SolverBody` and `BodyState` in place.
- `World.CastRays` computes the ray delta straight into the visitor, and `SolidRayVisitor` copies the normal field by field.
- `World.CastRay` and `World.CastShape` build their visitor and collector in place (`ClosestCollector.Limit`, internal); main built the collector on the stack and copied it with `ymm` moves, which stalled.
- False sharing: `WorkerScratch` had `Size = 192` but a natural size of 208, so the attribute was ignored and workers shared lines; it is now `Size = 256` in a 64-byte aligned `AlignedBuf`. `StepShared.TaskNext`, the counter every worker increments, sat in the line holding the tree-pair job that every worker reads; it now has its own line. `Py.Golden` and the character `Town` test allocate their `CharacterContext` arrays 64-byte aligned. The vehicle step keeps no per-worker structs in arrays (its scratch is `stackalloc`), the vehicle digest parts are already 64-byte aligned, and `SpinBarrier` already splits its fields.

## Tried and reverted

- `in` on `Narrow.RaySphere` and `RayCapsule`: `RayCapsule` 18.9 to 35 ns, because the inliner then left `RaySphere` as a call.
- `in` on `Gjk.SphereCapsule`, `CapsuleCapsule`, `SphereTriangle` and `ClosestOnTriangle`: `CastRoundRound` passes its sweep locals to them, which made them address-exposed for the whole loop; the capsule against capsule cast went from 64.6 to 86.6 ns.
- `in` on the point of `Narrow.SnapFaceNormal`: `SnapFaceNormalBox` 34.8 to 43.6 ns.
- `SphereBoxLocal` back to values: `DistanceSphereBox` 185 to 200 ns instead of 130.

## Remaining

- Py.Vehicles has the same patterns outside this core pass: `V3` arguments of the lane solver, the 52 % of `VehicleBody.Load` spent on a returned-struct copy, and a `zmm` copy in `StepRange`.
- The joint solver's non-inlined `SolveDistance`, `WarmStartPrismatic`, `SolvePrismatic`, `PrismaticAxis` and `PrismaticPerp` and `Mat.WorldInverseInertia` still take `V3` by value; they were not profiled hot here.
- The mesh and compound manifold visitors still build a manifold and `Add` it.

# Character scaling (`character/wide`)

## Method

`Py.Character.Bench 100000 60 1,2,3,4` on main `dc65b1b` plus this branch's grid build change: 100,000 capsule characters, 60 frames, the same 4-core Xeon VM (1 thread per core, noisy). The bench now takes an optional third argument, a comma-separated list of worker counts. Four rounds; medians below.

## Results

| Workers | characters ms per frame (4 rounds) | median | speedup | broadphase rebuild ms | other ms |
|---|---|---|---|---|---|
| 1 | 163.4, 153.6, 181.3, 152.7 | 158.5 | 1.00 | 6.6 to 8.1 | 14.5 to 17.4 |
| 2 | 93.8, 95.4, 86.3, 85.1 | 90.1 | 1.76 | 5.8 to 7.7 | 10.7 to 12.7 |
| 3 | 61.2, 60.6, 59.9, 61.3 | 60.9 | 2.60 | 6.5 to 7.1 | 9.7 to 11.0 |
| 4 | 52.9, 52.8, 45.4, 51.1 | 51.9 | 3.05 | 6.3 to 7.7 | 9.4 to 12.2 |

Where one 4-worker character frame goes (timed on `dc65b1b` with stopwatches around each part, removed again):

- `CharacterSystem.EnsureMaps`, serial: 3.9 to 4.2 ms, almost all `DynamicGrid.Build`.
- Setup job (`SetInputs`, `BeginRange`), parallel: 1.9 to 2.0 ms.
- `UpdateCharacter` range per worker: 35 to 40 ms. On 1 worker the same range is 148 to 152 ms, so the update itself scales about 3.9x.
- The rest, 5 to 6 ms: the slowest worker each frame, plus barrier wake-ups. On this VM all 4 vCPUs are busy, so any other process preempts a worker.

## On a 6-core Zen 4 desktop (18 Dec 2026)

Same command with `1,2,4,6,8,12` workers on commit `78e43ce`: Ryzen 5 8500G (6 cores, 12 threads), Windows 11, .NET 10.0.15, three rounds. 0 B allocated and the same grounded count and mean speed in every row.

| Workers | characters ms per frame (3 rounds) | median | speedup | broadphase rebuild ms | other ms | whole frame, median ms |
|---|---|---|---|---|---|---|
| 1 | 140.3, 142.2, 143.2 | 142.2 | 1.00 | 3.5 to 4.0 | 6.8 to 7.0 | 153.1 |
| 2 | 83.2, 82.0, 80.0 | 82.0 | 1.73 | 3.4 to 4.3 | 5.3 to 5.4 | 91.6 |
| 4 | 45.7, 45.7, 45.7 | 45.7 | 3.11 | 3.4 to 4.3 | 4.7 | 53.9 |
| 6 | 31.3, 31.6, 31.1 | 31.3 | 4.54 | 3.5 to 4.4 | 4.4 to 4.5 | 39.1 |
| 8 | 24.2, 24.2, 24.1 | 24.2 | 5.88 | 3.5 to 5.3 | 4.3 | 32.0 |
| 12 | 17.7, 17.8, 17.4 | 17.7 | 8.03 | 3.4 to 3.5 | 4.1 to 4.2 | 25.3 |

The characters alone miss 16.6 ms by about 1 ms with all 12 threads. The whole frame misses it by about 9 ms, and 7.6 ms of the frame is the broadphase rebuild and the other per-frame work, which barely scale.

## What more cores would give

100,000 characters in a 16.6 ms frame on 4 cores is not reachable with bit-identical results on this hardware. One core updates a character in about 1.5 µs, so it fits about 11,000 characters in 16.6 ms with nothing else in the frame. At 4 workers the measured character time is 51.9 ms for 100,000, or about 32,000 characters per 16.6 ms frame. Reaching 100,000 is a question of cores and settings (for example the opt-in rest mode for idle crowds), not of further trims to the default path.


- The update range is about 150 ms of single-thread work, or 1.5 µs per character. Fitting it alone in 16.6 ms needs at least 9 workers scaling perfectly.
- The bench's other per-frame work takes about 17 ms at 4 workers: broadphase rebuild about 7 ms and other about 10 ms (deferred impulses, write-back, moving the dynamic boxes). That is already over 16.6 ms before any character runs, so a 16.6 ms whole frame at 100k also needs those parts to scale.
- Wide (SIMD across characters) can only speed up the share that is uniform work. In a 4-worker profile that share is the narrowphase (24.5 %), candidate filtering (16.5 %) and candidate gathering (14.6 %). Character logic and the `ICharacterRules` callbacks (26.6 %) stay scalar. Even at 8x on the uniform share, Amdahl caps the update at about 1.9x.

## What changed

- `DynamicGrid.Build` keeps each body's cell from the counting pass (`Cells`, one `int` per dynamic body) and scatters from it, instead of recomputing `Small` and `Cell` (two `Floor`s) on the way back. Grid and cell order are unchanged. Methods mode: 80.5, 79.8, 121.4 µs on main against 64.5, 65.7, 103.1 µs.

# Character rest (`character/rest`)

Opt-in: `CharacterSystem.Rest.Enabled` is off by default, as `Solver.PersistentContacts` was at the time. Default behaviour, the `phases` digests and every existing golden are unchanged. The new `town-rest` golden is the `town` scenario with rest on; it matches at 1 and 4 workers and leaves `town` at tick 4.

## What resting skips

A character rests once it has spent `Rest.Frames` (default 4) frames grounded on a static body, with no parent, speed at most `Rest.Speed` (0.1 m/s), no external acceleration, an unchanged static tree (`StaticKey`) and a pose within 1 mm and 1e-6 of rotation. Each frame it also needs no moving dynamic, kinematic or character body within `Rest.Margin` (0.25 m), read from the previous frame's frozen motions and stored velocities. While resting it skips the grounding cast and snap and reuses the stored ground hit, so its stateful hit stays in Stay. Input still runs through `ControlVelocity`: if the velocity it gives stays small, the velocity is zeroed and movement is skipped; if not, the character wakes and runs the remaining phases that frame. Rest state lives in its own `RestStates` buffer, so `CharacterState` does not grow.

## Results

`Py.Character.Bench N F 1,4 MODE` on this VM, characters ms per frame. Modes: `idle` sets every input to zero, `rest` turns rest on, `idle-rest` does both.

| Case | 1 worker | 4 workers |
|---|---|---|
| 20k, idle (3 runs) | 10.37, 8.81, 9.70 | 3.71, 3.92, 4.73 |
| 20k, idle-rest (3 runs, 100% resting) | 2.74, 3.33, 3.99 | 0.98, 1.09, 1.16 |
| 100k, idle (2 runs) | 46.68, 68.32 | 21.11, 20.05 |
| 100k, idle-rest (2 runs) | 16.53, 29.66 | 5.08, 4.25 |
| 20k, mixed bench, rest on (3.7% resting) | 30.23, 24.72, 32.08 | 8.67, 10.46, 9.34 |

Default path against main `dc65b1b`, 20k, 200 frames, 5 interleaved runs: median 27.58 ms against 26.91 ms on 1 worker and 9.15 ms against 9.02 ms on 4 workers. That is parity on this noisy VM.

On a Ryzen 5 8500G (6 cores, 12 threads, Windows 11, commit `3416ac4`), 100k characters, characters ms per frame, median of 3 rounds:

| Case | 1 worker | 4 workers | 12 workers | whole frame, 4 workers |
|---|---|---|---|---|
| mixed bench, rest off | 137.6 | 46.6 | 19.1 | 54.7 |
| mixed bench, rest on (4.3% resting) | 140.0 | 46.4 | 17.2 | 54.4 |
| idle, rest off | 54.2 | 19.7 | 8.8 | 25.3 |
| idle, rest on (100% resting) | 10.2 | 4.8 | 2.2 | 10.3 |

Rest makes a standing crowd about 4 times cheaper and fits it in 16.6 ms on 4 workers. It does not help a moving crowd, and turning it on costs nothing measurable there.

## Findings

- JIT inlining cliff. Main's `UpdateCharacter` is 172 bytes of IL; the JIT compiles it to 377 bytes and inlines no phase. A rest check at its top pushed it to 203 bytes of IL, and the JIT then inlined every phase: 10.4 KB of code and a 760-byte frame, 3 to 6 % slower on the default path. The phases now sit in a `NoInlining` `UpdateAwake`, and `UpdateCharacter` is the rest check plus one call.
- Store-forwarding stall in hit records. `ProjectionHit.Create` and `CharacterHit.Create` built the record in a temp and copied it with 8-byte loads that span the 4-byte stores of the 36-byte `BasicHit` and the `bool` after it; one instruction took 90 % of `Land`'s samples. Grounding now writes the records in place in the buffer (`Next`).
- Store-forwarding stall on a `V3` argument. Passing `V3` by value under SysV packs it through memory, again an 8-byte load over 4-byte stores: 17 % of `TryRest`'s samples. `ICharacterRules.ProjectVelocityOnHits` now takes `in V3 originalDirection`. This is a public API change for custom rules.
- Cache misses on resting characters. In `idle-rest`, `ProcessStatefulHits` had 11 % of samples, 74 % of them on the first load of the stateful block. `TryRest` now prefetches state, rest state and two lines of the stateful block a few characters ahead. Distances 2 and 4 measured the same; 4 is kept.

## Remaining (idle-rest profile)

Bench `Step` 15 %, `QuietAround` (neighbour gather) 12.6 %, `ProcessStatefulHits` 11 %, `TryRest` 8.7 %, `CharacterMath.Exp` in `ControlVelocity` 5.6 %, `DynamicGrid.Build` 5.6 %. The neighbour gather is the next target: a resting character that saw no movers last frame could skip it when the grid reports no moved cells.

# Lower update rates for far characters (`perf/character-lod`)

Opt-in and off by default: `CharacterSystem.Lods` stays empty until `SetUpdateEvery(i, n)` gives some character an interval above 1, and every existing golden and digest is unchanged. The new `town-lod` golden is the `town` scenario with a moving view point: characters within 8 m of it update every tick, within 16 m every 2nd, the rest every 4th, and every 13th character every 8th. It matches at 1 and 4 workers, with `DOTNET_EnableHWIntrinsic=0` and on netstandard, and leaves `town` at tick 0.

## Semantics

- The host sets the interval (1 to 64) per character each tick, from its own cameras and players; py stays engine-free. Setting the same interval again does nothing.
- A character whose turn it is not holds still: no work, pose, velocity, ground, stateful hits and rest state untouched. Holding is collision-safe by construction (it never moves into anything on its own), other characters and bodies collide with it where it stands, and deferred pushes from others still reach it. Moving it along its last velocity without a cast could tunnel, and with a cast it would cost most of an update, so it was not done; hosts can draw `Pose.pos + Velocity * Waited * dt` for a smooth picture.
- On its turn it runs the full update with `dt` times the ticks since its last update. Movement is swept, so a long step cannot tunnel: `FastFarCharacterNeverTunnelsThroughAThinWall` runs five characters at 30 m/s into a 0.1 m wall at intervals 1, 2, 4 and 8 (4.8 m per update at 8) and none passes.
- Turns are spread: when the interval changes to `n`, the next turn comes after `1 + body % n` ticks, then every `n`. The time already missed is kept, so a character that comes near catches up on the next tick with the whole missed time, and flipping between intervals cannot starve it (at most `n` ticks between turns).
- A character with a parent (on a tracked moving platform) updates every tick whatever its interval, because platforms are tracked one tick at a time.
- The rule reads only the character's own 3-byte `CharacterLod` (interval, next turn, ticks missed). No global tick, so it is the same on any thread split and for any host (`UpdateRange`, a hand-written loop over `UpdateCharacter`, the backend overloads). `Save` and `Restore` carry `Lods`; restoring a snapshot taken before any interval was set empties it again.
- Between turns a far character does not see button taps shorter than its interval, and its hit events move on only on its turns. `ExternalAcceleration` is applied once with the long `dt`.

## Results

`Py.Character.Bench lod N F WORKERS EVERY [spread|block|none]`: two benches in one process stepped frame by frame in alternating order, one with every character at 1, one with intervals, characters ms per frame. `spread` makes every 10th character near, `block` the first 10 % (one corner of the grid, all in the first worker's range), `none` makes all far. `taskset -c 2` (1 worker) or `2,3` (2 workers), 200 frames after 60 warm-up frames, 0 B allocated.

| Case | every tick, ns per character per tick | lod, ns | lod / every tick |
|---|---|---|---|
| 10k, 1 worker, spread: 10 % at 1, 90 % at 4 (8 runs) | 1,533 to 1,903 | 662 to 800 | 0.414, 0.417, 0.421, 0.424, 0.428, 0.430, 0.432, 0.435 |
| 10k, 2 workers, spread (5 runs) | 872 to 1,888 | 382 to 770 | 0.408, 0.417, 0.438, 0.444, 0.446 |
| 10k, 2 workers, block (5 runs) | 919 to 1,527 | 435 to 694 | 0.422, 0.429, 0.459, 0.472, 0.473 |
| 100k, 1 worker, spread, 60 frames | 1,825 | 775 | 0.425 |
| 10k, 1 worker, all at 2 | 1,814 | 1,076 | 0.593 |
| 10k, 1 worker, all at 4 | 1,554 | 539 | 0.347 |
| 10k, 1 worker, all at 8 | 1,747 | 440 | 0.252 |
| 10k, 1 worker, all at 64 | 1,713 | 300 | 0.175 |

The far share alone runs at 0.35 of its old cost at 4 (2.9x) and 0.25 at 8 (4x). The mixed crowd lands at 0.41 to 0.44 (2.30 to 2.42x) rather than the ideal 0.1 + 0.9 / 4 = 0.325 for two reasons, both measured:

- A skipped character costs 10 to 14 ns (best of 20 passes over 10k characters all held, through the bench's own `StepFor` + `UpdateCharacter` loop; most of it is `StepFor` reading the world body).
- A catch-up update with 4 ticks of `dt` costs about 1.35 times a 1-tick update (from the all-at-4 row: 539 = 0.25 U4 + 0.75 × 12, U1 = 1,554, so U4 ≈ 2,100 ns). Its sweeps are 4 times longer, so it gathers a larger region, meets more candidates and slides along more hits.

With `block`, the near characters all fall in the first worker's contiguous range, so that worker carries 0.1 + 0.4 of its range at full rate and the frame waits for it: 0.42 to 0.47 against 0.41 to 0.45 for `spread` on 2 workers. A host whose near set is clustered should hand ranges by turn (or interleave), not by index.

Default path (intervals never set) against main `e080b7d`, `Py.Character.Bench 10000 300 1`, separate processes, 8 alternating pairs: main median 15.99 ms, branch 16.04 ms; pair ratios 0.93 to 1.09, median 1.01. That is parity on this VM. The only change on that path is one load and a predictable branch at the top of `UpdateCharacter`. Its tier-1 code grows from 189 to 222 bytes and still inlines no phase (`UpdateAwake` and `TakeTurn` are `NoInlining`), so the inlining cliff found with rest does not come back. `SetUpdateEvery` with interval 1 on an empty `Lods` costs 1.2 ns and `UpdateEvery` 1.1 ns (`Py.Character.Bench methods`).

## Memory

3 bytes per character (`CharacterLod`), only once an interval is set, and the same in snapshots. `CharacterContext` gains one counter (`Skips`) and stays 256 bytes.

# Smaller character query margin (`character-query-margin`)

## What changed

`CharacterContext.Create` sets `QueryMargin` to 0.1 m instead of 0.75 m. The margin pads the region a character gathers once per update, which later queries in the same update reuse. Results do not depend on the region, only on which bodies the queries hit, so every digest and golden is unchanged. `ScopedQueriesMatchWithTheOldWideMargin` runs `Town` with 0.1 and 0.75 m side by side and compares digests. `ScopedCastsMatchWorldCastsOnEveryShapeKind` casts 6,000 random capsules against spheres, capsules, boxes, bevelled boxes, cylinders, triangles, hulls, meshes, heightfields and compounds with margins of 0, 0.1 and 0.75 m, and checks every hit bit for bit against `World.CastShape`. No buffer was added.

## Method

The VM was shared with other jobs, and separate runs of the same build varied by up to 40 %. So the bench alternated margins frame by frame inside one process: even frames 0.75, odd frames 0.1, then swapped. The results are identical, so both halves simulate the same world. An A/A run with both halves at 0.75 gave ratios from 0.989 to 1.004. `Py.Character.Bench`, `taskset -c 2,3`. Each figure is characters ms per frame. Each run has 200 frames.

## Results

| Case | 0.75 m | 0.1 m | ratio |
|---|---|---|---|
| 10k, 1 worker, 6 runs | 11.6 to 16.1 | 10.8 to 14.8 | 0.912, 0.920, 0.923, 0.927, 0.933, 0.937 |
| 10k, 2 workers, 6 runs | 7.8 to 12.8 | 7.5 to 11.5 | 0.900, 0.905, 0.934, 0.939, 0.943, 0.961 |
| 100k, 1 worker, 30 frames, 2 runs | 142.8, 124.8 | 128.4, 118.1 | 0.899, 0.946 |
| 10k, 1 worker, `rest` mode, 2 runs | | | 0.921, 0.923 |
| 10k, 1 worker, `idle` mode, 2 runs | | | 0.927, 0.972 |

`phases 10000 60`, separate processes, main and this branch in turn, 3 rounds: uninstrumented `UpdateCharacter` 1102, 1436, 1222 ns against 1028, 1043, 1114 ns; digest `8D239088777D1023` in both. Region gathers per update go from 1.00 to 1.17. Each gather is smaller: grid cells scanned per gather drop from 6.6 to 4.4, and candidates from 4.2 to 3.2. Fewer candidates mean fewer body reads, a shorter sort in `Pack` and fewer blocks per cast and ray. That outweighs the extra gathers, which come mostly from step-up casts and the forward slope rays leaving the region. The platformer bench (`platformer 10000 120`) has more airborne and ledge queries. Over 4 alternating process runs it measured 8.63 ms against 8.52 ms median, which is within noise.

Margin sweep (in-process ratio against 0.75, 10k, 1 worker, 3 runs each): 0 m 1.013, 1.015, 1.041 (1.83 gathers per update); 0.05 m 0.912 to 0.934; 0.1 m 0.914 to 0.935; 0.15 m 0.939 to 0.944; 0.2 m 0.943 to 0.953; 0.3 m 0.948 to 0.960; 0.45 m 0.945 to 0.949; 0.55 m 0.945 to 0.952; 0.65 m 0.922 to 0.966. 0.1 m stays clear of the cliff at 0, where gathers per update reach 1.83. The `rest` and `idle` rows and the sweep were measured on a build that also carried the reverted cast change below, in both halves.

## Tried and reverted

- Building the moving capsule's `Convex` once per cast and deriving the `SweepFilter` segment from the same two `Pose.Apply` calls, then calling `Narrow.CastConvex` directly. Callgrind counted 4 % fewer instructions in `UpdateCharacter`. In-process A/B gave ratios of 0.983 to 1.030, so the change was reverted. Under valgrind the JIT left `V3` operators and `Q * V3` out of line in `SegmentBoxClosest`, `CastRoundBox` and `CastCandidates`. Tier-1 code from a normal run inlines them (checked with `DOTNET_JitDisasm`), so valgrind's counts overstate those helpers.
- Writing `StatefulHit`, `ProjectionHit` and movement `CharacterHit` records in place instead of building them in a temporary: within noise (measured together with the cast change above).
- Skipping `Accept`'s second bounds test in `DynamicGrid.Gather`, since the grid box is a copy of the same bounds: 0.990, 0.998, 0.996.

# Parallel broadphase refit (`character/broadphase`)

## What changed

- `World.PlanRefit(target)`, `World.RefitPiece(piece)` and `World.FinishBroadphase(pieces)` split the dynamic tree refit into independent pieces for any job system. `PlanRefit` cuts the tree into about `target` subtrees by repeatedly splitting the largest one; the plan is cached until the tree is rebuilt. It returns 0 (serial refit) below 4,096 nodes, when a rebuild is due, or when the node layout does not have the contiguous-subtree shape the builder makes. Each piece refits one subtree's contiguous node range from the bottom up. `FinishBroadphase(pieces)` refits the few nodes above the pieces, then recomputes the tree cost with the same serial sum in the same order as `Refit`, refreshes the wide nodes and decides on a rebuild exactly as before. Node bounds are min and max only, so piece order cannot change them; results are bit-identical (tested node by node, wide node by node and on the cost bits for 1, 3, 8 and 64 pieces).
- `World.Step(workers)` uses the same pieces through a new `StepPhase.RefitTree`, so dynamics worlds with more than 4,096 tree nodes also refit in parallel.
- `Py.Character.Bench` now runs bounds and refit pieces on its own workers, and moves its input generation and box motion into untimed harness jobs (printed as "bench harness ... untimed"), so "other" is library time only.

## Results

`Py.Character.Bench 100000 60`, 4 workers, three runs each against main `84f6c90`. Main's "other" includes about 1.6 ms of bench harness.

| | broadphase ms | other ms |
|---|---|---|
| main | 6.79, 6.75, 5.96 | 9.92, 10.17, 9.01 |
| this branch | 4.85, 4.99, 4.61 | 8.14, 8.53, 7.66 (harness 1.61, 1.73, 1.64 untimed) |

Where the 4-worker broadphase goes now, per frame: bounds 1.3 ms (parallel), refit pieces 1.1 ms, serial finish 1.3 ms, and a full rebuild about every 24 frames at about 37 ms (1.5 ms averaged). The rebuild is a 37 ms hitch on the frame it lands on and is the next broadphase target: building the top of the tree serially and the subtrees in parallel can keep the same node layout.

# Parallel grid build and impulse apply (`character/grid-build`)

## What changed

- `DynamicGrid` builds in phases that split over workers: `MeasureChunk`, `FinishMeasure`, `BoundChunk`, `FinishBounds`, `BuildChunk`, `CountCells`, `FinishCount`, `ScatterCells`. The ids are cut into fixed 4096-id chunks, and the per-chunk extent sums are added in chunk order, so the grid is the same for any worker count. `Build` runs the same phases in one thread.
- The grid's cell size now comes from chunked sums, so its cells can differ from the old build. Results do not depend on the cell layout (`ScopedQueriesMatchWholeWorldQueries` already pins grid queries to whole-world queries), and every golden and digest is unchanged.
- `CharacterSystem.ApplyDeferredRange` applies the impulses whose target character is in one range, in the same global order as `ApplyDeferredOrdered`. One caller also applies the impulses on other bodies. Each worker then writes back its own range. `FinishDeferred` clears the lists and ranges after the barrier.
- The bench uses the split paths at more than one worker and the old serial calls at one worker.

## Results

100k characters, 120 frames, 4 vCPU VM, against `character/broadphase`. "Other" is the grid build, begin range, impulse apply and write-back.

| Run | Other ms (base) | Other ms (this) |
|---|---|---|
| 4 workers, 5 runs | 8.07, 7.36, 8.14, 8.02, 8.28 | 4.22, 4.70, 4.51, 5.00, 5.75 |
| 4 workers, rest mode | 8.18 | 4.83 |
| 1 worker, 3 runs | 10.60, 10.28, 10.97 | 9.86, 10.20, 10.67 |

At 4 workers "other" drops by about 3.1 ms per frame (about 40%), with grounded counts identical. One worker is unchanged.

What remains at 4 workers, from a probe of each job: impulse apply and write-back about 1.6 ms (write-back is memory bound: one cache line read and one written per character), begin range and extent sums about 0.9 ms, scatter 0.55 ms, the two sizing passes about 0.35 ms each, counting 0.25 ms, and the serial cell prefix sum 0.25 ms. Each further cut is worth well under 1% of the frame, so the next targets are the 37 ms tree rebuild every ~24 frames and reusing each character's gathered region across frames (about 20% of character time).

# Parallel tree rebuild (`character/rebuild`)

## What changed

- The dynamic tree rebuild runs in stages that split over workers: `World.PlanRebuild(target)` returns the pieces of the first stage, `RebuildPiece(k)` runs one piece, `ContinueRebuild()` returns the pieces of the next stage (0 when done), and `FinishRebuild()` lays the tree out. `RefitBroadphase(pieces)` is `FinishBroadphase` without the rebuild, and returns whether a rebuild is due.
- Stage 1 loads ids and boxes in fixed 4096-item chunks with their bounds. Stage 2 splits every large top task of one tree level in parallel, one level per stage. Stage 3 builds each remaining subtree (at most `count / target` items) with the same split code, largest first, into its own slot of the node buffer.
- `FinishRebuild` replays the serial depth-first order over the top nodes to find where each subtree's nodes go, slides each subtree down into place (in order, so it needs no second buffer: only `2 * depth + 2` spare nodes), and relabels child indices. Nodes, items, cost, wide nodes and index come out byte for byte the same as the serial build. `ParallelBuildTests` checks this for 2, 3, 16 and 64 pieces, pieces run forward and backward, and parallel `World.Step` against serial.
- The serial build now takes its root bounds from the same 4096-item chunks, so serial and parallel agree even for NaN boxes. For finite boxes the bounds are the same as before.
- `World.Step` with workers uses the stages through a new `StepPhase.RebuildTree`. Trees under 8192 items keep the serial build.

## Results

100k characters, 120 frames, 4 vCPU VM, against main (`b055125`). "Worst frame" is the slowest broadphase frame, which is the frame with a rebuild.

| Run | Broadphase ms, worst frame (main) | Broadphase ms, worst frame (this) |
|---|---|---|
| 1 | 5.15, 40.42 | 3.92, 25.40 |
| 2 | 4.87, 39.67 | 3.69, 20.05 |
| 3 | 4.19, 48.65 | 3.57, 19.86 |

The rebuild hitch halves (about 40 to 45 ms down to about 20 ms) and the average broadphase drops by about 1 ms. Grounded counts, both digests and all goldens are unchanged. `TreeRebuildBench` at 20k boxes, one thread: staged 4.70 ms against serial 4.92 ms, no allocation.

Stage times for one rebuild at 4 workers: id gather 0.8 ms (serial), load 0.5, the single root split 2 to 2.5, the two level-1 splits 1 to 1.5, deeper levels about 0.5 each, subtrees 5 to 6.5, finish 2 to 3 (layout and slide 0.6, cost 0.4, wide nodes 1.5). The root split is one task and the subtrees are about 22 ms of work, so the next cuts are a chunked root split and a faster `SplitVector`: perf shows it at 43% of a serial rebuild and `Partition` at 19%, both bound by stores into the bin accumulators and box swaps.

# Barrier: short spin, then park (`core/barrier-spin-park`)

`SpinBarrier.Wait` used to spin 64 times, then call `Thread.Yield` 96 times before parking. When other processes keep the cores busy, each yield can give away a whole scheduler timeslice, and a step pays that at every phase and solver color barrier. The wait now spins the same 64 times (`SpinWait(16)`, about 32 µs) and then parks on the monitor, with no yield phase. A longer pure spin (1024, the reverted PR 41) won under busy loops but took CPU from other managed threads and made `Py.Tests` about 40% slower. A budget that adapted to recent waits had the same problem (36 to 43 s), so it was dropped.

Paired runs, 4 vCPU VM, `Py.Bench solver 1000 2000 w=4` median step ms (1000 / 2000 bodies), and `dotnet test tests/Py.Tests -c Release --no-build` wall seconds:

| case | main (88b4639) | spin 64 then park | adaptive 64 to 1024 |
|---|---|---|---|
| idle, run 1 | 1.87 / 2.99 | 1.96 / 2.91 | 2.61 / 3.18 |
| idle, run 2 | 2.24 / 3.28 | 2.12 / 3.72 | 2.05 / 3.47 |
| idle, run 3 | 1.91 / 3.16 | 1.85 / 3.17 | 2.35 / 2.92 |
| 4 busy `yes` loops, run 1 | 91.96 / 91.60 | 10.91 / 14.49 | 11.52 / 17.26 |
| 4 busy `yes` loops, run 2 | 71.53 / 110.95 | 11.04 / 16.00 | 12.84 / 16.46 |
| Py.Tests wall, s | 24.4 / 19.1 / 21.5 | 20.6 / 20.1 / 21.3 | 42.9 / 36.4 / 40.9 |

# Character limits: what was measured and dropped (`character/grid-tests`)

Kept here so nobody retries these without new evidence. All on the 4-core Xeon VM, one thread unless noted, main `88b4639` to `c4152b1`.

## The update is compute-bound

`phases N frames`, uninstrumented `UpdateCharacter`, ns per character, two runs:

| Characters | Run 1 | Run 2 |
|---|---|---|
| 4,000 | 1512 | 1225 |
| 20,000 | 1148 | 1264 |
| 100,000 | 1340 | 1251 |

Flat from about L2 size to well past it, so shrinking per-character data (`CharacterState` 156 B, `CharacterProperties` 32 B, `StoredCharacterData` 32 B, `CharacterRestState` 48 B, 8 x 68 B `StatefulHit`, `StaticRegion` 32 B, `Body` 80 B) would buy little in index order.

Per-core budget at 100k: the main bench gives characters 147 / 152 ms at 1 worker, 92 / 96 at 2, 54 / 55 at 4 (2.7x), about 63 ms per frame in total at 4 workers against 16.6 ms. Per-worker busy time is within about 10% of the mean, so it is not load imbalance.

## Dropped

- **Grid snapshot of filters and query flags.** Gather's sample share fell by about 2 points, but the Body miss only moved into the sweep, which reads that Body anyway. Paired wall clock over 9 interleaved runs: ratio 0.996, faster in 5 of 9.
- **Updating characters in grid-cell order.** Shuffling only the update order costs 25 to 75% (1233 vs 2140, 1197 vs 1553, 1413 vs 1762 ns), but that is lost prefetch on each character's own data. With swap-remove the arrays stay dense, so index order is already best. Five interleaved rounds at 20k, cell vs index order: row-major spawn 1436 / 1497 / 1285 / 1326 / 1360 vs 1287 / 1158 / 1615 / 1583 / 1184; scattered spawn 1625 / 1529 / 1330 / 1641 / 1666 vs 1246 / 1300 / 1343 / 1386 / 1452. Digests match in every mode, so results do not depend on update order.
- **SIMD capsule-vs-box batch for the ground probe.** Per down sweep: 3.6 candidates, 1.5 pass the block test, 0.74 narrowphase calls (0.53 box, 0.21 capsule), 0.57 hits. Fewer than one call per sweep, so there is nothing to batch.
- **SIMD fast path for isolated characters.** Over 7.2M region gathers, 16.1% have no dynamic body besides the character itself, 9.4% have only the floor, and the mean is 1.99 dynamic bodies per region. The case covers too few updates to pay.
- **Inlining `BasicHit.From`.** About 0.5 point of samples.

Profile notes: in `phases 20000 120` the first ~3 s run at tier 0 (setup and warmup), so sample shares should skip them. In steady state the region gather is about half of Grounding (Gather 8.6%, GatherStatic 2.5%, Pack 2.1%, OverlapPruned 1.2% of samples), and the rest of the character profile is flat.

# Vehicle body load in place (`vehicles/load-in-place`)

## What changed

`VehicleWorld.Load` wrote each chassis as `chassis[v] = VehicleBody.Load(pose, motion)`. The 96-byte struct was built in a stack temporary and then block-copied into the span. The loop now calls `chassis[v].LoadFrom(pose, motion)`, which writes each field straight into the span slot. `VehicleBody.Load` keeps its by-value signature and calls the same `LoadFrom`, so both paths share one body with the same operation order.

## Results

Same machine, builds interleaved, pinned to one core, median of 41 rounds over 1024 cars, ns per vehicle:

| method | main c4152b1 | in place |
|---|---|---|
| VehicleWorld.Load | 38.2 / 38.3 / 38.3 | 7.9 / 7.8 / 7.9 |
| VehicleBody.Load | 43.7 / 42.8 / 43.0 | 40.1 / 39.7 / 48.5 |

`VehicleWorld.Load` is 4.8x faster. `VehicleBody.Load` still returns a copy, so it does not change. At 10k vehicles the load is about 0.3 ms of an 18 ms frame, under this VM's noise, so the whole-frame figure moves within noise (18.4 ms main, 18.4 ms branch).

Digests at 10k are identical for `--world` (8206849932D86005), `--round` (820A5C895F3A8B1F), `--solver` (7EA35711DEF4BE22), `--solver --round` (CF58D1385642D58D), `--parallel` (8206849932D86005) and `--parked` (7D06C75A6F57E4B5). `--verify` digests at 10k, 100k and 1M are unchanged. Goldens are identical at w1 and w4.

# Lane solver vectors by reference (`vehicles/lane-in`)

## What changed

`SolveLanes` cannot tier up (it uses `stackalloc`), so it is compiled once with full opts and no PGO. It passed `gravity` and `com` by value to `SolveConstants` and `Gather`. On x64 SysV a 12-byte `V3` travels in two XMM registers, so the JIT stored the three floats to stack slots one at a time and read the first two back with one 8-byte load. That load cannot be forwarded from two 4-byte stores and stalls until the stores retire. `perf annotate` put 15% of the `SolveLanes` samples on those reloads. `Solve`, `SolveLanes`, `SolveScalar`, `SolveConstants` and `Gather` now take `in V3` (and `in Q` for the inertia frame), so each call passes an address. The public `VehicleSimulation.Step` keeps its by-value `V3 gravity`.

## Results

Scanning the JIT output of every optimized method in a `--world` run, `SolveLanes` had 4 of these repacks and now has 0. The other matches are small methods that are inlined on the hot path.

Builds interleaved on the same VM, median ns per vehicle:

| method | main | `in` |
|---|---|---|
| VehicleSimulation.Step 2 substeps (8 pairs) | 818 | 810 |
| VehicleSimulation.Step 12 substeps (8 pairs) | 2160 | 2144 |
| VehicleSimulation.Solve 1 substep (10 pairs) | 236 | 238 |

The gain is about 1% of a step, which is the size of the stall. The single-substep path, which uses `SolveScalar`, is unchanged. Digests at 10k are identical for default, `--round`, `--solver`, `--solver --round`, `--parallel`, `--parked` and `--substeps 12`; `--verify` at 1k, 10k, 100k and 1M is unchanged; goldens are identical at w1 and w4.

# Vehicles at scale (`vehicles/bench-world-workers`)

## Bench fix

`Py.Vehicles.Bench --world --solver --parallel` stepped the vehicles on all cores but called `World.Step()`, which is one worker, so the rigid-body half of the frame stayed serial. The test fleet now calls `World.Step(Environment.ProcessorCount)` when it steps in parallel. Digests are unchanged (the world step is deterministic across worker counts), and the vehicle tests that compare parallel against serial now cover a multi-worker world step too.

## Scaling, `--world --solver`, 4 vCPU VM

| vehicles | one core, best | ns per vehicle | 4 cores, world on 1 worker, best | 4 cores, world on 4 workers, best |
|---|---|---|---|---|
| 1k | 2.62 ms | 2620 | 3.28 ms | 3.39 ms |
| 10k | 20.0 ms | 2000 | 7.65 ms | 7.27 ms |
| 50k | 100.1 ms | 2002 | 46.3 ms | 37.4 ms |

Medians on this VM run 15 to 40% above the best frame, so the best frame is the steadier figure. Cost per vehicle is flat from 10k to 50k on one core. At 1k the fixed cost of the world step is a larger share, and 4 cores lose to 1. At 50k, 4 cores give 2.2x with the world step on one worker and 2.7x with it on four.

## One-core split and profile

At 50k the one-core frame is about 61% vehicles, 38% store, reactions and `World.Step`, and 1% broadphase. Steady-state samples (after the first 4 s of tier-up):

| function | 10k | 50k |
|---|---|---|
| Bvh.Sweep (wheel rays) | 14.3% | 17.6% |
| VehicleSimulation.Prepare | 13.3% | 11.4% |
| StepGroup (lane friction) | 8.0% | 9.3% |
| VehicleWorld.StepRange | 5.0% | 5.8% |
| SolveLanes | 3.6% | 4.7% |
| Control | 3.5% | 4.4% |
| M.SinCos | 3.0% | 3.9% |
| Narrow.RayBox | 3.5% | 3.8% |

The ray traversal is the only part whose share grows with the fleet, from 14% to 18%, as the tree gets deeper. Everything else is flat. With 4 cores the main thread still runs `Store`, `ApplyReactions`, the broadphase update and the bench's own bookkeeping alone, which is what stops the 50k case short of 4x.

# Skip cars with no reaction to push (`vehicles/reaction-skip`)

## What changed

`VehicleWorld.ApplyReactions(ref World, contacts)` runs on one thread after the parallel vehicle step and reads every 92-byte `WheelContact` to find the few that stand on a dynamic body. At 50k cars that is 18 MB a frame. `perf annotate` put 83% of its samples on the first load of each contact, so it was bound by memory bandwidth, not work. `StepRange` now counts, while the vehicle's contacts are still in L1, how many of them stand on a body that will take a push, and stores the count in a new `VehicleTelemetry.Reactions` byte (the struct stays 24 bytes; it used padding). A new overload `ApplyReactions(ref World, specs, telemetry, contacts)` skips cars whose count is 0 and runs the unchanged per-contact code on the rest. The fleet, the bench and the golden scenes use it.

## Results

Steady-state samples at 50k cars, `--world --solver`, one core:

| function | main a47df9c | skip |
|---|---|---|
| VehicleWorld.ApplyReactions | 1.87% | 0.09% |
| VehicleWorld.StepRange (now also counts) | 6.3% | 6.9% |

On one core that is about 1.2% of the frame. With 4 cores the count runs in the parallel part and the serial reaction pass goes away: best frame at 50k over three interleaved runs is 37.6 / 37.4 / 38.2 ms on main and 35.6 / 34.3 / 38.0 ms with the skip. In cache (1024 cars, method bench) the reaction pass goes from 5.2 ns per car (1.3 ns per wheel) to 1.3 ns per car.

Digests at 10k are identical to main for default, `--round`, `--solver`, `--solver --round`, `--parallel`, `--parked`, `--substeps 12` and `--solver --parallel`; `--verify` at 1k to 1M is unchanged; goldens are identical at w1 and w4. A new test checks the count against the contacts and that both overloads push the same bits in the same order with cars on dynamic platforms.

# Store chassis motions on worker threads (`vehicles/parallel-store`)

## What changed

`VehicleWorld.Store` ran on one thread after the parallel vehicle step. For each car it read the spec (for `Disabled`), the body flags (for sleep) and the telemetry, wrote the chassis velocity into the world `Motion`, and added a zero push to wake a sleeping chassis. Pushes share one buffer, so it could not run in ranges. `StepRange` now records the decision in a new `VehicleTelemetry.Store` byte (`Skip`, `Write` or `WriteAndWake`; the struct stays 24 bytes) while the spec and body flags are already loaded. Two new methods split the work: `StoreMotions(in World, bodies, chassis, telemetry, start, end)` writes motions only, reads no spec and no body flags, and touches no other car, so its ranges can run on separate threads; `Wake(ref World, bodies, telemetry)` then adds the wake pushes on one thread, in car order. Together they give the same motions and the same pushes in the same order as `Store`, which stays as it was. The store phase needs its own barrier after the vehicle step, because during `Step` a wheel resting on another car reads that car's velocity from the world. It cannot go inside `World.Step`'s worker phases without a core hook. The test fleet runs the store on workers from 8192 cars up and on one thread below that.

## Results

Store phase only, timed inside real 4-core frames, alternating serial and worker store frame by frame on the same fleet (median of 100 each, two runs):

| cars | serial `StoreMotions` + `Wake` | worker `StoreMotions` + serial `Wake` |
|---|---|---|
| 1,000 | 0.014 / 0.029 ms | 0.040 / 0.065 ms |
| 10,000 | 0.125 / 0.144 ms | 0.108 / 0.131 ms |
| 50,000 | 1.18 / 1.38 ms | 0.70 / 0.85 ms |

The old `Store` took 2.1 ms at 50k in the one-core split; about 0.65 ms of that was the spec read alone. On one core the whole frame is unchanged, because `World.Step` then loads the body lines that `Store` used to load. Whole 4-core frames, alternating old `Store` and the new path on one fleet, 150 frames each (median, two runs): 1k 7.19 / 4.67 ms against 7.19 / 4.38 ms, 10k 11.2 / 12.0 ms against 11.7 / 12.3 ms, 50k 58.4 / 62.9 ms against 55.8 / 60.4 ms. The VM's noise is larger than the 1k and 10k differences; at 50k the median drops by about 2.5 ms. In cache (1024 cars, method bench, `DOTNET_TieredCompilation=0`) `Store` is 12.6 ns per car, `StoreMotions` 9.0 ns and `Wake` 0.7 ns. With tiered compilation the method bench reads `Wake` at about 10 ns, because it stays on its first-tier code for that run; the frame bench does not show this.

Digests at 10k are identical to main for default, `--round`, `--solver`, `--solver --round`, `--parallel`, `--parked`, `--substeps 12`, `--solver --parallel` and `--solver --parallel --parked`; `--verify` is unchanged; goldens are identical at w1 and w4 (the golden scenes still call `Store`). A new test runs `StoreMotions` over two ranges in reverse order plus `Wake` against `Store` every frame, bit for bit, with resting, waking and disabled cars.

# Layer filters on the dynamic tree (`vehicles/wheel-sweep`)

## What changed

At 50k cars the wheel rays' walk of the dynamic tree (`Bvh.Sweep` from `World.CastRays`) was the only part of a vehicle frame that grew with the fleet: 14% of one-core samples at 10k and 15 to 18% at 50k, about 105 ns per ray over 4 internal nodes and 2.3 items. A warm second pass over the same rays cost 75% of the first, so it was bound by the per-node work rather than memory. Every item it reached was a chassis that `SolidRayVisitor` then rejects by filter.

`Bvh.Layered` (off by default; the vehicle test fleet and bench turn it on for `World.DynamicTree`) keeps one `Filter` per wide child slot: the OR of `BelongsTo` and `CollidesWith` of every body below it, and the group index when all of them share it. A slot whose bodies mix a positive group with others is marked mixed and is never skipped by a query with a positive group. `Bvh.SweepLayered` is `Bvh.Sweep` with one extra test per node: the four slot filters are checked against the ray's filter and rejected slots are dropped from the ray mask. Skipping is exact, because the visitor rejects such a body first, with no side effects, so hits, their order and every later `maxFraction` are the same bits. The unions are computed bottom-up from the bodies after every build, refit and no-move broadphase update (`World.RefreshLayers`), so they follow `ModeSpan` filter changes; they are invalid (and the sweep falls back to `Sweep`) whenever the tree's build count changed since the last refresh.

## Results

Paired in one process, alternating the flag every 2 frames, median frame, `--world --solver` (4 vCPU VM):

| cars | 1 core plain | 1 core layered | 4 cores plain | 4 cores layered |
|---|---|---|---|---|
| 1k | 3.57 ms | 3.07 ms (-14%) | 2.96 ms | 2.72 ms (-8%) |
| 10k | 35.5 ms | 30.1 ms (-15%) | 17.5 ms | 15.5 ms (-12%) |
| 50k | 131.8 ms | 108.7 ms (-18%) | 53.3 ms | 48.3 ms (-9%) |

One-core samples at 50k: the dynamic sweep goes from about 15% to 2.1% (`SweepLayered`); the static tree sweep is unchanged. Refreshing the unions costs about 3.5 ns per body (14 us for the 4096-body pile in `LayeredRayBench.RefreshLayers`), about 0.2 ms a frame at 50k. In the pile (rays straight down through a mixed stack, a filter that accepts one body in eight) the per-ray cost is the same within noise, since nearly every slot holds an accepted body.

Dropped on the way, all bit-identical and all slower or no better: the indexed grid on the dynamic tree (the grid build adds about 11 ms of broadphase at 50k), a hoisted SIMD ray walk (80 ns against 55 ns per ray in a micro bench), and tracing packets of 4 rays through the union of their boxes and replaying per ray (13% plus 4.7% of samples against 15%).

Digests at 10k are identical to main for all nine flag sets, `--verify` is unchanged, and goldens are identical at w1 and w4. New tests cast 6000 random rays with random filters (including zero, default, negative and positive groups) at 900 bodies with and without layers after a build, 30 steps, a filter change and a rebuild, under three seeds, and compare every hit field bit for bit; others check that a filter span reaches the unions when nothing moves and that a positive-group query finds its body in a mixed node.


# Step start in the parallel bounds pass (`core/apply-external`)

## What changed

`World.Step` started with `ApplyExternal` on the main thread: the pushes, `WakeForced`, `ApplyForces`, then a damping loop over every body. `WakeForced` and the damping loop each walked all 80-byte `Body` records, and `perf annotate` put 97% of `WakeForced`'s samples on the load of the sleeping flag. Right after it, the `MovedBounds` phase walked the same records again on the workers. At 50k cars `ApplyExternal` was about 0.9% of one-core samples, all of it serial.

- Damping now runs inside the bounds phase (`StepPhase.DampMovedBounds`, `StepKernels.DampMovedBounds`), per body, just before that body's bounds. Nothing between the two reads velocities (the bounds use only the pose), each body is damped with the same expressions and the same filter as before, and no body depends on another, so the bits are the same at any worker count.
- `WakeForced` first scans the six force and torque columns (24 bytes a body, 8 or 4 bodies a step with `Vector256` or `Vector128`, a scalar loop otherwise) with `WorldKernels.NextForced`, and reads a body's flags only where a force is not ±0. It wakes the same bodies in the same order.

## Results

Time from the start of `ApplyExternal` to the end of the bounds phase, paired in one process (old and new code alternating every 2 frames), median, `--world --solver`, two runs:

| cars | 1 core old → new | 4 cores old → new |
|---|---|---|
| 1k | 0.045 → 0.029 ms | 0.17 → 0.16 ms |
| 10k | 0.37 → 0.26 ms | 0.36 → 0.27 ms |
| 50k | 2.3 → 1.6 ms | 1.9 → 0.72 ms |

At 1k on 4 cores the phase barrier dominates. Whole frames are 60 to 180 ms at 50k on this VM, so the 0.7 to 1.2 ms saved is inside frame noise. One-core samples at 50k: `ApplyExternal` + `WakeForced` + `ApplyForces` go from about 1750 to 130; the bounds pass grows from about 1230 to 1630. `StepKernelBench.NextForced` scans 4096 bodies in 1.2 us.

Digests at 10k are identical to main for all nine flag sets, `--verify` is unchanged, the 50k pile digest is the same at 1 and 4 workers, and goldens are identical at w1 and w4. A new test checks `NextForced` against the scalar rule for every start and length up to 70, with ±0, NaN, infinities and denormals in the columns.

# Layered rays fall back after hand edits (`core/layer-failsafe`)

## Retained filters

The first writable `World.BodyRef` for a slot invalidates the active unions. Distinct slots have separate exposure bytes, including when layering is off, because a reference can outlive a later opt-in. The first exposure while the cache is valid clears its shared validity word atomically. Growing body storage resets tracking. A restore in the same allocation keeps exposure bytes for surviving slots and discards the truncated tail. Explicit filter edits invalidate shared unions even when layering is off on the writer, since a reader may still have it enabled. Removing a body clears its byte. Static slots never enter the dynamic checks.

Refresh stores up to 512 dynamic slot IDs and exact filters in the shared layer allocation after the node unions (16 bytes per check, capacity reserved at tree preparation). A read copy sees the same snapshots through an owner refit. Tree walks allow eight exact comparisons per ray and at most 512 checks. A mismatch selects the plain walk. Above 512, affected leaves accept every mask and group. If at least half the dynamic slots are exposed above that limit the walk uses no layer masks.

For a uniform batch with one eligible static target, a nonpositive query group can exclude the dynamic tree by membership alone. When the root excludes the query, the batch reads the live membership bits of exposed slots. Above 512 exposures the conservative unions already include those slots. When all unions are open, the batch can instead read the entire dynamic ID list, rejecting the shortcut early on a match in the first 16 slots. Each ray budgets 128 membership reads. Positive groups can force a hit even with disjoint masks, so the shortcut uses up to 16 exact comparisons per ray or falls back. Static geometry still uses live filters. No query writes the cache.

With one to three rays the single-static shortcut requires layering and more than eight exposed dynamic slots per ray, up to 32 total. Within the eight-check budget the tree walk can already prune. Four or more rays keep the full batch shortcut.

Local .NET 10.0.404, Release Linux x64, CPU 7, tiering off. Median of seven alternating processes per version, 21 timed samples per process after ten warmups. Same 4096-box setup and deterministic inputs as `LayeredRayBench` (floor plus random boxes, every eighth box in layer 4), with the wheel filter added. Times in µs per 1024 rays, **32 per call / 1024 per call**. The plain row disables layering. Zero managed bytes in the timed ray passes and refresh. These are local samples.

| Exposed dynamic slots | Mixed (1,5) a5a35a9 | Mixed revised | Wheel (1,1) a5a35a9 | Wheel revised |
| --- | ---: | ---: | ---: | ---: |
| Plain | 167 / 166 | 168 / 169 | 160 / 159 | 167 / 162 |
| 0 | 208 / 204 | 213 / 209 | 33 / 32 | 34 / 33 |
| 1 | 215 / 204 | 215 / 209 | 33 / 32 | 34 / 33 |
| 2 | 195 / 192 | 210 / 204 | 91 / 92 | 34 / 33 |
| 64 | 188 / 181 | 230 / 209 | 121 / 120 | 37 / 33 |
| 512 | 185 / 184 | 243 / 210 | 145 / 142 | 61 / 34 |
| 4096 | 238 / 226 | 169 / 171 | 232 / 226 | 161 / 163 |

With the floor and one dynamic slot exposed, wheel batches went from 89 / 90 to 34 / 33 µs. At 4096 dynamic exposures the wheel refresh went from 9.9 to 5.5 µs. Mixed queries accept one in eight boxes and plain traversal won here. The earlier unbounded check (bc913e9) took 249 / 40 µs for dense wheel queries and 662 / 226 µs for dense mixed queries. Large selective batches can benefit from checking every filter, at a cost proportional to the number of exposures for every call.

Read with `world.Bodies[id]` and use `world.TrySetCollider(id, body.Shape, body.Material, filter)` for filter changes to keep the watched set small. Direct buffer writes need an explicit `UpdateBroadphase` before querying.

`StepKernels.MovedBounds` and `StepPhase.MovedBounds` are gone; `DampMovedBounds` replaced them in `core/apply-external`.

The fuzz test now also rewrites half the filters through `BodyRef` after a step and compares every hit bit for bit without a refresh, then again after the next step. It exercises immediate invalidation. A second test checks that one hand-edited body is hit at once and still after the next step.

Three more ways to leave the unions stale were found in review and closed in `core/layer-holes`, each with a test that failed before:

- Filters changed while `Layered` was off and then switched on again. `Layered` is now a property; switching it off drops the unions, so rays take the plain walk until the next broadphase update.
- `World.ApplySpans` called by hand. Applying spans now counts as an edit.
- A body removed and another one added in the same slot before the next update. `CastRays` uses the unions only while the tree was built for the current set of bodies.

# Contact impulse tallies out of the contact block (`core/contact-cold`)

## What changed

`ContactBlock` carried `MaxN` and `TotalN` (32 floats each, 256 of its 2,624 bytes). They are read only for restitution and contact reports, yet `Prepare` zeroed them for every point of every lane, so a 50k pile wrote about 4.4 MB a frame that nothing read back.

- They now live in their own 64-byte aligned buffer, `ContactImpulses` (256 B per block, `DynamicsScratch.Impulses`, one entry per `ContactBlock`). The block is 2,368 B (37 cache lines instead of 41).
- `Prepare` zeroes a lane's tallies only when that lane is bouncy (restitution above 0) or is a contact that reports (`Report` set, not a trigger). Those are the only lanes `RestitutionLane` and `ManifoldImpulse` read. `ColorContacts` zeroes the padding lanes, as `ZeroLane` did before, so `RestitutionLane` still skips them whatever stale restitution sits in the cold array.
- The solver kernels (`WarmStartLanes`, `SolveLanes`, `WarmStartLane`, `SolveLane`, `RestitutionLane`, `WarmStartBlocks`, `SolveBlocks` and the narrow and wide paths) take a `ContactImpulses*` beside the blocks, indexed by the same block number. They touch it only when `track` asks for it, exactly as before.

Lanes that neither bounce nor report may hold stale tallies while another pair in the step tracks; nothing reads them, and the blocks are not part of a snapshot or the digest.

## Results

All six goldens are byte-identical at `-w 1` and `-w 4`; `solver 1000 10000 50000 nosleep` gives 63865E0DA8E586B4, 65CA2907805109A8 and DD31396B3A3B3BBE at 1 and 4 workers with 0 bytes allocated; `phases 20000 120` gives 8ABCB6071AC32EF8 and `phases 100000 30` gives E4D584C664162D69.

`Py.Bench stages N nosleep <stage>`, one worker, main and branch run as separate processes in turn, two processes each, every number a median of 21 (4 vCPU VM; the same binary moved by up to 50% between processes, so read only the large gaps):

| bodies | prepare main ms | prepare branch ms | solve main ms | solve branch ms |
|---|---|---|---|---|
| 10k | 3.08 to 3.82 | 3.17 to 3.60 | 1.81 to 2.82 | 2.07 to 2.64 |
| 50k | 21.4 to 23.8 | 18.6 to 22.7 | 10.7 to 27.2 | 10.6 to 20.9 |
| 200k | 95.9 to 114.1 | 91.8 to 106.0 | 78.1 to 104.4 | 81.8 to 114.4 |

Prepare is about 10 to 15% faster at 50k and 200k (typical 23 to 19.5 ms at 50k), as expected from writing about 10% fewer bytes. Solve and whole frames are inside this VM's noise: in the common case solve never touched the two arrays, so it streams the same bytes minus four lines per block the prefetcher may have pulled in. The cold split leaves 200k solve well above 10k per manifold, so the next step is still the Morton order plus cache-blocked wavefront from #52.


# Clip planes up front and the contact block at its real size (`core/perf-narrow`)

## What changed

- `Contacts.Clip` computed each reference edge's side plane (a cross product, a square root and a divide) inside the loop that clips the incident polygon, so every square root and divide waited on the previous edge's data-dependent clipping branches. The planes are now computed for all edges first (into `stackalloc` scratch, with a per-edge skip flag for degenerate edges), then the clipping loop reads them. Same expressions in the same order, so the bits are main's; only the planes of edges after the polygon is already empty are now computed and ignored. `[SkipLocalsInit]` on `Clip` and `BoxPair` (every scratch slot is written before it is read).
- `ContactBlock` kept `Size = 2624` after `core/contact-cold` moved the 256 bytes of impulse tallies out, so every block still carried 256 bytes of padding. It is now `Size = 2368` (37 cache lines, still a multiple of 64): about 4.4 MB less to write in `Prepare` and stream in the solver at 50,000 boxes.
- `BoxPairCorpusTests` pins the raw bits of 200,000 random box pairs (sizes, bevels, axis-aligned, nearly parallel and random rotations, touching, overlapping and separated) through `Contacts.BoxPair`, taken from main before the change.

## Results

Every golden byte-identical at `-w 1` and `-w 4`; `solver 1000 10000 nosleep` gives 63865E0DA8E586B4 and 65CA2907805109A8, `solver 10000 w=4` 74228CCD738E91B2 (main's); 0 B allocated.

`Py.Bench stages 50000 nosleep <stage>`, one worker pinned with `taskset -c 2`, main and branch as alternating processes, each number a median of 21:

| stage | main ms | branch ms |
|---|---|---|
| narrow | 65.49, 65.65, 65.56 | 62.32, 61.62, 62.40 |
| prepare | 18.06, 18.34, 19.09, 19.04 | 14.00, 17.07, 16.34, 16.51 |
| solve | 17.73, 17.38, 10.88, 17.94 | 11.55, 17.91, 10.66, 17.61 |

Narrowphase is about 5 % faster and prepare about 10 % faster; solve stays inside this VM's bimodal noise (the same binary lands near 11 or near 17 ms from process to process). Whole 50k frames moved by 20 % between runs of the same binary in this window, so no frame-level number is claimed.

## Tried and dropped

- `BoxPair` with the 15 axis tests written out as straight-line code (nine `r` locals, an inlined edge helper, no `stackalloc`): bit-identical, but narrowphase 67.9 to 68.4 ms against 64.9 to 65.9 on main. With the edge helper not inlined: 87.6 to 88.6 ms.
- `BoxPair` with the nine edge-axis norms computed before the edge loop (the trick that helped `Clip`): 63.8 to 64.6 ms, slower than `Clip` alone (61.6 to 62.4).
- `perf annotate` of `BoxPair` shows its cost spread over about a thousand instructions with no instruction above 4 %; the next real cut in narrowphase is not computing the manifold at all (persistent contacts, opt-in today, see #52).

# Optimised code from the first second (`core/perf-warm`)

## What was wrong

The .NET JIT compiles a method quickly first (tier 0, no inlining) and recompiles it with full optimisation after 30 calls, but only once no new method has been compiled for 100 ms (`TC_CallCountingDelayMs`). Every newly compiled method restarts that wait, and with dynamic PGO a hot method goes through tier 0, an instrumented tier and then tier 1. In py's benchmarks the step therefore ran on tier-0 code for about 2.5 s; in a game server, which keeps compiling new code as players join and new paths run, it can stay there longer. `DOTNET_JitDisasmSummary=1` on `solver 256 256` shows `ContactSolver.SolveWide`, `StepShared.Colors` and `World.Advance` reaching tier 1 only after roughly 600 ticks, and a profile of the slow ticks is full of `V3.op_Addition`, `V3..ctor` and `Y3.op_Multiply` compiled as separate tier-0 calls.

## What changed

- `Directory.Build.targets` sets `System.Runtime.TieredCompilation.CallCountingDelayMs = 0` (a `RuntimeHostConfigurationOption`, written to `runtimeconfig.json`) for py's executables (`Py.Bench`, `Py.Character.Bench`, `Py.Vehicles.Bench`, `Py.Golden`, `Py.Audit`) and test projects. `Py.Micro` is left alone because BenchmarkDotNet runs its own warm-up.
- README has a "Hosting on .NET" section with the same item for apps that run py. A library cannot set this for its host.
- No library code changes, so no result or golden changes.

## Results

One worker pinned with `taskset -c 1`, settled ms per step (mean of the last 60 of 300 ticks) for each scene in the order run, digests unchanged in every row:

| run | default | delay 0 | tiering off |
|---|---|---|---|
| `solver 256 256 256`, scene 1 / 2 / 3 | 4.05 / 4.02 / 1.19 | 0.52 / 0.53 / 0.52 | 0.55 / 0.55 / 0.54 |
| `solver 1000 10000 1000`, scene 1 / 2 / 3 | 3.02 (median tick 14.34) / 26.84 / 2.17 | 2.15 / 26.87 / 2.14 | 2.36 / 29.48 / 2.36 |

`Py.Character.Bench 2000 60`: 18.75 and 17.40 ms per frame by default, 2.61 and 2.08 ms with the delay at 0. `Py.Vehicles.Bench` (2 sub-steps, one core): 1,000 vehicles 7.50 ms per frame by default, 0.88 ms with the delay at 0; at 10,000 and above, where the run is long enough to tier up, both are the same within noise. Turning tiering off (`TieredCompilation=0`) also removes the slow start but runs about 8 to 10 % slower once warm (no dynamic PGO), so the delay is the better knob.

The first tick costs a little more JIT (worst tick 67.6 ms against 54.3 ms in `solver 256`), and the test suites take the same time.

## Tried and dropped

- `[MethodImpl(AggressiveOptimization)]` on the 221 py methods that have loops or more than 40 lines (through a `(MethodImplOptions)512` constant, since netstandard2.1 lacks the name): the first scene was fast (0.65 ms at 256 boxes), but small methods without the attribute stayed on tier 0 behind it and the warm step was about 20 % slower than with the delay at 0. Changing the host setting is simpler and loses nothing.

# Tried on 19 Dec and dropped (no change merged)

Each was bit-identical where it touched library code (digests checked); none was faster on the 4 vCPU Xeon VM.

- **Colouring from a one-byte "moves" array** instead of reading `BodyState.InvMass` (64-byte rows, 3.2 MB at 50,000 bodies) for both bodies of every manifold: the colour phase at 50,000 boxes on 4 workers stayed at 1.9 to 3.0 ms against 2.5 to 3.0 on main. Its cost is the stream over the manifolds and the second slot pass, not the mass lookups.
- **Prepare in block order.** Prepare walks pairs in key order and writes each manifold into a lane of a block chosen by colour, so the writes are scattered across the 40 MB of blocks. A pair pass that records each manifold's pair and warm-contact range, then a pass over slots in block order (every block filled lane after lane), gave the same bits but took 31 to 57 ms against 16 to 19 ms: reading manifolds, pair infos, bodies and materials in random order costs far more than the scattered writes.
- **Body order for the solver (#52 item 2, first check).** Creating the 50,000-box pile column by column (each stack's boxes next to each other) instead of layer by layer moved `stages 50000 nosleep solve` by less than the run-to-run noise (10.3 to 15.6 ms against 12.0 to 14.9). A Morton-ordered solver index is not worth building on this evidence at 50,000 bodies.

## Point queries and gameplay regressions, 21 Dec 2026

`WorldQueryBench` steps a 1,024-box pile for 60 ticks and queries 256 fixed positions per invocation. The baseline registers a zero-radius sphere once before the benchmark. Each path uses a 1 m range and the same positions. On a Ryzen 5 8500G running .NET 10.0.14 x64, two pinned runs gave these mean times per query.

| Benchmark | 15 iterations | 16 iterations of 1,048,576 queries | Managed bytes per query |
|---|---:|---:|---:|
| PointViaSphere | 320.2 ns | 309.4 ns | 0 |
| PointClosest | 253.2 ns | 274.2 ns | 0 |
| PointCollector | 242.2 ns | 309.4 ns | 0 |

The direct closest overload took 11–21% less time on this workload. The first run used short iterations of about 32–40 ms. Use the longer run for planning. The generic collector matched the baseline in that run. A preliminary unpinned run was noisy. This measures point queries only. The existing shape-distance path is still used for finite colliders.

```sh
taskset -c 5 dotnet run -c Release --project benchmarks/Py.Micro -- --filter '*WorldQueryBench.Point*' --job short --warmupCount 6 --iterationCount 16 --invocationCount 4096 --unrollFactor 16
```

`PointQueryTests` compares 480 samples across rotated convex, compound, mesh and heightfield targets. The warm allocation test runs 4,096 queries. JIT output for `Py.Narrow:DistancePoint` shows a point primitive passed to the convex distance kernel or the leaf traversal. The caller does not add a shape. The full arcade verifier, including recording, JSON and startup, took 4.04 s in one Linux `perf stat` run with 20.80 billion user cycles, 47.14 billion instructions, 109.7 million cache misses and 87.7 million branch misses.

Two gameplay fixes intentionally change outcomes.

- Contact preparation clears per-tick maximum impulse. Clearing it again during later warm starts discarded the earlier impact. A frictionless sphere arriving at 6 m/s could stop at a perfectly elastic wall. The regression covers 257 spheres at nine offsets, a partial SIMD block and both single- and multi-worker stepping. Two bouncy pile fixtures changed. All seven updated digest streams matched byte-for-byte at one and four workers. Old replays that include these impacts may diverge. Keep peers and replay versions aligned.
- The character step probe now checks the surface rise along the character’s up axis. In a sweep of 60 starts at a 40 cm riser, a 20 cm step limit admitted 23 unintended ascents before the fix and zero after it. A 50 cm limit admitted all 60 in both runs. The step microbenchmark allocated zero warm bytes. Paired timing differences varied in sign, so this is a correctness change.

## Rolling cylinders and incident faces, 21 Dec 2026

The incident face on the second body must face the reference surface. When the first body supplied the reference normal, the clipper selected the far side of the second body. A horizontal cylinder on a box could receive only one fallback contact. Both body orders now produce two supports, including with a bevel. Six of the eight new test cases failed before the fix. All eight cases pass with it.

A sweep of 480 launches used floor half-thicknesses of 0.1, 0.25, 0.5 and 1 m, 12 and 20 cylinder sides, five tilts, three speeds and four spin rates. The centre of a pin fell more than 5 cm below the surface while over the lane in 112 cases before the correction and zero after it. The mixed-body stress test now has a larger floor so a pin can travel beyond 50 m without leaving the scene. All original checks on finite positions, height and repeatability remain.

A local .NET 10 check pinned to one Ryzen 5 8500G core alternated five processes per build. Each process measured nine batches of 16,384 calls after two warmups with tiered compilation disabled. The table shows the median of the process medians. Other work was running on this host and the ranges overlapped. These timings support no speedup claim.

| Contact against a flat box | Before | After | Managed bytes per warm call |
|---|---:|---:|---:|
| Horizontal cylinder, 0.16 m radius, 0.68 m half-height | 1,658 ns | 1,669 ns | 0 |
| Horizontal capsule, same radius and half-segment | 239 ns | 234 ns | 0 |

The corrected contact changes the pile, persistent pile and soak replay digests, plus the mixed volume and volume kernel reference values. The other four replay fixtures are unchanged. Keep all peers on the same simulation revision and start a new replay after upgrading.
