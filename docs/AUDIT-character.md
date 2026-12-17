# Py.Character audit

Checked against the performance rules in AGENTS.md on 2026-12-17 (pull request 8). Numbers: 4-core Xeon 2.3 GHz, .NET 10.0.16, x64.

## Method

- **Purity:** No `Py.Character` type has a static field that changes. All work is in `static` methods. The update and query kernels take one `ref CharacterStep` argument. That step holds pointers to the world, the character system, the per-thread `CharacterContext` scratch and the character's index. The kernels write only that character's state, the context's scratch and the context's deferred impulses. Any range of characters can run on any thread. Results are bit-identical regardless of update order or thread count (`DeterminismTests`).
- **Allocation:** The scene bench checks `GC.GetAllocatedBytesForCurrentThread` and gen0 counts over 300 frames, and records 0 B with 0 GCs. `Buf<T>` grows only on setup or when a scratch list first exceeds its capacity.
- **Benchmarks:**
  - `methods` gives ns per call for the pure math, with outputs verified first.
  - `phases` gives ns per character for each update phase, with a digest check against `UpdateCharacter`.
  - The default mode is the scene bench: 10k or 100k characters on 1 and 4 workers, timing characters, broadphase and the other per-tick work.
- **Profile:** `perf record -e cpu-clock` plus `perf inject --jit` (there are no hardware counters in this VM), and `DOTNET_JitDisasm` on `CastCandidates`.

## Pure math (`Py.Character.Bench methods`)

| Method | ns/op | Alloc |
|---|---|---|
| CharacterMath.ProjectOnVector | 5.8 | 0 |
| CharacterMath.ReorientVectorOnPlaneAlongDirection | 21.6 | 0 |
| CharacterMath.ReverseProjectOnVector | 18.8 | 0 |
| CharacterMath.AngleRadians | 18.1 | 0 |
| CharacterMath.Exp | 7.6 | 0 |
| CharacterMath.ClampToMaxLength | 9.0 | 0 |
| CharacterMath.GetSharpnessInterpolant | 11.8 | 0 |
| CharacterMath.ProjectVelocityOnGrounding | 28.6 (was 45.9) | 0 |
| CharacterMath.LookRotationSafe | 79.9 (was 82.1) | 0 |
| CharacterMath.CreateRotationWithUpPriority | 148.4 (was 166.0) | 0 |
| CharacterMath.SetRotationAroundPoint | 35.0 | 0 |
| CharacterMath.CalculatePointDisplacement | 51.8 | 0 |
| CharacterMath.CalculatePointDisplacementFromVelocity | 184.3 | 0 |
| CharacterMath.GetAxisSystemFromForward | 23.6 | 0 |
| CharacterMath.CalculateAngleOfHitWithGroundUp | 84.8 | 0 |
| CharacterMath.AddVariableRateRotationFromFixedRateRotation | 136.2 | 0 |
| CharacterControl.GetSlopeAngleTowardsDirection | 43.6 | 0 |
| CharacterControl.StandardGroundMoveInterpolated | 49.5 | 0 |
| CharacterControl.StandardGroundMoveAccelerated | 79.1 | 0 |
| CharacterControl.StandardAirMove | 33.8 | 0 |
| CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane | 78.1 | 0 |
| CharacterControl.InterpolateVelocityTowardsTarget | 11.7 | 0 |
| CharacterControl.ApplyDragToVelocity | 4.2 | 0 |
| CharacterControl.StandardJump | 25.8 | 0 |
| CharacterControl.SlerpRotationTowardsDirection | 250.1 (was 267.5) | 0 |
| CharacterControl.SlerpRotationTowardsDirectionAroundUp | 261.7 (was 279.3) | 0 |
| CharacterControl.SlerpCharacterUpTowardsDirection | 143.5 | 0 |
| BodyMath.PointVelocity | 52.7 | 0 |
| BodyMath.ApplyImpulse | 63.9 | 0 |
| BodyMath.SolveCollisionImpulses | 190.0 | 0 |
| SweepFilter.From | 19.4 | 0 |
| SweepFilter.MayHit | 92.6 | 0 |

The inputs are random rotations, so branches mispredict more than in play. The slerp and look-rotation costs are mostly `M.Slerp` (`Acos` plus three `Sin`) and `M.FromBasis`, which are in core.

## Update phases (`Py.Character.Bench phases 10000 120`)

| Phase | ns/char |
|---|---|
| Initialize | 25.7 |
| ParentMovement | 14.6 |
| ApplyRotationFromParent | 6.7 |
| Grounding (with GroundDetection, the region gather and the first cast) | 1373 |
| ControlVelocity (BasicRules) | 68.9 |
| ApplyExternalAcceleration | 9.9 |
| PreventGroundingFromFutureSlopeChange (with DetectFutureSlopeChange) | 253 |
| GroundPushing | 9.8 |
| MovementAndDecollisions (with MoveWithCollisions, SolveOverlaps, DecollideFromHit, ProcessCharacterHitDynamics, CharacterDefaults hooks) | 793 |
| MovingPlatformDetection | 14.4 |
| ParentMomentum | 7.2 |
| ProcessStatefulHits | 108 |
| RecordDeferred | 11.3 |

The query kernels (`CharacterQueries.CastAll`, `DistanceAll`, `RaycastClosest`, `CastClosestObstruction`, `FilterForMove`, `SortCastHits`) and the `CharacterDefaults` hooks are measured inside these phases. `CandidateBlocks` masks are verified bit for bit against the scalar path in `SimdTests` and are visible in the profile.

## Character-vs-character cast filter

`Py.Character.Bench phases` now prints region gathers per update (1.00) and the digest. Counting narrowphase calls showed 3.57 cast calls per update of which 1.47 hit, and 1.75 of the misses were against other characters' capsules: their boxes overlap the swept box, but the round shapes are clearly apart.

`SweepFilter.MayHit` is a conservative test for sphere and capsule pairs. It projects onto the plane across the target's axis, takes the distance from the target to the moving centre's path, and subtracts the moving segment's projected half length, which is a lower bound on the true distance. It rejects only when that bound exceeds both radii plus 1 mm and a relative slack, so it never drops a hit that `Narrow.CastShape` would find. `SweepFilterTests` checks this on 200,000 random pairs, including poses up to 2 km from the origin on each axis and grazing contacts, and the scene digest is unchanged.

- Narrow cast calls per update: 3.57 to 1.89; misses on capsules 1.75 to 0.07; hits unchanged at 1.47.
- 10k characters, 1 worker: 21.4 to 20.2 ms per frame (three interleaved runs each).
- 100k characters: within run-to-run noise. At that density the region query and the tree rebuild dominate.

On x86 the block masks now use `minps` and `maxps`. Their definition, `a < b ? a : b` and `a > b ? a : b` with the second operand returned for NaN and for equal zeros, matches the scalar `M.Min` and `M.Max` bit for bit, so `SimdTests` still compare equal. ARM keeps the compare and select form, because `fmin` and `fmax` propagate NaN and order the zeros differently.

## Per-tick system work (scene bench "other" timer, 100k characters)

`BeginRange(start, end)` (stored data plus deferred-range reset) and `WriteBack(ref world, start, end)` split by character range, and the bench runs them on the worker threads. Only `EnsureMaps` and `ApplyDeferredOrdered` stay serial, the second because impulses on shared bodies must apply in a fixed order. On 4 workers the other per-tick work, bench input generation included, drops from 9.6 to 5.1 ms per frame. `RangeSplitTickWorkIsBitIdentical` checks that the split gives the same digest as `BeginTick` and `WriteBack`.

## Setup and cold paths (no benchmark)

`CharacterSystem.Create`, `Add`, `Attach`, `Remove`, `AddPlatform`, `RemovePlatform`, `EnsureMaps`, `Save`, `Restore`, `Dispose`, `CharacterContext.Create` and `Dispose`, `CharacterProperties` and `StepParams` defaults, and the lookups `CharacterOf`, `PlatformOf`, `Tracked` and `HasTrackedTransform`. These are called on spawn, despawn or snapshot, and the tests cover their behaviour.

## Open items

- `BodyMath.GetBodyComponents`, `BodyPointVelocity`, `IsDynamic` and `HasVelocityAndMass` read the world's AoS body array. They need a micro bench once the core exposes SoA motion columns.
- BenchmarkDotNet with `[DisassemblyDiagnoser]` is not used yet, because the repo has no package reference. These benches follow the 7-round median pattern of `benchmarks/Py.Bench`.
- Core hot spots seen from the character scene, which the lead owns: `Bvh.Split` and `Build` (17%, a serial rebuild of 67 ms at 100k), `Bvh.Overlap` (13%), `Gjk.SegmentBoxClosest` (11%), stack zeroing in core prologues, and the 28-byte `Pose` copied with overlapping 16-byte moves.
