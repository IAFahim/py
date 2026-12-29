# py: rules for agents

py is one library of the studio stack (https://github.com/IAFahim/studio). Read studio's `libs/README.md` and `libs/BRIEF.md`: their rules apply here.

## Start here

- Pull [unity-cli-skill](https://github.com/IAFahim/unity-cli-skill) and read `skills/unity-cli-field-notes/SKILL.md` before Unity work. Use a scratch project, one Editor at a time. Use Unity APIs for serialized assets and keep existing GUIDs stable.
- Keep engine dependencies in the Unity host. Keep the controller, world and native resources owned by one simulation. Write regression tests and run them with Burst enabled. Check the XML test counts and log.
- The offline lab and playable arcade live in `tools/Py.Showcase`. See [the build and verification instructions](docs/SHOWCASE.md). Keep generated HTML, captures, package caches and WebAssembly binaries out of Git.

## Rules

- Plain .NET 10 and netstandard2.1. No Unity, no other library of the stack is referenced from `src/`. Bridges to tl, sv, Gi, SA and bond live in their own projects under `bridges/` and reference py, never the other way.
- Data-oriented: unmanaged structs and `Buf<T>` flat buffers. No classes on warm paths, no LINQ, no delegates, no boxing, no exceptions on warm paths, no `typeof` and no `MemoryMarshal` (Burst rejects them).
- Deterministic: same inputs give the same bits on every host. Use `M.Sin`, `M.Cos`, `M.Atan2`, `M.Acos` (never `MathF.Sin` and friends), no FMA, no `Vector*` reassociation, fixed iteration orders, stable tie-breakers (lowest body index, then lowest sub key).
- Everything steps by tick. State that changes over time is either stored in the world and captured by snapshots, or a pure function of the tick (spans).
- Unused features cost nothing: measure the path that does not use your feature.
- No comments in production code, tests or benchmarks. Zero warnings (warnings are errors).
- Keep one flat folder per assembly at each UPM package root (`unity/com.iafahim.py/`, `benchmarks/Py.Unity.Bench/`), named identically to its `.asmdef` `"name"`. Preserve existing `.meta` GUIDs; never hand-write or delete `.meta` files in `tools/sync-unity.sh`. Keep `UNITY_INCLUDE_TESTS` on test assemblies and `versionDefines`+`defineConstraints` on optional integrations.
- Tests prove behaviour before benchmarks measure it.

## Performance rules (Fahim, 2026-12-17: "not a single clock cycle and not a single byte wasted")

- Pure kernels: hot work is a `static` method that takes everything it reads as arguments (spans, pointers, `in` structs) and writes only its outputs. No hidden state, no statics that change. `World` methods are thin wrappers that pass their buffers to those kernels, so hosts (Unity jobs, threads, tests) can call the kernels directly on ranges.
- Every public method has a benchmark in `benchmarks/` (BenchmarkDotNet for micro paths with `[MemoryDiagnoser]` and `[DisassemblyDiagnoser]`, the existing scenario benches for whole steps). A pull request that adds or changes a public method includes its numbers before and after.
- Zero bytes allocated on warm paths, checked by a test (`GC.GetAllocatedBytesForCurrentThread`) and by `[MemoryDiagnoser]`.
- Profile before optimising: `perf stat -e cycles,instructions,cache-misses,branch-misses` and `perf record` on the scenario benches, and read the JIT output with `DOTNET_JitDisasm=<method>`. Put the findings in the pull request.
- No wasted bytes: hot data in SoA columns, sized and aligned to 64-byte cache lines; fields ordered and packed (`StructLayout(Sequential, Pack)` where it shrinks the struct); cold data in separate buffers; no padding you can remove; `[SkipLocalsInit]` on hot kernels; `stackalloc` for scratch.
- SIMD: on `net10.0`, hot kernels may use `System.Runtime.Intrinsics` (`Vector128`/`Vector256`/`Vector512`, x86 `Sse41`/`Avx2`/`Avx512F`, ARM `AdvSimd`) and `Unsafe`, with a scalar fallback. The netstandard2.1 build (the one Unity and Burst compile) keeps the scalar path, which Burst vectorises, behind `#if NET`. A SIMD path must give the same bits as its scalar path: same operations per lane, no FMA, no horizontal reduction in a different order. A test runs both paths and compares raw bits.

## Gate

```sh
dotnet build py.slnx -c Release
dotnet test py.slnx -c Release --no-build
dotnet test tests/Py.Tests -c Release -p:PyNetStandard=true
```

## Branches

Work on a branch and open a pull request into `main`. Keep PLAN.md current: tick what landed, add what you found.
