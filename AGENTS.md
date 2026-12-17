# py: rules for agents

py is one library of the studio stack (https://github.com/IAFahim/studio). Read studio's `libs/README.md` and `libs/BRIEF.md`: their rules apply here.

## Rules

- Plain .NET 10 and netstandard2.1. No Unity, no other library of the stack is referenced from `src/`. Bridges to tl, sv, Gi, SA and bond live in their own projects under `bridges/` and reference py, never the other way.
- Data-oriented: unmanaged structs and `Buf<T>` flat buffers. No classes on warm paths, no LINQ, no delegates, no boxing, no exceptions on warm paths, no `typeof` and no `MemoryMarshal` (Burst rejects them).
- Deterministic: same inputs give the same bits on every host. Use `M.Sin`, `M.Cos`, `M.Atan2`, `M.Acos` (never `MathF.Sin` and friends), no FMA, no `Vector*` reassociation, fixed iteration orders, stable tie-breakers (lowest body index, then lowest sub key).
- Everything steps by tick. State that changes over time is either stored in the world and captured by snapshots, or a pure function of the tick (spans).
- Unused features cost nothing: measure the path that does not use your feature.
- No comments in production code, tests or benchmarks. Zero warnings (warnings are errors).
- Tests prove behaviour before benchmarks measure it.

## Gate

```sh
dotnet build py.slnx -c Release
dotnet test py.slnx -c Release --no-build
dotnet test tests/Py.Tests -c Release -p:PyNetStandard=true
```

## Branches

Work on a branch and open a pull request into `main`. Keep PLAN.md current: tick what landed, add what you found.
