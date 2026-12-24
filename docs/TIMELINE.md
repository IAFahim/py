# Timelines drive py: physics building blocks

In a game built on timelines (tl), an entity carries a few components and the timelines do the work. A jump is not a jump feature in py. It is a clip that sets the vertical speed once. A dash is a clip that holds a speed for its length. "Ghost through walls for half a second" is a clip that removes the wall layer from the body's collision mask while the clip plays and puts it back when the clip ends, is stopped, is skipped by a seek, or is rewound.

py knows nothing about tl. It gives four engine-free, deterministic blocks that any timeline, rule engine or game script can drive. The tl clips and kinds that drive them live in bond (`Py.Bond`), the glue between the libraries, because py never references tl ([SYNERGY](SYNERGY.md)).

| Block | py call | Lifetime | tl clip in bond's `Py.Bond` |
|---|---|---|---|
| Impulse, velocity change, jump | `world.Pushes.Add(new Push { Impulse, VelocityChange })`, `world.SetVelocityAlong(body, axis, speed)`, `Kicks.SetAlong`, `Kicks.AtLeastAlong` | one tick | `ImpulseClip` (a pulse at clip start) |
| Force or acceleration over time | `world.AddForce(body, force)`, `world.AddAcceleration(body, acceleration)` | every tick the clip is active | `ForceClip` |
| Held velocity (dash, conveyor, lift) | `world.SetVelocityAlong(body, axis, speed)` every tick | every tick the clip is active | `VelocityClip` |
| Scoped override (layer, mask, mode, gravity, damping, material, mass, character settings) | `Scopes.Begin`, `Scopes.End`, `world.ResolveScopes`, `characters.ResolveScopes` | begin, hold, end, restore | `OverrideClip` |

## One tick

1. tl ticks and its generated system writes the kind columns (forces, kicks, drives, overrides).
2. The bond bridge (`TimelinePhysics.Bodies`, `TimelinePhysics.Characters`) begins and ends the scopes from the override columns, and `world.ResolveScopes(ref scopes)` settles them.
3. Then the bridge applies the kicks, held velocities and forces, and `world.Step()` runs. Kicks come after `ResolveScopes`, so they see this tick's modes: a jump on the tick a freeze ends goes through, and a kick on a frozen body is ignored.

```csharp
public static void Tick(ref World world, ref Scopes scopes, int body, float jump)
{
    world.ResolveScopes(ref scopes);
    if (jump > 0f) Jump(ref world, body, jump);
    world.Step();
}
```

## Impulses, jumps and forces

A jump sets the speed along up, whatever the body was doing before, so a jump from a fall reaches the same height as a jump from rest. `Kicks.AtLeastAlong` only raises the speed (a jump pad that does not slow a faster body). An acceleration is a velocity change per tick, so a light and a heavy body move the same way. A force is divided by mass.

```csharp
public static void Jump(ref World world, int body, float speed)
{
    world.SetVelocityAlong(body, new V3(0f, 1f, 0f), speed);
}
```

```csharp
public static void Wind(ref World world, int body, V3 acceleration)
{
    world.AddAcceleration(body, acceleration);
}
```

Characters take the same blocks on their own state. A kick is written into `CharacterState.RelativeVelocity`, a push into `ExternalAcceleration`.

```csharp
public static void CharacterJump(ref CharacterSystem characters, int character, float speed)
{
    ref var state = ref characters.States[character];
    state.RelativeVelocity = Kicks.SetAlong(state.RelativeVelocity, state.GroundingUp, speed);
}
```

These calls act once. A timeline played backward does not push the other way: physics is not reversible. Rewinding gameplay is a restore of the saved world and scopes (below), not a reverse playback.

## Scoped overrides

`Scopes` is a small table of active overrides. Each entry names a key (who owns it: a clip, a grant, a rule), a target (a body id, or a character index for character slots), a slot (what it changes), an operation, a value, an order and an end tick.

```csharp
public static void HalfGravity(ref Scopes scopes, ulong clip, int body)
{
    scopes.BeginFloat(clip, body, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 0.5f);
}
```

```csharp
public static void Frozen(ref Scopes scopes, ulong clip, int body)
{
    scopes.Begin(clip, body, ScopeSlots.Mode, ScopeOp.Or, Modes.Frozen, order: 10);
}
```

`scopes.End(key)` ends every entry of a key, `scopes.End(key, target, slot)` one entry, `scopes.EndTarget(target)` every entry on a body (a cancelled ability). `scopes.Forget(target)` drops a target's entries without restoring anything, for a body that no longer exists. Targets are plain body ids, so call it when you remove a body, before a new body can take its id.

### What a slot holds while scopes are active

- The value a slot had when its first scope began is its **base**. The scopes fold over the base in a fixed order: by `order`, then by key. `Set` takes the value, `Or` and `AndNot` set and clear bits, `Add`, `Min`, `Max` work on integers, `AddFloat`, `MulFloat`, `MinFloat`, `MaxFloat` on floats.
- When the last scope on a slot ends, the slot gets its base back. Two clips that overlap restore the right value in either end order: if A (order 0) sets layer 8 and B (order 1) sets layer 16, the body is on 16; when B ends first it goes back to 8, when A ends first it stays on 16, and when both have ended it is back on its own layer.
- The result does not depend on the order scopes began in, so a resimulation that begins them in another order in the same tick gets the same bits.
- If other code writes a slot while it is held (a stat system changes gravity), that value becomes the new base at the next change to the slot's scopes, and it is what the slot returns to.
- Collision slots write the body's base filter and mode (`BaseFilter`, `BaseMode`). py's own tick spans (`ModeSpan`) still layer on top, so the order is authored base, then scopes, then spans.

| Slot | Writes | Use |
|---|---|---|
| `BelongsTo`, `CollidesWith`, `GroupIndex` | `Body.BaseFilter`, then `Body.Filter` | ghost through walls, i-frames, pass through allies, change team |
| `Mode` | `Body.BaseMode`, then `Body.Mode` | `Frozen` (a kinematic toggle), `NoGravity`, `NoCollide`, `NoQuery` |
| `Material` | `Body.Material` | ice, bouncy, sticky surfaces |
| `GravityFactor`, `LinearDamping`, `AngularDamping`, `MaxLinearSpeed` | `Motion` | float, slow fall, drag zones, speed caps |
| `MaxAngularSpeed` | `Body.MaxAngularSpeed` | spin caps |
| `InvMass` | `Motion.InvMass`, inertia refreshed next step | heavy and light potions |
| `CharacterMass`, `CharacterSnapDistance`, `CharacterMaxSlopeDot` | `CharacterSystem.Props` | heavy boots, no snapping during a launch, steep slopes |
| `User` and above | nothing; read on demand | anything a game's rules read, such as run speed |

`InvMass` gets its exact bits back when its scopes end. The inverse inertia is recomputed from it in the next step (`1 / InvMass` times the shape's inertia), so after a mass scope it can differ in the last bit from the value `AddDynamic` computed from the authored mass.

A user slot is folded when the game reads it:

```csharp
public static float RunSpeed(in Scopes scopes, int character, float authored)
{
    return scopes.Value(character, ScopeSlots.User, authored);
}
```

```csharp
public static void Heavy(ref CharacterSystem characters, ref Scopes scopes, ulong clip, int character, long tick)
{
    scopes.BeginFloat(clip, character, ScopeSlots.CharacterMass, ScopeOp.MulFloat, 3f);
    characters.ResolveScopes(ref scopes, tick);
}
```

### Held scopes: the timeline way

A scope with an end tick lapses on its own. A driver that holds a scope every tick passes `until: tick + 1`; the tick it stops holding, the slot is restored. This is how a timeline drives an override: the clip is active, so the scope is held; the clip ended, was stopped, was seeked past, or its entity was reset, so it is not held, and the next `ResolveScopes` restores the slot. Nothing depends on an end event arriving.

```csharp
public static void Ghost(ref Scopes scopes, ulong clip, int body, long tick)
{
    scopes.Begin(clip, body, ScopeSlots.CollidesWith, ScopeOp.AndNot, Wall, until: tick + 1);
}
```

Holding an unchanged value costs a lookup and no write. Bodies are woken when a slot changes; a collision slot also drops the body's cached contacts, as `TrySetCollider` does.

## Rollback

`Scopes` lives beside the world, like `CharacterSystem`. Save and restore it at the same tick boundary as the world.

```csharp
public static void Save(in World world, in Scopes scopes, byte* worldBytes, ref Scopes savedScopes)
{
    world.Capture(worldBytes);
    scopes.CopyTo(ref savedScopes);
}
```

```csharp
public static void Load(ref World world, ref Scopes scopes, byte* worldBytes, in Scopes savedScopes)
{
    world.Restore(worldBytes);
    savedScopes.CopyTo(ref scopes);
}
```

`scopes.Digest()` hashes the table, so a desync points at the scopes or the world. The tests replay 85 ticks after a restore, with held, overlapping, ended and cancelled scopes, and compare both digests on every tick ([ScopeTests](../tests/Py.Tests/ScopeTests.cs)). In bond the same is shown with tl's `PlaybackImage` restored beside them.

## Cost

Unused, the blocks cost nothing: `World.Step` does not look at scopes, and the world snapshot and digest are unchanged. Warm use allocates 0 B ([ScopeTests](../tests/Py.Tests/ScopeTests.cs)). `ScopeBench` in `benchmarks/Py.Micro` measures each block per body.

Measured with `ScopeBench` (BenchmarkDotNet short job, shared 4-core Linux VM, one thread, 0 B allocated in every row), per body per tick:

| Block | 1,000 bodies | 10,000 bodies |
|---|---:|---:|
| scope held, value unchanged (`Begin` with `until: tick + 1`, then `ResolveScopes`) | 3.9 ns | 4.8 ns |
| scope held, float value changes every tick (write and wake) | 75 ns | 135 ns |
| collision scope begun on one tick, ended on the next (collider refresh, wake, contacts dropped) | 98 ns | 130 ns |
| `ResolveScopes` with nothing touched | 0.5 ns per call | 1.4 ns per call |
| `SetVelocityAlong` | 3.3 ns | 2.8 ns |
| `AddAcceleration` | 2.5 ns | 2.6 ns |
| `AddForce` | 1.0 ns | 1.2 ns |

A collision scope drops the body's cached contacts with one scan of the world's warm contacts, so its cost grows with contact count.

## The tl side

bond's `Py.Bond` defines the clips (`ForceClip`, `ImpulseClip`, `VelocityClip`, `OverrideClip`), their tracks and kinds, the `[TlState]` columns (`PhysicsPush`, `PhysicsKick`, `PhysicsDrive`, `PhysicsOverride`) and `TimelinePhysics`, which applies the columns to a world, characters and scopes. Overlapping override clips on one entity combine inside tl (masks are joined, gravity scales multiply, the higher priority material wins) and reach py as one held scope per entity and slot, so the stack in py resolves timeline overrides against grants, rules and stats. A designer makes a jump from an `ImpulseClip` (set speed 6 along up) and a half-second ghost from an `OverrideClip` (remove the wall layer from `CollidesWith`) 30 ticks long.
