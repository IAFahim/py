# Making multiplayer games with py

This guide is for game developers who want to build a networked game on py. It is organised by what you want to do: run a deterministic loop, pick a netcode model, add gameplay physics, make it fast, and move it to Unity. The last section lists what py does not do yet.

Every code block below is copied from a compiled example in [`tests/Py.Examples`](../tests/Py.Examples). The gate builds that project and runs each example for a few ticks with a simple check (`ExampleTests`), and `GuideSyncTests` fails if a block here stops matching the code there. So the snippets compile against the current API. The examples have no comments (repo rule); the explanation is in the text here.

The numbers quoted come from [PLAN.md](../PLAN.md) sections 7 and 9. They were measured on a shared 4-core Intel Xeon VM at 2.1 GHz with other jobs running, so treat them as rough and rerun the benchmarks on your own hardware.

## 1. A deterministic game loop

py gives the same bits on every machine for the same inputs: same build or not, 1 or 64 worker threads, x64 or ARM64, JIT, NativeAOT, IL2CPP or Burst. That is what lets two machines run the same game and agree. It holds within one py version: a version that changes the solver, such as solving long ropes in coloured blocks, changes the bits, so peers and replays must run the same py version. A snapshot saved by another version still restores, and then drifts apart. To keep it that way, your game has to follow a few rules too.

### Fixed tick

Step the world once per game tick with a fixed time step. `World.Create` sets `FixedDelta` to 1/60 s. Never pass a variable frame time; if rendering runs faster or slower, interpolate (section 2.5) instead of changing the tick.

Build the world the same way on every machine, in the same order: shapes, materials and bodies get their ids from the order you add them, and ids are what inputs and snapshots refer to.

```csharp
public static World Build()
{
    var world = World.Create(256);
    world.FixedDelta = Dt;
    int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
    world.AddStatic(ground, Pose.Identity, Filter.Default);
    int crate = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
    for (int i = 0; i < 32; i++)
    {
        var at = new V3((i % 4) * 1.1f, 0.5f + (i / 4) * 1.05f, 0f);
        world.AddDynamic(crate, new Pose(Q.Identity, at), 1f, Filter.Default);
    }
    return world;
}
```

### Inputs per tick

An input is anything a player does that changes the simulation. Turn each input into world changes at the start of the tick it belongs to, then step. Here an input shoves one crate; it becomes a `Push` (an impulse, velocity change, force or torque on one body) that the next `Step` applies and then clears. `world.Tick` counts steps, so it is the natural key for "which tick is this input for".

```csharp
public static ShoveInput Script(long tick) =>
    tick % 30 == 0 ? new ShoveInput(1 + (int)(tick / 30 % 32), new V3(0f, 4f, 2f)) : ShoveInput.None;
public static void Apply(ref World world, in ShoveInput input)
{
    if (input.Body >= 0) world.AddPush(new Push { Body = input.Body, VelocityChange = input.Shove });
}
public static ulong Run(int ticks, int workers)
{
    var world = Build();
    try
    {
        for (int i = 0; i < ticks; i++)
        {
            Apply(ref world, Script(world.Tick));
            world.Step(workers);
        }
        return world.Digest();
    }
    finally
    {
        world.Dispose();
    }
}
```

`World.Step(workers)` uses that many threads (1 to 64). The result does not depend on the count: `Run(240, 1)` and `Run(240, 4)` return the same digest, which the example test checks. Other rules that keep you deterministic:

- Do math that feeds the simulation with py's `M` (`M.Sin`, `M.Cos`, `M.Atan2`, `M.Sqrt`), not `MathF.Sin` and friends, whose results differ between platforms.
- Change the world only between steps, and in a fixed order (for example, players in id order).
- Do not read the wall clock, `Random` without a seed, or dictionary order inside the simulation.

### Snapshots: what is captured and what is not

`world.Capture(dst)` writes the world into `world.SnapshotSize` bytes; `world.Restore(src)` puts it back, and stepping on gives the same bits as before. Use it for rollback, replays, saving, joining a running game and resyncing.

```csharp
saved = (byte*)System.Runtime.InteropServices.NativeMemory.Alloc((nuint)world.SnapshotSize);
world.Capture(saved);
var digests = new ulong[ticks - ticks / 2];
for (int i = 0; i < digests.Length; i++)
{
    Apply(ref world, Script(world.Tick));
    world.Step();
    digests[i] = world.Digest();
}
world.Restore(saved);
```

| In the world snapshot | Not in it |
|---|---|
| tick, gravity, time step, iterations, substeps, solver settings | shapes (`world.Shapes`): add them all at load time, the same on every machine; the snapshot only checks the count |
| every body: pose, shape id, filter, mode, material, flags (sleeping, bullet, report flags) | contact events (`world.Events`): output of the last step, cleared on restore |
| velocities, mass, damping, sleep counters, the force and torque columns | the broadphase trees: rebuilt from the bodies |
| pushes not yet applied, mode spans, joints with their warm-start impulses | the stores that live next to the world, which have their own snapshots (below) |
| warm contacts and touching pairs (so Enter, Stay and Leave carry on correctly), materials, the free id list, persistent contact caches | render state: `PoseInterp` offsets, `PoseHistory` |

Each gameplay store has its own `Capture`/`Restore`/`Digest` (or `Save`/`Restore`) in the same style: `Projectiles`, `Destructibles`, `Cloth`, `CharacterSystem.Save(ref CharacterSnapshot)`, `PlatformerSystem.Save(ref Buf<PlatformerState>)`, and `VehicleSim.Capture` (world plus vehicle state plus the inputs used). `VolumeSet` is configuration, not state; the one thing a gravity zone changes on a body (`Modes.ZoneGravity`) is stored on the body, so it is captured. Snapshot sizes change as contacts come and go, so size buffers from `SnapshotSize` each time or keep headroom.

### Digests for desync detection

`world.Digest()` is a 64-bit hash of the snapshot bytes (`world.Digest(workers)` splits the work). If two peers have the same digest at the same tick, they have the same world. Send your digest every few ticks; when one differs, you know the tick where the simulations parted and can dump both snapshots to find out why (usually an input applied on one side only, or non-`M` math in game code).

```csharp
public static long FirstDesync(ulong[] mine, ulong[] theirs, int every)
{
    for (int t = 0; t < mine.Length; t += every)
        if (mine[t] != theirs[t]) return t;
    return -1;
}
```

Hash your own stores into the same check: `PyHash.Mix(world.Digest() ^ store.Digest())`.

## 2. Netcode models

py does not open sockets. It gives you the pieces that netcode needs from physics (snapshots, deltas, quantised state, past-pose queries, interpolation) and a complete, tested client/server loop for vehicles that you can copy. `NetLink` is a simulated link (latency, jitter, loss and reordering from a seed) for tests; in a game you send the same bytes over your own transport.

### 2.1 Lockstep with rollback

Every peer runs the whole simulation and sends only inputs. Inputs from other players arrive late, so a peer predicts them (here: "no input"), and when the real input for an older tick arrives and differs, it restores the snapshot of that tick and runs forward again with the corrected inputs. This is GGPO-style rollback; it works because restoring and resimulating gives exactly the bits a straight run would.

```csharp
public static ulong Run(int ticks, int delay, out int rollbacks)
{
    var world = DeterministicLoop.Build();
    var ring = TickRing.Create(64, Stride);
    var used = new ShoveInput[ticks];
    rollbacks = 0;
    try
    {
        for (long now = 0; now < ticks; now++)
        {
            long late = now - delay;
            if (late >= 0)
            {
                var real = DeterministicLoop.Script(late);
                bool wrong = late < now && real != used[late];
                used[late] = real;
                if (wrong)
                {
                    Resimulate(ref world, ref ring, used, late, now);
                    rollbacks++;
                }
            }
            if (late != now) used[now] = ShoveInput.None;
            Advance(ref world, ref ring, used[now]);
        }
        return world.Digest();
    }
    finally
    {
        ring.Dispose();
        world.Dispose();
    }
}
static void Advance(ref World world, ref TickRing ring, in ShoveInput input)
{
    if (world.SnapshotSize > ring.Stride) throw new InvalidOperationException("snapshot is larger than the ring stride");
    world.Capture(ring.Begin(world.Tick));
    ring.Commit(world.Tick, world.SnapshotSize);
    DeterministicLoop.Apply(ref world, input);
    world.Step();
}
static void Resimulate(ref World world, ref TickRing ring, ShoveInput[] used, long from, long now)
{
    world.Restore(ring.Get(from, out _));
    for (long t = from; t < now; t++) Advance(ref world, ref ring, used[t]);
}
```

`TickRing` keeps one 64-byte aligned blob per tick for the last `capacity` ticks. Capture before applying the tick's inputs, so the snapshot of tick `t` is the state the inputs of tick `t` act on. The test runs this with inputs 6 ticks late, sees a rollback for every shove, and ends on the same digest as the straight run.

If your snapshot size changes, call `ring.GrowStride(minimumBytes)` before `Begin`. The ring rounds up to a 64-byte boundary and preserves all committed ticks. Growth replaces the data buffer, so finish all outstanding reads and writes first and reacquire pointers from the owning ring afterward. An existing stride that fits succeeds without allocating. An invalid request or a total above `int.MaxValue` bytes returns `false`. An allocation failure throws `OutOfMemoryException` and leaves the ring intact.

Costs to plan for: capturing 4,096 bodies takes about 150 µs on one core (22 µs on 4 workers), and resimulating is a normal step per tick. Rollback suits games with a few hundred active bodies and small input delay; for large worlds use the next model.

### 2.2 Server-authoritative with client prediction

The server runs the real game and sends state; each client predicts its own player ahead of the server so input feels instant, and corrects when server state arrives. `src/Py/Net` and `src/Py.Vehicles/Net` hold a full loop for cars (after Unity's ECS Network Racing sample), tested at 6 ticks latency with jitter and 10 % loss (`NetLoopTests`, `BandwidthLoopTests`). The pattern carries over to any body type.

- `VehicleSim` is one world plus the vehicle buffers, with one-blob `Capture`/`Restore`.
- `VehicleNetServer` collects inputs per client and tick (each input packet repeats the last `Redundancy` = 8 inputs, so a lost packet costs nothing), uses the last known input when one is late, keeps snapshots in a `TickRing`, and writes per-client snapshot packets against the newest tick that client acknowledged.
- `VehicleNetClient` restores the newest server snapshot, resimulates to `serverTick + Lead` (default 8 ticks ahead) with its own stored inputs, and smooths its own car so corrections do not pop. Remote cars are drawn `InterpolationDelay` (default 6) ticks in the past from received poses.

Lifecycle clients can set `settings.GrowPredictionHistory = true` before `VehicleNetClient.Create` to reserve less memory initially. The default reserves the full stride up front. Both modes keep the same tick count and the same per-tick ceiling, the larger of `MaxStateBytes` and the initial `sim.StateSize`, rounded up to 64 bytes. A snapshot above that ceiling invalidates its slot and increments `CaptureFailures`.

With growth enabled, reacquire pointers into `client.Predicted` after every step. A larger snapshot can trigger one native allocation and a copy of committed rows. Allow space for both buffers during the copy. The larger stride stays allocated until disposal. If allocation fails, the old history remains intact but the simulation may have advanced.

A tick on each side, with one client driving car 0 and the server driving car 1:

```csharp
for (long time = 0; time < ticks; time++)
{
    int n;
    while ((n = up.Receive(time, packet, capacity)) >= 0) server.Receive(0, packet, n);
    server.Sim.Inputs[1] = new VehicleInput { Throttle = 0.6f };
    server.Step();
    if (server.SendTick(server.Tick) && (n = server.WriteSnapshot(0, packet, capacity)) > 0) down.Send(time, packet, n);
    while ((n = down.Receive(time, packet, capacity)) >= 0) client.Receive(packet, n);
    client.Step(new VehicleInput { Throttle = 1f }, server.Tick);
    if ((n = client.WriteInput(packet, capacity)) > 0) up.Send(time, packet, n);
}
```

Read `client.Rendered` for the local car's smoothed pose and `client.RemotePose(car, out pose)` for remote cars. With a clean link every predicted tick equals the server's tick bit for bit (`client.LastError` is exactly 0). Measured: a server tick with 16 cars and 16 clients 62 µs; a client rollback of 10 ticks with 16 cars 231 µs.

#### Timed checkpoints and standings

Use `Race.Advance(gates, ref progress, from, to, tick, laps)` for a fixed lap count. The first forward crossing of gate 0 starts lap one. After the last lap, another crossing leaves the finish tick and rank unchanged. The overload without `laps` keeps counting indefinitely.

`RaceRound` runs the same check for a fixed roster of 1–64 participants. It works with any server-authoritative movement segment, including a runner, boat or vehicle. The host owns the arrays and decides when to send standings.

1. Call `Begin(id, startTick, deadline, graceTicks, laps, gates.Length, roster, standings)` with a fresh nonzero round ID and a positive generation for each `NetEntity`. Keep the slot order fixed. Use nonnegative ticks and a duration of at most `uint.MaxValue` ticks.
2. On each server tick, fill one `RaceMovement` per slot with the entity and its positions before and after simulation. Pass a default movement for a missing player or a teleport. Call `Step(tick, gates, movement, standings)`. The round counts at most one gate per participant per tick. A reused slot with a different user or generation cannot advance the original entrant.
3. Crossings count from `StartTick` through `Deadline`, inclusive. The first finish shortens the remaining time to at most `GraceTicks`. A tie goes to the lower roster index. When `Closed` is true, entries for which `Race.Finished(entry.Progress, round.Laps)` is false did not finish.
4. Send the positive byte count returned by `Write(standings, packet, capacity)` on a separate channel. Each complete board costs 38 bytes plus 17 per entrant. On the client use a default `RaceRound`, a separate array of the same length, and `Receive(expectedId, packet, length, standings)`. A fresh client can read any complete board. Rejected updates leave the previous board intact. Repeat the final board until delivered.

[The network test](../tests/Py.Vehicles.Tests/RaceRoundTests.cs) exercises late join, reconnection, packet loss, driver replacement and competitors outside the client's physics view.

### 2.3 Bandwidth: deltas and quantised state with relevancy

Two ways to make state small, depending on what the client needs.

**Whole-world deltas** (`SnapshotDelta`, `World.CaptureDelta`/`RestoreDelta`) encode a snapshot against one the client already acknowledged and decode it back bit for bit. Use them when the client must hold the exact world (rollback, joining, spectating a replay). The vehicle loop's default mode sends these.

```csharp
int baselineLength = server.SnapshotSize;
server.Capture(baseline);
client.Restore(baseline);
for (int t = 0; t < 10; t++) server.Step();
int n = server.CaptureDelta(baseline, baselineLength, scratch, room, delta, deltaRoom);
bool ok = n > 0 && client.RestoreDelta(baseline, baselineLength, delta, n, scratch, room) > 0;
```

Snapshots grow as bodies come into contact, so size `scratch` from `SnapshotSize` when you capture, with headroom, and `delta` from `SnapshotDelta.MaxEncodedSize` of that. Pass both lengths, as above: `CaptureDelta` then returns -1 instead of writing past a buffer that has become too small. The overload without lengths trusts the caller and writes `SnapshotSize` bytes to `scratch`.

**Quantised body state with relevancy** (`BodyStates`, `StatePacket`, `StateSender`/`StateReceiver`) sends only poses and velocities, rounded to a grid (positions to 2^-10 m, rotations as 15-bit smallest-three, velocities to 2^-8), only for bodies that changed, and only those the `StateView` picks: near the player, within a byte budget, most important first with starvation-free priorities. The trick that keeps prediction exact: the server quantises its own bodies every send tick (`QuantiseWorldBodies`), so what it simulates is exactly what clients receive, and the client quantises its prediction the same way.

```csharp
BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
sender.Put(server.Tick, authority);
receiver.Put(server.Tick, authority);
sender.Ack(server.Tick);
for (int t = 0; t < ticks; t++)
{
    server.Step();
    BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
    int n = sender.Write(authority, server.Tick, in q, StateView.All(0), packet, capacity);
    bytes += n;
    client.Step();
    BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
    if (receiver.Receive(packet, n, in q, client.Tick, out long tick) < 0) return (false, 0, 0);
    BodyStates.Apply(ref client, ids, receiver.Table(tick), tick, in q);
    sender.Ack(tick);
    match &= server.Digest() == client.Digest();
}
```

Use `StateView.Around(playerPosition, radius, budgetBytes)` instead of `StateView.All(0)` for relevancy. For cars, `VehicleNetSettings.Relevant(maxStateBytes, dt, radius, budget)` switches the harness to this mode (a whole-world join first, then body packets).

Measured bytes per snapshot per client:

| Scene | Whole snapshot | Whole-world delta | Quantised, all cars | Within 60 m | With a 96 B budget |
|---|---|---|---|---|---|
| 16-car race | 7,360 | 2,504 | 263 (9.5x smaller than the delta) | 130 (19x) | 89 (28x) |
| 64-car race | | 9,823 | 1,049 | 132 | 89 (111x) |
| 4,096-box pile, settled, one tick apart | 2.1 MB | 147,761 (14.3x) | | | |
| 4,096-box pile, all awake | 2.1 MB | 596,012 (3.5x) | | | |

Encode runs at about 7 GB/s on settled worlds; quantised encode of 64 bodies takes 6.7 µs.

### 2.4 Lag compensation

A client aims at what it sees, which is the past. To judge a hit fairly, the server asks "did this ray hit at the tick the shooter saw?". `PoseHistory` records the poses of chosen bodies (player hitboxes) every tick and runs ray and shape casts against a past tick, without restoring the world.

```csharp
int box = world.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.9f, 0.4f), Q.Identity);
int target = world.AddKinematic(box, new Pose(Q.Identity, new V3(0f, 1f, 10f)), Filter.Default);
world.MotionRef(target).Linear = new V3(6f, 0f, 0f);
history.Track(target);
for (int t = 0; t < 30; t++)
{
    world.Step();
    history.Record(world);
}
long seen = world.Tick - 10;
history.TryGetPose(seen, target, out Pose then);
var shot = new RayInput(new V3(then.pos.x, 1f, 0f), new V3(then.pos.x, 1f, 20f), Filter.Default);
bool past = history.CastRay(world, seen, 0f, shot, out RayHit hit) && hit.Body == target;
bool present = world.CastRay(shot, out _);
```

The `fraction` argument (0 here) blends between two recorded ticks, for a client that renders between ticks. Hits are bit-identical to restoring the full snapshot of that tick and casting. Cap how far back you accept shots (the vehicle server's `MaxRewind` is 30 ticks). Measured: 64 players, 1,000 rays per tick 110 µs; `Record` 0.8 µs.

### 2.5 Interpolation and error smoothing

Render between the last two ticks with `PoseInterp.Lerp(previous, current, alpha)` (normalised lerp, shortest arc; `Slerp` too), where `alpha` is how far the render time is into the next tick. When a rollback moves a body, do not let it pop: take the offset between where it was drawn and where it now is, draw it with that offset, and decay the offset over a few ticks.

```csharp
public static Pose Render(in Pose previous, in Pose current, float alpha) => PoseInterp.Lerp(previous, current, alpha);
public static (float JumpAtCorrection, bool SettledToZero) Correct()
{
    var rendered = new Pose(Q.Identity, new V3(10f, 0f, 0f));
    var corrected = new Pose(Q.Identity, new V3(10.5f, 0f, 0f));
    PoseOffset offset = PoseInterp.Correct(rendered, corrected);
    float jump = M.Length(PoseInterp.Apply(corrected, offset).pos - rendered.pos);
    for (int t = 0; t < 600; t++) PoseInterp.Decay(&offset, 1, 0.1f);
    return (jump, offset.IsZero);
}
```

`Decay` scales the offset by `1 - rate` per tick and snaps it to exact zero when it is tiny. This is render state only: keep it out of snapshots and digests.

### 2.6 Clock and input notes

- Number everything by tick. Inputs, snapshots, acks and shots carry the tick they belong to.
- For a host-managed clock, call `client.Step(input, serverTick)` with your server tick estimate. It predicts to `serverTick + Lead`. Start with a lead above the one-way delay plus jitter.
- With `VehicleNetSettings.Production`, call `client.Step(input)` once per local fixed tick for adaptive prediction. The client clock consumes server timing and input depth feedback. The return value is the number of simulated ticks. See [TickAdaptive](../tests/Py.Vehicles.Tests/Support/NetHarness.cs).
- Send each input several times (`Redundancy`) so losses cost nothing, and decide on the server what a missing input means (the harness repeats the last one).
- Bigger `InterpolationDelay` hides more jitter and loss for remote objects at the cost of seeing them later.
- Snapshot packets are validated: stale, truncated, corrupted or baseline-less packets are rejected, never half applied.

| Vehicle preset | Snapshot channel | Host responsibility |
|---|---|---|
| `Default(maxStateBytes)` | Whole-world join and deltas | Supply a server tick estimate and budget for solver state |
| `Relevant(maxStateBytes, dt, radius, budget)` | Whole-world join then quantised body updates | Allow the initial join to exceed the view budget |
| `Production(maxStateBytes, dt, radius, budget)` | Entity joins, generation changes and departures, compressed inputs and remote vehicle state | Match settings at both ends, supply a transport and route each input to its client |

A lifecycle client accepts only entity snapshots. It keeps a prediction ring, while the unused whole-snapshot ring and old body tables remain unallocated. Both compact and full input packets acknowledge the entity channel. Keep enough space for a peak local capture even with a tiny packet budget. Check `CaptureFailures` under load. `MaxSnapshotPacket` bounds the send buffer. A positive budget must fit the required records. A negative write result means there is no packet to send.

Use `server.DespawnCar` and `server.SpawnCar` at tick boundaries. Advance the server before publishing the new state. A replacement driver begins with no held or queued controls. For a reused active slot the server expects acknowledgement of a snapshot showing that generation. Keep the acknowledged snapshot within history. Older inputs cannot evict more recent pending controls. After a replacement, the client drops old predicted commands and resets visual smoothing. Hide the proxy when `RemotePose` returns false.

A shot can be valid and still miss. Check the hit body, then verify the queued `ShotResult.TargetGeneration` against the current recipient before delivering effects. A retired target can occlude the historical ray but cannot transfer its damage to a replacement. For generic pooled bodies create `PoseHistory.Create(ticks, width, true)`, track each body and call `SetGeneration` for each new lifetime before recording it. `TryGetCurrentGeneration` compares historical and current identity. Keep the active flag and ownership in the host. The two-argument history constructor assumes stable identity.

[The shared-platform example](MECHANICS.md#put-two-mechanics-together) covers delayed player commands, controller state and randomness. Use `new CharacterSnapshot(packStatefulHits: true)` for sparse contacts. Only entries below each character's hit count are meaningful after restore. Prewarm for the largest expected contact set. The default snapshot still stores every slot.

## 3. Gameplay physics

### 3.1 Characters and the platformer layer

`Py.Character` is a kinematic character controller after Unity's Character Controller package: collide-and-slide, grounding, steps, slopes, ground snapping, moving platforms, pushing bodies. On top of it, the platformer layer (after the Platformer sample) adds jumping with coyote time and buffering, air jumps, crouch, dash, wall run and wall jump, ledge grab, shimmy and climb-up, ladders, swimming in `WaterVolume`s, flying, jump pads, rope swings, gliding, rolling, and walking around planets in `GravityZone`s.

Each character is a capsule body in the world. Per tick: write each player's `PlatformerInput` (move direction and held buttons; presses are worked out from the stored previous buttons, so rollback replays them), tick the characters, then step the world.

```csharp
int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
var spawn = new Pose(Q.Identity, new V3(0f, 0.01f, 0f));
int hero = characters.Add(ref world, capsule, spawn, Filter.Default, CharacterProperties.Default);
platformer.Add(V3.Up);
world.UpdateBroadphase();
var env = PlatformerEnv.From(volumes, pads, anchors);
float peak = 0f;
for (int t = 0; t < ticks; t++)
{
    ref var input = ref platformer.Inputs[hero];
    input.Move = V3.Forward;
    input.Buttons = t == 30 ? PlatformerButtons.Jump : PlatformerButtons.None;
    if (backend) TickOnBackend(ref world, ref characters, ref ctx, platformer, env);
    else platformer.Tick(ref world, ref characters, ref ctx, env, Dt);
    world.Step();
    peak = MathF.Max(peak, characters.States[hero].Pose.pos.y);
}
```

Tune with `platformer.Params` (speeds, jump heights, timers) and turn abilities on or off with its `PlatformerAbilities` mask. Set `Params.StandShape` and `Params.CrouchShape` to enable crouching and rolling. Moving platforms: `characters.AddPlatform(world, body)` and `characters.UpdatePlatforms(world)` before the tick. For rollback, save `CharacterSystem.Save` and `PlatformerSystem.Save` with the world. For threads, `UpdateRange` over chunks with one `CharacterContext` per thread, then `ApplyDeferredOrdered`, `ApplyShapes` and `WriteBack`; results do not depend on the split. 10,000 platformer characters take about 8 ms per tick on one worker and 3.4 ms on four.

### 3.2 Vehicles

`Py.Vehicles` gives cars with ray or shape wheels, suspension, tyre friction curves, engine, gearbox, brakes, steering, anti-roll bars and aero, after Unity Vehicles. `VehiclePresets` has a road car and the racing sample's car. See [docs/vehicles.md](vehicles.md) for the data layout, `VehicleWorld` (vehicles in your own world loop) and surfaces.

```csharp
var world = World.Create(cars + 16);
int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(2000f, 0.5f, 2000f), Q.Identity);
world.AddStatic(ground, Pose.Identity, new Filter(GroundLayer, ~0u));
int chassis = world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
var sim = VehicleSim.Create(world, cars, Dt);
Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
VehiclePresets.WriteCarTable(table, 0);
int tableStart = sim.AddTable(table);
Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
for (int car = 0; car < cars; car++)
{
    VehiclePresets.WriteCarWheels(wheels, 0, true, false);
    for (int w = 0; w < wheels.Length; w++) wheels[w].Filter = new Filter(GroundLayer, GroundLayer);
    var pose = new Pose(Q.Identity, new V3(car * 10f, 0.75f, 0f));
    int body = sim.World.AddDynamic(chassis, pose, VehiclePresets.CarMass, new Filter(CarLayer, ~0u));
    sim.World.MotionRef(body).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
    sim.AddCar(body, VehiclePresets.Car(0, tableStart), wheels);
}
```

Then set `sim.Inputs[car]` (throttle, brake, steering, handbrake, shifts) and call `sim.Step()` once per tick. Give wheels a filter that only hits the ground layer, so they do not hit their own chassis. 10,000 cars at 12 sub-steps take 7.5 ms per frame on 4 threads.

### 3.3 Ragdolls

`Ragdoll.Humanoid` describes a 12-bone body (pelvis, spine, chest, head, arms, legs) for a height and mass; `Create` makes the capsule bodies and cone-twist joints. Cone-twist limits (`Joint.ConeTwist`) are ball joints with a swing cone (circular or elliptical) and a twist range, the same model as PhysX and Jolt. A negative `GroupIndex` in the filter turns off collisions between the ragdoll's own bones.

```csharp
Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
Ragdoll.Humanoid(1.8f, 70f, bones);
Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 1f, 0f)), pose);
Ragdoll.Create(ref world, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
world.MotionRef(bodies[Ragdoll.Chest]).Linear = new V3(0f, 0f, 3f);
```

To go from an animated character to a ragdoll, call `Ragdoll.SetPoses(ref world, bodies, previousPoses, currentPoses, dt)` with the last two animation poses: the bones start where the animation was, moving as it moved. `GetPoses` reads them back for rendering. 100 awake ragdolls on the ground take about 3.7 ms per step.

### 3.4 Volumes: water, wind, gravity zones, explosions

`VolumeSet` holds water volumes (buoyancy, drag, current), wind volumes and gravity zones (a direction inside a box, or a point "planet" with falloff). Call `volumes.Apply(ref world)` before every `world.Step()`. Buoyancy is exact for spheres and boxes, so a box of half the water's density floats at half its height.

```csharp
volumes.Water.Add(new WaterVolume
{
    Region = new Aabb(new V3(-50f, -20f, -50f), new V3(50f, 2f, 50f)),
    Up = V3.Up,
    Surface = 0f,
    Density = 1000f,
    LinearDrag = 8f,
    AngularDrag = 8f,
    Filter = Filter.Default,
});
int box = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
int raft = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.4f, 0f)), 500f, Filter.Default);
for (int t = 0; t < ticks; t++)
{
    volumes.Apply(ref world);
    world.Step();
}
```

Explosions are one-off: `volumes.Explode(ref world, explosion)` adds pushes with falloff (and an optional ray check so walls shelter bodies) and wakes sleepers. A replacing gravity zone takes over a body's gravity while the body is inside it.

```csharp
volumes.Gravity.Add(new GravityZone
{
    Kind = GravityKind.Point,
    Center = new V3(0f, 0f, -100f),
    Strength = 9.81f,
    Radius = 60f,
    InnerRadius = 10f,
    Falloff = Falloff.InverseSquare,
    Filter = Filter.Default,
});
int ball = world.Shapes.AddSphere(V3.Zero, 0.5f);
int crate = world.AddDynamic(ball, new Pose(Q.Identity, new V3(2f, 0f, 0f)), 1f, Filter.Default);
int moon = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, -130f)), 1f, Filter.Default);
var blast = new Explosion { Center = V3.Zero, Radius = 7f, Impulse = 10f, Up = V3.Up, UpwardBias = 0.2f, Falloff = Falloff.Linear, Filter = Filter.Default };
volumes.Explode(ref world, blast);
```

### 3.5 Projectiles and bullet bodies: which to use

| | `Projectiles` | Bullet body (`world.SetBullet(id, true)`) |
|---|---|---|
| What it is | a point or small sphere in its own store, not a body | a normal rigid body that is swept each step |
| Use for | gunfire, arrows, grenades, thousands of shots | thrown objects, fast debris, a sword or blade, anything that must bounce and tumble like a body |
| Motion | gravity factor and drag, closed form; up to 3 ricochets per tick | the full solver: spin, friction, joints |
| Hits | a `ProjectileHit` list for game code (body, point, normal, velocity) | contacts and events like any body |
| Cost | about 180 ns per projectile per tick | about 2.8 µs per bullet per tick when it moves fast |

A projectile store steps once per tick and reports hits; `ApplyImpacts` pushes the bodies it hit.

```csharp
int slab = world.Shapes.AddBox(V3.Zero, new V3(0.5f, 3f, 3f), Q.Identity);
int wall = world.AddStatic(slab, new Pose(Q.Identity, new V3(20f, 2f, 0f)), new Filter(WallLayer, ~0u));
world.UpdateBroadphase();
var desc = new ProjectileDesc(new V3(0f, 1.5f, 0f), new V3(80f, 2f, 0f), new Filter(ShotLayer, ~0u), -1, 120);
desc.QuadraticDrag = 0.001f;
desc.Mass = 0.01f;
shots.Spawn(desc);
int hitBody = -1;
for (int t = 0; t < 60 && hitBody < 0; t++)
{
    shots.Step(world, DeterministicLoop.Dt, ref hits);
    for (int i = 0; i < hits.Length; i++) hitBody = hits[i].Body;
    Projectiles.ApplyImpacts(ref world, hits, 1f);
    world.Step();
}
```

The `ignoreBody` argument (-1 here) is the shooter, so a shot never hits the gun that fired it. A bullet body is just a flag: here a 2 cm thin box at 300 m/s, spinning, passes a 1 cm plate without the flag and stops at it with the flag.

```csharp
int round = world.AddDynamic(thin, aim, 0.2f, Filter.Default);
world.MotionRef(round).Linear = new V3(300f, 0f, 0f);
world.MotionRef(round).Angular = new V3(37f, 61f, 43f);
world.SetBullet(round, bullet);
```

### 3.6 Destruction

Fracture a box at load time into bricks (`Fracture.Bricks`) or Voronoi pieces (`Fracture.Voronoi`, seeded, so every machine gets the same pieces). The intact object is one cheap box body until a hit's impulse passes its threshold; then `Destructibles.Update` replaces it with the pieces, gives them the body's velocity plus a scatter kick, and lets a heavy impactor carry on through. Call `Update` after every `world.Step()`.

```csharp
var half = new V3(2f, 1.5f, 0.25f);
var fracture = Fracture.Bricks(ref world.Shapes, half, 4, 3, 1, 600f);
var desc = DestructibleDesc.Default(300f);
int wall = store.Add(ref world, fracture, new Pose(Q.Identity, new V3(0f, half.y, 0f)), desc);
fracture.Dispose();
int ball = world.Shapes.AddSphere(V3.Zero, 0.4f);
int boulder = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0.3f, 1.2f, -4f)), 150f, Filter.Default);
world.MotionRef(boulder).Linear = new V3(0f, 0f, 15f);
int breaks = 0;
for (int t = 0; t < 90; t++)
{
    world.Step();
    store.Update(ref world);
    breaks += store.Breaks.Length;
}
```

`store.Breaks` lists this tick's breaks (for sound and effects). Damage accumulates over hits; `Bonded` keeps pieces held by breakable joints and `Anchored` keeps the bottom row of a static wall in place, so a hit punches a hole. `Hit` and `Explode` queue damage from game code. Pieces stay until you call `RemovePieces`; `Repair` rebuilds the object. Capture the store with the world for rollback; piece body ids come back identical.

### 3.7 Ropes and cloth

`Cloth` is a position-based particle store (XPBD) for ropes (`Rope`) and sheets (`Sheet`, with stretch and bend stiffness). Pin particles to world points (`Pin`) or to bodies (`Attach`). An attachment to a dynamic body pulls both ways: the rope holds the body at rope length and the body pulls the rope; call `ApplyPushes` before `world.Step()` to hand the rope's pull to the world.

```csharp
int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
int crate = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 7.75f, 0f)), 2f, Filter.Default);
world.UpdateBroadphase();
ClothRange rope = cloth.Rope(new V3(0f, 10f, 0f), new V3(0f, 8f, 0f), 8, 0.4f, 0f);
cloth.Pin(rope.First, new V3(0f, 10f, 0f));
cloth.Attach(rope.Last, crate, new V3(0f, 0.25f, 0f));
for (int t = 0; t < ticks; t++)
{
    Cloth.Step(ref cloth, world, world.FixedDelta, 8);
    cloth.ApplyPushes(ref world);
    world.Step();
}
```

Particles collide with every shape in the world. 100 ropes of 32 particles take about 120 µs per step at 4 substeps, a 64 x 64 sheet 0.7 ms. For a rope that only needs to limit distance between two bodies, a `Joint.Rope` (section 3.9) is cheaper.

### 3.8 Mesh bodies

Triangle meshes can be dynamic bodies and collide with meshes and heightfields. A dynamic mesh needs real mass properties, so add it with `AddClosedMesh` (watertight; volume, centre of mass and inertia computed exactly, and a mesh wound inward is turned outward). `AddMesh` stays the right call for static level geometry. Triangles face along `Cross(b - a, c - a)`.

```csharp
Span<V3> corners = stackalloc V3[8];
for (int i = 0; i < 8; i++) corners[i] = new V3((i & 1) != 0 ? 0.5f : -0.5f, (i & 2) != 0 ? 0.5f : -0.5f, (i & 4) != 0 ? 0.5f : -0.5f);
ReadOnlySpan<int> faces = stackalloc int[] { 1, 3, 7, 1, 7, 5, 0, 6, 2, 0, 4, 6, 2, 6, 7, 2, 7, 3, 0, 1, 5, 0, 5, 4, 4, 5, 7, 4, 7, 6, 0, 2, 3, 0, 3, 1 };
int mesh = world.Shapes.AddClosedMesh(corners, faces);
int cube = world.AddDynamic(mesh, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), 1f, Filter.Default);
```

Prefer convex hulls (`AddConvexHull`) or compounds of them for moving objects: a 12-triangle cube against a 2,048-triangle floor costs 3.4 µs per contact pair, far more than a box.

### 3.9 Joints

`Joint` has ball, distance and rope, hinge (limits, motor), prismatic (limits, motor), fixed and cone-twist joints; any of them breaks past `BreakImpulse`, and ball joints have a drive toward a target rotation. Anchors and frames are in each body's local space; `Joint.World` (-1) as a body means a fixed point in the world. A hinge turns about its frame's X axis.

```csharp
int plank = world.Shapes.AddBox(V3.Zero, new V3(1.5f, 0.1f, 0.1f), Q.Identity);
var pivot = new V3(0f, 3f, 0f);
int arm = world.AddDynamic(plank, new Pose(Q.Identity, pivot), 4f, Filter.Default);
var axisUp = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
var hinge = Joint.Hinge(arm, axisUp, Joint.World, new Pose(axisUp.rot, pivot));
hinge.EnableMotor = 1;
hinge.MotorSpeed = 2f;
hinge.MaxMotorTorque = 200f;
world.AddJoint(hinge);
int ball = world.Shapes.AddSphere(V3.Zero, 0.2f);
int bob = world.AddDynamic(ball, new Pose(Q.Identity, new V3(6.5f, 3.5f, 0f)), 1f, Filter.Default);
world.AddJoint(Joint.Rope(bob, V3.Zero, Joint.World, new V3(6f, 5f, 0f), 2f));
```

`MotorSpeed` is the speed of body B relative to body A about the axis, so with the world as body B the arm turns at -2 rad/s. Joints are captured in snapshots with their warm-start impulses.

### 3.10 Triggers, contact events and filters

**Filters** decide what touches what. Each body has a `Filter` with `BelongsTo` and `CollidesWith` bit masks; two bodies interact when each belongs to a layer the other collides with. `GroupIndex` overrides that: equal positive groups always collide, equal negative groups never do (the ragdoll uses this). Queries, wheels, projectiles and characters take a filter too.

**Triggers** are bodies whose material has `Response = CollisionResponse.RaiseTriggerEvents`: they report overlaps and never push. **Events** are off by default; set `BodyFlags.ReportTriggers` (or `ReportContacts` for solid contacts, which also gives the impulse) on a body to get them. After each step, `world.Events` holds Enter, Stay and Leave events, sorted by body pair, so every machine sees them in the same order.

```csharp
var sensor = Material.Default;
sensor.Response = CollisionResponse.RaiseTriggerEvents;
ushort sensorMaterial = world.AddMaterial(sensor);
int cube = world.Shapes.AddBox(V3.Zero, new V3(1f), Q.Identity);
int zone = world.AddStatic(cube, new Pose(Q.Identity, new V3(0f, 5f, 0f)), new Filter(Zone, Player), sensorMaterial);
int ball = world.Shapes.AddSphere(V3.Zero, 0.25f);
int player = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-3f, 5f, 0f)), 1f, new Filter(Player, ~Debris));
world.BodyRef(player).Flags |= BodyFlags.ReportTriggers;
world.MotionRef(player).Linear = new V3(3f, 0f, 0f);
world.MotionRef(player).LinearDamping = 0f;
int junk = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-1f, 5f, 0f)), 1f, new Filter(Debris, ~Player));
int enter = 0, leave = 0;
for (int t = 0; t < 120; t++)
{
    world.Step();
    for (int e = 0; e < world.Events.Length; e++)
    {
        ContactEvent ev = world.Events[e];
        if (ev.IsTrigger == 0 || ev.BodyA != zone) continue;
        if (ev.Kind == ContactKind.Enter) enter++;
        if (ev.Kind == ContactKind.Leave) leave++;
    }
}
```

The player and the debris ball overlap on the way but never touch, because each filter leaves the other's layer out. Events are output: they are not in snapshots, so after a rollback, game code reacts to the events of the resimulated ticks. For hurt boxes that are only active for some ticks, use mode spans (`world.AddSpan`) instead of changing filters by hand: they are a pure function of the tick, so rollback replays them for free.

## 4. Performance

Most of the speed comes from settings and from letting bodies sleep:

```csharp
world.Solver.PersistentContacts = true;
world.Solver.SleepVelocity = 0.05f;
world.Solver.SleepTime = 0.5f;
for (int t = 0; t < ticks; t++) world.Step(world.WorkersFor(workers));
```

- **Workers.** `world.Step(workers)` splits every phase over threads with the same result. `world.WorkersFor(most)` picks fewer threads for small worlds (about one per 250 awake bodies), where waking threads costs more than it saves.
- **Sleeping.** Bodies that stay below `SleepVelocity` for `SleepTime` seconds sleep and cost almost nothing until something touches them. A negative `SleepVelocity` turns sleeping off. Settled piles are where most of the frame savings in the table come from.
- **Persistent contacts.** On by default: the step reuses contact manifolds while bodies barely move (1 mm and 1 mrad since the last full collide, at most 32 ticks). On 50,000 boxes it cuts narrowphase from 23 to 6 ms on 4 workers. Set `Solver.DisablePersistentContacts = true` (or `Solver.PersistentContacts = false`) for the exact old narrowphase. The setting changes the bits and is stored in the snapshot, so a restore makes every peer agree. With it on, snapshots carry the contact cache: they are larger (about 15 % in a 200-body pile) and a tick that spawns or removes bodies sends a larger delta.
- **Far characters.** `CharacterSystem.SetUpdateEvery(i, n)` gives a character far from every player a full update only every `n`th tick, with the missed time, spread across ticks by body id. The rule reads only per-character state that `CharacterSystem.Save` carries, so every thread split agrees and rollback replays it. Intervals change the simulation, so they are game state, not a render setting: in lockstep, derive them from state every peer has (for example the distance to the nearest player, never a peer's own camera) and set them at the same point of the tick; with a server, the server sets them and clients predict with the same intervals. Off by default. See [GETTING_STARTED.md](GETTING_STARTED.md#far-characters-update-them-less-often) for what a held character does; 10 % near and 90 % at 4 cost about 0.42 of all at 1.
- **Add the host setting** from the README (`TieredCompilation.CallCountingDelayMs = 0`) to a .NET server, or the first seconds run on unoptimised code.
- **Range kernels for hosts.** Hot work is a static kernel that takes a range, so your own job system can split it. Any split gives the same bits as one call. `VolumeKernels.ApplyRange`, `ProjectileKernels.StepRange`, `ClothKernels`, `CharacterSystem.UpdateRange` and `PlatformerSystem.UpdateRange` all work this way.

```csharp
public static void ApplyOnFourThreads(in VolumeSet volumes, ref World world)
{
    VolumeJob job = volumes.Job(world);
    int n = world.Bodies.Length;
    Parallel.For(0, 4, k => VolumeKernels.ApplyRange(job, k * n / 4, (k + 1) * n / 4));
}
```

Measured numbers (shared 4-core Xeon at 2.1 GHz, noisy; 0 bytes allocated per tick in every row):

| Work | 1 core | 4 cores |
|---|---|---|
| Rays against a 1M-triangle mesh | 1.2M to 1.3M rays/s | 2.4M to 2.7M rays/s |
| 1M simple kinematic agents (one shape cast and one ground ray each) | 278 ms per tick | 72 ms (about 230,000 agents per 16.6 ms frame) |
| 100,000 full characters | 130 ms per frame | 34 ms |
| 10,000 platformer characters | 8 ms | 3.4 ms |
| 10,000 cars, 12 sub-steps (2 sub-steps) | 22.9 ms (9.0 ms) | 7.5 ms (3.8 ms) |
| 50,000 boxes in settled piles | 155 to 170 ms | 56 to 58 ms; 49 to 54 ms with persistent contacts |
| 100 awake ragdolls | 3.7 ms per step | |
| 10,000 projectiles with hits and bounces | 1.8 ms | |
| 1,000 spinning bullets through 1,000 plates | 2.9 ms (sweep kernel) | |
| 100 ropes of 32 particles, 4 substeps | 0.12 ms | |
| Snapshot capture, 4,096 bodies (2.1 MB) | 152 µs | 22 µs |
| Restore and resimulate 30 ticks, 4,096 kinematic agents | 26 ms | 6.9 ms |
| Vehicle server tick, 16 cars and 16 clients | 62 µs | |

Rerun them with `dotnet run -c Release --project benchmarks/Py.Bench` (see PLAN.md section 7 for the arguments), `benchmarks/Py.Character.Bench`, `benchmarks/Py.Vehicles.Bench` and `benchmarks/Py.Micro` (one BenchmarkDotNet benchmark per public method).

## 5. Unity

[docs/UNITY.md](UNITY.md) covers installing the package (`unity/com.iafahim.py`, a byte-for-byte copy of `src/`), the layout bridge to Unity.Mathematics, the Entities step system, running the step under Burst on Unity's job threads (same bits as .NET), and using Unity Physics' `CollisionWorld` as py's query backend.

Characters and the platformer run on any backend: the controller is generic over `W : ICharacterWorld`, and `QueriesCharacterWorld<Q>` lifts any `Q : IBodyQueries` (the four py queries plus body facts) into one. Writes go through `B : IBodyWriter`. On a py world those are `WorldBodyQueries` and `WorldBodyWriter`; in Unity, `UnityCharacterBodies` plays both parts over a `PhysicsWorld`. The generic tick moves the hero exactly like the world tick (the example test checks that):

```csharp
fixed (World* w = &world)
fixed (CharacterSystem* system = &characters)
{
    var queries = new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(w), system);
    var writer = new WorldBodyWriter(w);
    platformer.Tick(ref queries, ref writer, ref characters, ref ctx, env, world.Materials, Dt);
}
```

Without a py world, register Unity bodies with `CharacterSystem.Attach(body, pose, collider, props)` and call `CharacterSystem.Tick(ref rules, ref env, ref bodies, ref ctx, materials, dt)`. Vehicles run on Unity Physics through `UnityWheelGround` and `UnityImpulseSink`. In your own Burst jobs that touch py, use `[BurstCompile(FloatPrecision.High, FloatMode.Strict)]`; other float modes change results.

## 6. Known limits

What py does not do yet, collected from the gaps in PLAN.md section 9. Plan around these.

Netcode:

- Whole-world snapshots and deltas include solver caches (warm contacts are about 60 % of a settled delta) and have no entropy coding; put a general compressor on top if you need it.
- Vehicle prediction resimulates the world. The adaptive clock uses lifecycle and compact input feedback. The game still owns connections, player assignment, reconnects, match rules and authoritative decisions.
- Distance determines relevancy. Occlusion and visibility are game policies. Only lifecycle mode sends explicit departures, and remote wheel, engine and input updates require `RemoteState`. Encoding and decoding are scalar.
- One `TickRing` stride caps the state size (`VehicleSim.Capture` returns -1 above it).
- `PoseHistory` tests every tracked body per ray (fine to a few hundred tracked bodies; no tree).

Physics:

- Joint chains (ball, hinge, prismatic, fixed) that hang still or carry a bending moment are stable at 1 x 4 substeps since PLAN item 15 was fixed; long hinge or slider cantilevers sag a few centimetres.
- Ragdoll limits can be exceeded by about 0.17 rad for a tick or two on hard impacts at the default 4 iterations (0.05 at 8). Joints are spread over the workers by group (a chain, a ragdoll); a group of 128 joints or more, such as a long rope, is solved in coloured blocks of 32. There is no ball-joint motor (use the ball drive).
- Bullets: mesh and heightfield bullets and non-convex compound children are not swept; a slow round that spins very fast can clip a target; a moving target is tested at its end pose only. Setting the flag through `BodyRef(..).Flags` needs `RecountBullets()`; use `SetBullet`.
- Projectiles: at most 4 hits per projectile per tick; a projectile that starts inside a shape gets whatever the cast reports for that case.
- Meshes: heightfield against heightfield does not collide; no edge-edge axes; a body pair stops after 4,096 touching triangle pairs; mesh contacts are one-sided; `AddMesh` gives no mass, so dynamic meshes need `AddClosedMesh`.
- Destruction: `Fracture` only splits boxes; there is no runtime compound for a partly broken chunk (bonded chunks are jointed pieces) and no debris lifetime.
- Cloth: no self-collision; cloth lying on a dynamic body does not push it (only attachments pull both ways); collision is per substep, so very fast thin particles can tunnel; one pin per particle; uniform wind only.
- Volumes: buoyancy uses world gravity, not zone gravity; a floating body keeps a tiny velocity and does not sleep; water regions gate by bounds overlap; a body moved by hand is found by its old bounds until the next step.

Characters:

- Swimming does not push water bodies; the platformer rope is a character-side constraint, not a solver joint.
- Anchor body ids are not generation-checked; shimmy does not go round outside corners.
- On backends other than a py world, the rest optimisation and scoped candidate queries are not available, so the controller costs about 2.3 times as much.

Scale targets not met yet (PLAN.md section 7): 1M simple agents per frame (about 4 times short), 100,000 full characters per frame (about 2 times short), 50,000 rigid bodies per frame, and resimulating 30 ticks of 4,096 agents under 2 ms.
