# Vehicles

`src/Py.Vehicles` is the vehicle core: wheels, suspension, tyres and powertrain for a chassis rigid body. It follows Unity Vehicles 0.1.1-exp.1 as described in [ref/vehicle.md](ref/vehicle.md), with the fixes listed in [PLAN.md](../PLAN.md) item 4. It has no gameplay and depends only on `Py`.

## Data

All data is unmanaged structs in flat arrays. A vehicle owns the wheel range `[FirstWheel, FirstWheel + WheelCount)` named in its `VehicleSpec`, up to 32 wheels.

| Type | Kind | Holds |
|---|---|---|
| `VehicleSpec` | config | `Disabled` (skip the vehicle: no casts, no forces, no pushes, state untouched), sub-steps, engine, gearbox, brakes, steering, aero, speed limit, table offsets |
| `WheelSpec` | config | mount pose, radius, suspension travel, spring and damper (N/m), friction curves, axle pair and anti-roll, motor, brake and handbrake shares, cast `Filter` and `Shape` |
| `VehicleInput` | per tick | throttle, brake, steering, handbrake, shift up or down, engine toggle |
| `VehicleState` | rollback | steering position, engine speed, gear ratio, gear, engine running |
| `WheelState` | rollback, 40 bytes | steer angle, angular velocity, rotation angle, suspension length, slips, static anchor, anchor set and grounded last step as bytes |
| `WheelContact` | output, 92 bytes | grounded, hit body, `Surface` (the ground body's material id), `Grip` (the surface grip used), `Events` (`Landed`, `Lifted`), point, normal, ground velocity, suspension and friction impulses, motor and brake torque |
| `VehicleTelemetry` | output | engine torque, speeds, brake position, events |
| table (`float[]`) | config | torque curve and gear ratios, sampled with `SampleCurve` |

Rollback state is `VehicleBody` (or the world's `Pose` and `Motion`), `VehicleState` and `WheelState`. Restoring those three and replaying the same inputs gives the same `VehicleDigest`.

Hosts and bridges write tunables between steps: `VehicleInput` for throttle, brake and steering; `VehicleSpec` for engine torque, drag and `Disabled`; `WheelSpec` for grip curves, spring rates and the cast `Filter`; the chassis `Motion` for mass. Surface grip has two routes. The simple one is the `surfaceGrip` table passed to `VehicleWorld.Step`: one factor per material id (1 is dry road, 0.25 ice), scaling every tyre force on that ground, with an empty table meaning 1 everywhere. For a different curve shape per surface, a bridge maps `WheelContact.Surface` to a `FrictionCurve` and writes it into the wheel's `WheelSpec` before the next step. A custom `IWheelGround` sets `WheelGroundHit.GripLoss` (0 keeps full grip).

## Stepping

`VehicleSimulation.Step` runs one vehicle for one tick, in this order:

1. Cast every wheel along its suspension (`IWheelGround`), set length, contact and ground velocity.
2. Control: engine on or off, throttle and brake (swapped in reverse), steering towards input, engine torque from the curve, gearbox, per-wheel motor and brake torque, speed and rev limits, drag and downforce.
3. Effective mass per grounded wheel along forward and right, split over grounded wheels.
4. Solve, `Substeps` times: suspension spring and damper, lateral slip and friction, 12 longitudinal slices of wheel spin against tyre friction, clamps that stop friction at zero slip, static anchor at rest, friction circle, anti-roll bars, then one impulse on the chassis.

The solve keeps the body velocity fixed within a sub-step, so wheels are independent there. With 2 or more sub-steps and 2 or more wheels, `Solve` gathers the wheels into groups of four and runs each sub-step on SIMD lanes (`WheelLanes.cs`, `VehicleSimulation.Lanes.cs`): `Vector128<float>` on .NET 8 and later, which is SSE or AVX on x86 and NEON on ARM, and a plain four-float struct on netstandard2.1 for Unity and Burst. Each lane does the same IEEE operations in the same order as the scalar code, with no fused multiply-add, branches turned into selects, and `Lanes.Atan2` copying `M.Atan2`. The wheel spin slices stay scalar per wheel. The impulse sum runs in wheel order, so the lane solver, the scalar solver and both builds give the same bits. One sub-step uses the scalar solver, where gathering costs more than it saves.

The car preset uses 2 sub-steps. Drive and stopping are the same within a few percent from 1 to 48 sub-steps; stiffer springs may want more.

## With the core world

`VehicleWorld` steps vehicles whose chassis are bodies in a `World`:

```
world.UpdateBroadphase();
VehicleWorld.Step(in world, bodyIds, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, dt, start, end);
VehicleWorld.StoreMotions(in world, bodyIds, chassis, telemetry, start, end);
VehicleWorld.Wake(ref world, bodyIds, telemetry);
VehicleWorld.ApplyReactions(ref world, specs, telemetry, contacts);
world.FixedDelta = dt;
world.Step();
```

`Step` reads the world only, so ranges can run on separate threads against the same world. `StoreMotions` writes each chassis velocity back to its `Motion` and touches no other car, so its ranges can also run on separate threads, once every `Step` range has finished: a wheel on another car reads that car's velocity during `Step`. `Step` records in `VehicleTelemetry.Store` whether the car is written back (`Write`), written back and woken (`WriteAndWake`, a sleeping chassis that runs the full step) or left alone (`Skip`, a resting or disabled car), so `StoreMotions` reads no spec and no body flags. `Wake` then runs on one thread and adds a zero push for each `WriteAndWake` car in car order. Together they give the same motions and pushes, in the same order, as `Store(ref world, bodyIds, chassis, specs, telemetry, 0, count)`, which does both on one thread. The extra phase costs more than it saves below about 10,000 cars on 4 cores, so the test fleet calls `StoreMotions(in world, bodyIds, chassis, telemetry, 0, count)` on one thread below 8192 cars. `ApplyReactions` then adds the opposite of every wheel impulse to the body it stands on as a `Push`, in wheel index order, so results do not depend on thread count. Static and kinematic ground takes no push; kinematic ground still carries the car through its point velocity. `Step` also counts, per car, the wheels that stand on a body that will take a push and stores it in `VehicleTelemetry.Reactions`. The overload that takes `specs` and `telemetry` skips cars whose count is 0, so on static ground it reads 24 bytes of telemetry per car instead of every wheel contact. Its pushes are the same, in the same order, as `ApplyReactions(ref world, contacts)` when each car's wheels are contiguous and in car order, as `VehiclePresets` lays them out. The count reflects the world as `Step` saw it, so call `ApplyReactions` before changing which bodies are dynamic.

`world.Step()` then applies those pushes at its start, solves contacts between the chassis and other bodies, and integrates. Set `world.FixedDelta` to the vehicle `dt`. The explicit `UpdateBroadphase` is only needed before the first frame, because `world.Step()` ends with one. Gravity is integrated in each solver substep, so a car at rest ends a frame with a small downward chassis velocity (1.5 times gravity times the substep length with the default 4 substeps); its position does not drift.

Wheels cast as rays (`WheelShapes.Ray`) or as a shape from `WheelShapes.AddRoundWheel` (a sphere). `WheelShapes.AddWheel` makes a cylinder; avoid a single huge triangle or quad as ground under it until core covers that case. Casts use the wheel's `Filter`, skip the chassis itself, and ignore triggers and materials that do not collide. `Step` builds the ray wheels of up to 32 wheels at a time and casts them with one `World.CastRays` call, then steps those cars against the stored hits; sphere and cylinder wheels still cast one at a time. The batch gives the same bits as casting one ray at a time and is about 12 percent faster per car on a large triangle mesh, where the mesh tree stays in cache between rays.

In a world with many cars, set `world.DynamicTree.Layered = true` and give chassis a `Filter` that the wheel filter does not collide with. The dynamic tree then keeps, for every child slot, the union of the filters below it, and `World.CastRays` skips a slot whose union the ray's filter rejects, so a wheel ray no longer walks down through the other cars. Hits are the same bits as without it. The unions are refreshed at every broadphase update (each `world.Step()` and `UpdateBroadphase`); filter spans are applied before it and need nothing extra. For filter edits, read a copy with `var body = world.Bodies[id]` and call `world.TrySetCollider(id, body.Shape, body.Material, filter)`. The next ray sees the edit immediately and the next update restores pruning. Read through `world.Bodies[id]` in hot loops. After direct writes into that buffer call `UpdateBroadphase` before querying. Layering defaults to off. With layering on, each batch checks up to 512 distinct dynamic slots exposed by `BodyRef`. Above that limit affected branches admit every filter, and batches use the plain walk if at least half the dynamic slots are exposed. [Measured costs](PERF.md#retained-filters).

### Sleeping

When the world has put a chassis to sleep, `Step` first casts its wheels. If every wheel is on the ground, the ground under each wheel moves slower than a quarter of `World.Solver.SleepVelocity` (`VehicleWorld.RestSpeedFraction`), and the inputs send no torque to the wheels, the car rests: steering, engine and gear still update, wheel spin is set to zero, no wheel impulse is made and `VehicleTelemetry.Asleep` is 1. `Store` and `StoreMotions` leave a resting chassis untouched, and `ApplyReactions` sends no zero pushes, so the car and a free platform under it can sleep together. Anything else (throttle, reverse on the brake, a lifted wheel, moving ground) runs the full step, and `Store` or `Wake` wakes the chassis through a zero push before `World.Step`. The decision uses fresh casts, not the previous frame's `WheelContact`, so rollback state is unchanged and a restored world replays the same frames.

With the default solver (1 x 4 substeps) a car at rest ends each frame at 1.5 times gravity times the substep length, about 0.061 m/s, which is above the default sleep speed of 0.05 m/s, so cars do not fall asleep; with 2 solver substeps or fewer they do.

`Motion.Angular` is read in the inertia frame: world angular velocity is `(pose.rot * CenterOfMass.rot) * Angular`.

## Without a world

`VehicleBatch.Step` takes `VehicleBody` arrays and any `IWheelGround`, for tests and hosts with their own physics. `VehicleBatch.ApplyReactions` sends the same reactions to an `IImpulseSink`.

## Multiplayer: prediction, rollback and the racing sample

`src/Py.Vehicles/Net` is an engine-free netcode loop in the style of the ECS Network Racing sample (Netcode for Entities): a server-authoritative world, client prediction of the local car with rollback and resimulation on every snapshot, remote cars interpolated about 100 ms behind, error smoothing on the local car, and lag-compensated shots. It is plain data and kernels like the rest of py; the transport is the game's (a lossy `NetLink` simulator is included for tests). `src/Py/Net` holds the two generic parts.

| Type | Role |
|---|---|
| `NetLink` (`Py`) | simulated one-way link: latency and jitter in ticks, loss, seeded xorshift, reordering; flat packet slots, `Send(tick, data, length)`, `Receive(tick, dst, capacity)` |
| `TickRing` (`Py`) | ring of byte blobs keyed by tick (64-byte aligned slots): `Begin`/`Commit`, `Put`, `Get`, `Has`, `Forget`, `Newest` |
| `VehicleSim` | a `World` plus the vehicle columns (`Buf`s) and `Step()` (broadphase, `VehicleWorld.Step`, `StoreMotions`, `Wake`, `ApplyReactions`, `World.Step(Workers)`); `Capture`/`Restore` one blob = header + world snapshot + `VehicleState` + `WheelState` + the inputs used last tick; `CarDigest`, `Digest` |
| `VehicleNetServer` | steps the sim with each client's input for the tick (a late input is replaced by the newest one it has, else the last one used), keeps `History` snapshots in a `TickRing`, encodes each client's snapshot with `SnapshotDelta` against the newest tick that client acknowledged (empty baseline when none is left), records a `PoseHistory` of every car and answers `ShotCommand`s at the shooter's tick and fraction |
| `VehicleNetClient` | stores its inputs per tick, decodes snapshots against its own ring, and on the next `Step(input, serverTick)` restores the newest snapshot and resimulates up to the tick it had predicted (`serverTick + Lead`), then corrects the rendered pose with `PoseInterp.Correct` and decays it with `SmoothingRate` per tick; remote cars render from the poses of received snapshots at `RenderTick + RenderFraction`, a clock kept `InterpolationDelay` ticks behind the newest snapshot |

Packets are raw structs (`InputPacketHeader` + the last `Redundancy` inputs, ack and optional shot; `SnapshotPacketHeader` + delta). One server tick, as the tests and benchmarks run it:

```
server.Receive(client, packet, length);      // per input packet that arrived
server.Step();
n = server.WriteSnapshot(client, dst, cap);  // per client, every SendInterval ticks
client.Receive(packet, length);              // per snapshot that arrived
client.Step(localInput, serverTickEstimate); // rollback + resimulate + predict
n = client.WriteInput(dst, cap);             // or WriteInput(dst, cap, shot, true)
```

Proof (`tests/Py.Vehicles.Tests/NetLoopTests.cs`): with 6 ticks of latency and no loss, every tick each client predicted equals the server's car bit for bit (`CarDigest`, 1,220 ticks over 4 clients); with 6 ticks of latency, 0 to 3 of jitter, 10 % loss both ways and inputs that change in steps, 95 % of corrections land exactly on the server's pose (the worst is 142 mm off, after the server replaced late inputs), the rendered pose's per-tick jerk stays under 13.4 mm against 97 mm unsmoothed, and the error and offset are exactly zero once the link is clean; resimulation (13.7 ticks per snapshot on average) gives the same server and client digests on 1 and 4 workers; a shot aimed at the interpolated pose a client saw hits that car through `PoseHistory` while the same ray against the present world misses (the car moved 5.9 m); warm server and client ticks allocate 0 B.

### Bandwidth: quantised body state with relevancy and priority

`VehicleNetSettings.Relevant(maxStateBytes, dt, radius, budget)` (or `Quantised = true` with `Quant` and `View` set by hand) switches the snapshot stream from whole-world `SnapshotDelta` blobs to per-body quantised state, in the style of Netcode for Entities' ghost fields and Glenn Fiedler's snapshot compression. A client still joins with whole-world snapshots (no baseline) until its first ack reaches the server; after that every packet carries only bodies, and the client restores its own predicted capture of that tick, overwrites the bodies the packet holds and resimulates. The generic parts live in `src/Py/Net`:

| Type | Role |
|---|---|
| `BitWriter` / `BitReader` | LSB-first bit stream over a caller buffer; `Write(value, bits)`, `WriteBit`, `WriteGamma` (Elias gamma of value + 1), `WriteSigned` (zigzag + gamma), `Mark`/`Rewind`, `Flush`; every call returns `false` on overflow or a short read instead of throwing |
| `BodyQuant`, `QBody`, `BodyStates` | settings (position step 2^-`PositionShift` m with `PositionBits` per axis, default 2^-10 m ≈ 0.98 mm within ±8 km; smallest-three rotation with `RotationBits` per component, default 15; linear and angular velocity steps 2^-8 with 18 and 16 bits) and the 64-byte integer state; `Quantise`/`Dequantise`, `QuantiseRotation`/`DequantiseRotation`, `Capture(in World, ids, q, dst)`, `QuantiseWorldBodies(ref World, ids, q, table)`, `Apply(ref World, ids, table, tick, q)` |
| `StatePacket` | `Prioritise` (per body accumulator `+= 1 + Near·(1 − d²/r²) + Speed·|v|`, bodies beyond `Radius` irrelevant, the client's own body first, order by accumulator then lowest index), `Encode`, `ReadHeader`, `Decode`, `Unwrap` (32-bit tick on the wire) |
| `StateSender` / `StateReceiver` | per-client rings of what the client holds per tick (`History` rows of `QBody`), `Ack`, `Write`, `Receive`, `Put` (join tables), `View`/`Table` |

Rounding is half up through `MathF.Floor` and integer arithmetic, so every host gets the same integers. Quantising is idempotent (`Quantise(Dequantise(q)) == q` exactly): power-of-two steps make positions and velocities exact, and the rotation encoder pulls a small component one step toward zero whenever it would come within one step of the rebuilt largest one, so a rebuilt quaternion always picks the same largest index and the same three integers.

Quantise the authority: after each send tick the server calls `QuantiseWorldBodies`, which replaces every tracked body's pose and velocities with their dequantised values and returns the integer table it encodes. The server then simulates on from exactly the values a client receives, and a client that runs the same call at the same ticks during prediction and resimulation stays bit-identical to the server (no drift between what was sent and what the server kept). Sleeping bodies are already fixed points, so the call never moves them twice.

Packet: tag byte, 32-bit tick, gamma of the distance back to the acked baseline (0 for none), then records in priority order while they fit the byte `Budget`: continue bit, body index (`BitsFor(count)` bits), changed bit (an unchanged body costs that single bit), then per field (position, rotation, linear, angular) a changed bit and a mode bit choosing gamma-coded deltas or absolute values, whichever is shorter. Position deltas are against the baseline extrapolated by its own velocity for the ticks in between, so a car cruising at constant speed costs a few bits. Records that do not fit are skipped and the next one is tried; their accumulators keep growing, so far and slow bodies still arrive. The sender keeps, per tick, the table the client will hold (baseline row copied, sent bodies replaced with their tick), which is the baseline for later packets once acked; the receiver rebuilds the same table and rejects packets whose baseline it lacks.

Proof (`tests/Py.Tests/BandwidthTests.cs`, `tests/Py.Vehicles.Tests/BandwidthLoopTests.cs`): position and velocity errors stay within half a step, rotations within a few steps and unit to 2e-6, `q` and `-q` quantise the same, near-tie rotations round-trip; random bit fields round-trip and overflow returns `false`; priority order is deterministic; through 400 ticks of 25 % loss and budgets from 120 B to unbounded, every decoded client table equals the server's view bit for bit; a 48-box world whose server quantises its authority is predicted by a client bit for bit for 240 ticks; in the vehicle loop with quantised state every predicted tick of each client's own car equals the server (1,220 ticks), loss and jitter converge to zero error with identical digests on 1 and 4 workers, warm ticks allocate 0 B. Bytes per snapshot per client (4 clients, after joining):

| Cars | Full | Whole-world delta | Quantised, all bodies | Within 60 m | Within 60 m, 96 B budget |
|---|---|---|---|---|---|
| 16 | 7,360 | 2,504 | 263 (9.5x) | 130 (19x) | 89 (28x) |
| 64 | 26,560 | 9,823 | 1,049 (9.4x) | 132 (74x) | 89 (111x) |

### Lifecycle, clock sync, compact inputs and remote car state

`VehicleNetSettings.Production(maxStateBytes, dt, radius, budget)` turns on three more options on top of `Relevant` (each can be set alone; the defaults keep every older mode byte for byte):

- `Lifecycle`: the server sends entity packets (`StatePacket.EncodeEntities`, tag `0xB8`) instead of whole-world joins and body packets. Each car slot has a `NetEntity` (prefab, user data, generation). A packet holds a sync block, a despawn list (slots the acked baseline knew that are now removed, respawned with a new generation, or beyond `StateView.Exit`, 1.25 x `Radius` by default), then records in priority order: a spawn record (prefab, generation, 32-bit user data, absolute quantised state, absolute extras) for a slot the baseline did not know, or the usual delta record. Spawns and despawns are reliable because every packet is coded against the newest acked baseline: an event stays in each packet until the client acks one that carried it. A new client gets baseline-less entity packets (only the relevant cars) instead of whole-world snapshots, starts from its own copy of the level at the packet's tick and predicts on. The client creates and removes its proxy cars to match the newest table (`VehicleSim.Spawn`/`Despawn`, which revive the car's body at its own id with `World.Revive`), also when it restores an older predicted capture. The server adds and removes cars with `VehicleNetServer.SpawnCar(car, pose, velocity, user)` and `DespawnCar(car)`; a removed car's body leaves the world, so it costs nothing in the step.
- `CompactInputs`: input packets (`VehicleInputs.Write`/`Read`, tag `0xB9`) carry the last `Redundancy` inputs (default 8, up to 32) quantised to 1/1024 and coded against each other (one bit for a repeat), the client's frame stamp, the ack and an optional shot. The client quantises its own input before predicting with it, so the server replays exactly what the client simulated; the server fills lost packets from the copies in later ones.
- `RemoteState`: 30 extra integers per car ride with each body record, delta-coded against the baseline (`VehicleNetState.Quantise`/`Apply`): the inputs the server used, steering position, engine speed (1/2 rad/s), gear ratio, gear, engine on, and per wheel (first four) spin (1/16 rad/s) and the static friction anchor. Server and client store the quantised values back at every send tick, like the chassis, so the own car stays bit-exact. Wheel slip, suspension length, steer angle and the visual wheel angle are not sent: the first three are recomputed from the chassis in the next step, the last one is visual only.

Clock sync (`NetClock` on the client, `NetEcho` per client on the server, both integer 1/256-tick fixed point): the client stamps input packets with its frame counter; the server echoes the newest stamp with the ticks it held it and the smallest input buffer depth (newest input tick received minus the tick it simulates) since its last packet. The client keeps a smoothed RTT and RTT variance (RFC 6298 gains 1/8 and 1/4), estimates the server tick as the packet's tick plus half the RTT, and targets `serverTick + RTT/2 + max(MinMargin, 2 x RTTvar) + 1 + trim`. The trim is the closed loop on the reported depth: when a report shows the buffer below `DepthLow` (1) it adds the deficit at once and waits a round trip, and when the last `Window` (48) reports stayed above `DepthHigh` (3) it removes one tick. `Advance(tick)` returns how many ticks to simulate this frame: 1 normally, 2 or 0 when the target is at least 2 ticks away (or 1 tick for 16 frames), at most once per `Interval` (4) frames, every frame beyond `BigError` (4), and a jump or pause beyond `Snap` (48). `VehicleNetClient.Step(in input)` uses it; `Step(input, serverTick)` keeps the old fixed lead.

Bytes per snapshot per client (16 or 64 cars, 4 clients, after joining), join packet and input packet:

| Cars, view | Relevant (before) | Lifecycle + clock | + remote car state | Join before | Join after (lean / full) | Input before / after |
|---|---|---|---|---|---|---|
| 16, all | 309 | 311 | 552 | 3,990 | 536 / 943 | 240 / 20 |
| 16, 60 m | 165 | 170 | 298 | 3,990 | 239 / 416 | 240 / 20 |
| 64, all | 1,233 | 1,231 | 2,176 | 15,325 | 2,136 / 3,783 | 240 / 20 |
| 64, 60 m | 179 | 172 | 300 | 15,325 | 241 / 417 | 240 / 20 |

Remote car state costs about 15 B per car per packet and cuts the remote car prediction error (6 cars, 6 + 0..1 ticks each way, 5 % loss) from 189 mm to 56 mm mean (p95 360 to 273 mm; the rest is input changes the client cannot know). Proof: `tests/Py.Vehicles.Tests/NetLifecycleTests.cs` and `tests/Py.Tests/EntityNetTests.cs`.

### The racing sample's car

`VehiclePresets.RacingCar`, `WriteRacingTable`, `WriteRacingWheels` and `RacingCarBody` translate the sample's `CarBase` prefab (Unity Vehicles authoring on a 1,200 kg body):

| Sample (Unity Vehicles) | py |
|---|---|
| mass 1200, centre of mass (0, -0.5, 0), angular damping 0.05, box collider 3 x 1.3 x 8 at (0, 0.4, 0.2) | `RacingMass`, `RacingCenterOfMass`, `RacingAngularDamping`, `RacingSize`, `RacingShapeCenter` |
| engine max 10,000 rpm, idle 700, 300 N·m, curve (0, 0.5) to (1, 1) with flat tangents, 12 samples, inertia 0.5, average of driven wheels | `EngineMaxAngularVelocity` 1047.2, `EngineIdleAngularVelocity` 73.3 (rpm x 0.10472), `EngineMaxTorque` 300, 12 smoothstep samples, `EngineInertia` 0.5, `EngineSpeedSource.Average` |
| gears 8, 5.5, 4, 3, 2.2, 1.7, reverse -7, final 3, automatic, shift 6000 / 2000 rpm | table entries 12 to 18, `FinalDriveRatio` 3, `ShiftUpAngularVelocity` 628.3, `ShiftDownAngularVelocity` 209.4 |
| steer speed 5, sensitivity 1 / 0.2 at 100 m/s, 25° front, Ackermann 0.7 | `SteerSpeed` 5, `SteerSensitivity*`, `MaxSteerAngle` 0.436 rad, `Ackermann` 0.7 |
| brake 40,000 N·m, front 1 / rear 0.5, handbrake rear 1, motor front 1 / rear 0.8 | `MaxBrakeTorque`, `BrakeShare`, `HandbrakeShare`, `MotorShare` |
| wheels r 0.5, width 0.3, 30 kg, travel 0.1, damping 6000, anti-roll 10,000, friction (0.2, 2.4) to (0.6, 1.8), circle 0.6, at (-1.26 / 1.35, -0.27, 2.88 / -1.84) | same values in `WheelSpec` |
| spring 30 N/mm | 60 N/mm (deviation, below) |
| no aero drag or downforce, engine braking declared but unused | `DragCoefficient` 0, `DownforceCoefficient` 0 (py has no engine braking either) |

Deviation: with the centre of mass 1.36 m ahead of the rear axle the rear wheels carry 61 % of the weight, 3,590 N each, more than a 30 N/mm spring gives over 0.1 m of travel (3,000 N), so the rear suspension bottoms out; in the sample the car then rests on Unity Vehicles' wheel-protector colliders, which py does not have, and in py the chassis box drags. The preset uses 60 N/mm (sag 40 to 60 % of travel, damping ratio about 0.64).

What py does with it (`RacingParityTests`, flat ground and a bumpy heightfield): rests at 0.83 m with every wheel inside its travel, 0 to 100 km/h in 5.25 s, rev-limited top speed of 369.6 km/h in 6th gear at 10,000 rpm (the sample has no drag, so its top speed is the rev limit: 1047.2 / (1.7 x 3) x 0.5 m/s; set `DragCoefficient` for a real one), 100 to 0 km/h in 1.58 s over 21.7 m, 337° of full-lock turn in 5 s at 44 to 60 km/h staying upright (lowest up·Y 0.9998), crosses a heightfield with bumps of up to ±0.15 m upright, and replays bit for bit through capture and restore. The sample documents no performance numbers to compare with; these are the arcade figures its tuning implies (grip 2.4 g peak, 7,200 N·m at the wheels in first gear).

## Tests and benchmark

- `tests/Py.Vehicles.Tests`: `ReferenceTests` (the 26 behaviours of the reference), `DrivingTests`, `DeterminismTests` (rewind, order, parallel, zero warm allocation, random inputs), `WorldTests` (including `StoreMotions` over two ranges plus `Wake` against `Store`, bit for bit, with resting, waking and disabled cars), `SpinTests` (closed-form slices against the loop), `SleepTests` (a car falls asleep and skips its step, drives off on throttle, reverses on the brake, turns its wheels asleep, follows a pushed platform, wakes under a dropped box, parallel and rewind replays), `WorldStepTests` (a car on static ground, driving, pushing a free crate and parked on a free platform under `World.Step`), `BatchedRayTests` (`VehicleWorld.Step` against stepping each car with one ray at a time, on a bumpy mesh with cars on cars and mixed ray and sphere wheels, bit for bit), `AllocationTests` (every public method with zero warm allocation), `LaneTests` (the lane solver against the scalar one for 1 to 8 wheels and 1 to 12 sub-steps, `Lanes.Atan2` against `M.Atan2`, the angle wrap against `%`, all bit for bit) and `HookTests` (landing and lifting events, surface ids, the grip table, disabled vehicles).
- `benchmarks/Py.Vehicles.Bench`: `--count N`, `--frames N`, `--substeps N`, `--parallel`, `--verify` (rewind check before timing), `--world` (step against a core `World` with a per-phase split; add `--round` for sphere wheel casts `--solver` to finish each frame with `World.Step` instead of the test integrator, and `--parked` for cars with no input that fall asleep), `--methods [filter]` (nanoseconds and bytes per call for every public method, including the world queries, presets and digest helpers, median of 41 rounds after warm-up). Results are in PLAN.md item 7.

`VehicleDigest.Of` hashes the body, vehicle state and wheel state bits on four independent lanes with a multiply-xor mix and a murmur finish, about 18 ns per car.
