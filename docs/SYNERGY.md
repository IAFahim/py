# py with the studio libraries: the synergy map

py is the physics core. It knows nothing about the studio libraries. This page lists every way py works together with **sv** (state), **tl** (timelines), **Gi** (grid influence), **SA** (animation) and **bond** (the glue), who owns each piece of data, how it moves in one frame, and how millions of these links run at once while the ones a game does not use cost nothing.

Commits read for this map: py `26c34ee`, sv `0fa09a6`, tl `390cb7e`, grid-influence `343cfdc`, sa-motion `d40b10e`, bond `daaa34d`, studio `48f3445` (all `main`, 2026-12-17).

## 1. Where the code lives, and why

| Piece | Lives in | References | Job |
|---|---|---|---|
| py core | `IAFahim/py` | nothing | bodies, shapes, contacts, joints, queries, capture and restore. Exposes the hooks in section 6 |
| Bond.Bind | `IAFahim/bond`, `src/Bond.Bind` | nothing | data-driven bindings between any two columns: state lanes to physics columns, flags to enable bits and layers, vector fields to forces. Chunk-of-64 masks, change gating, no virtual calls, Burst-safe |
| Py.Bond | `IAFahim/bond`, `src/Py.Bond` | py, Bond.Core, Bond.Bind, and the siblings it adapts | the py host bridge: bond ops on the py ports, contact and trigger edges, capture and restore in the same frame contract as the tl, Gi and SA bridges, and the adapters that hand sv, tl, Gi and SA spans to Bond.Bind |
| Unity | `com.bond.unity` (bond's systems) and py's own thin Unity layer | | the same, as `ISystem`s in ECS order |

Why bond and not an adapter inside py:

- Studio's rule 19 and the brief: libraries never reference each other; only bond and studio are glue. An adapter in py would make py reference sv, tl, Gi and SA, and every py user would carry them.
- bond already owns the sv, tl, Gi and SA bridges and the one frame counter they rewind on (`BondSession`, `IHostBridge`). A py bridge added with `BondDriver.AddBridge` joins the same rewind, digests and rules on day one.
- Bond.Bind is split from Py.Bond because it references nothing: the same kernels join sv to tl, Gi to sv, or anything to anything, and Unity can copy it like `Bond.Core`.

## 2. Who owns what

| Library | Owns (single writer) | Others read | Unit and form |
|---|---|---|---|
| sv | stats and flags (Health, Mass, Friction, Layer, Stunned, Dead), rules, records | lanes, events | int32 lanes, 64 rows per chunk (v4: `lanes[chunk*ChunkInts + lane*64 + row]`; v3: `Lanes.Ints(view, chunk, lane)`), fixed point by convention |
| tl | timeline playback, kind columns (`While<T>` flags, `Force`, `Pose`, params) | `KindStore.Column<T>()` spans, pulse buffers | per entity structs, floats, `Tl.Mathematics.float3` |
| Gi | influence layers, sources, stamps | `SenseColumn`, `SenseGradientColumn`, `QueryAt`, area edges | int16 cells, 2D, one frame of latency |
| SA | poses, clips, balance and reaction decisions, ragdoll layouts | `RoleBody`, `SupportProbe`, `JointDrive`, `RootMotion.Delta` | floats, 15 humanoid roles |
| bond | commands, grants, the ledger, the journal, reactors, edges | ops by frame, `Edge` lists | 48-byte `BondOp`, 12-byte `Edge` |
| py | body state (position, rotation, velocity), contacts, joints, queries | `World.Bodies` and `World.Motions`, event buffers, ray results | today arrays of structs (`Body` 64 B, `Motion` 88 B); Bond.Bind writes their fields in place by stride |

One writer per column per frame. When two libraries want to drive the same thing (sv mass and SA ragdoll masses) the binding table says which one wins, in a fixed order.

## 3. One frame

Every step reads only what an earlier step wrote, in this frame or the last. Nothing loops back inside a frame, so the order is the determinism.

| Step | Who | Reads | Writes |
|---|---|---|---|
| 1 Apply | bond | journal for frame f | ops to sv, tl, Gi, SA and the py ports (impulse, enable, layer, joint open and close) |
| 2 State | sv `Step` | records, stat ops | lanes, events (`HostEvent`, `@entered`) |
| 3 Time | tl `Tick` + generated `Run` | requests | kind columns: `While<T>`, `Force`, `Pose`, params, pulses |
| 4 Animation | SA sample | clips, last frame's py bodies | pose, root motion, `JointDrive` targets |
| 5 Field read | Gi `SenseGradientColumn` at py positions | Gi layers processed in frame f-1 | gradient scratch columns |
| 6 Bind in | Bond.Bind table | sv lanes, tl columns, Gi scratch, SA outputs | py property columns, enable bits, filters, forces, kinematic targets, motors |
| 7 Physics | py `Step` | its columns | body state, contact and trigger buffers, ray results |
| 8 Bind out | Py.Bond | py buffers | bond edges, sv records, tl pulses, SA hits and probes, Gi transforms and splats |
| 9 Field write | Gi `Process` | sources moved in step 8 | layers for frame f+1 |
| 10 Observe | bond | edges from sv, tl, Gi, SA and py | reactor ops for frame f+1 |
| Capture | every bridge | | snapshot of frame f; py joins with `Capture`, `Restore`, `Digest` |

## 4. The patterns

Each pattern says what it does, who owns the data, how it flows, what it costs when nobody uses it, and the combinations it covers. A real game is a mix of these rows; there are as many combinations as there are (source column, target column, entity) triples, and every one is a row in a table, not new code.

### P1. Property feed: state drives physical properties

- **What:** a body's physical numbers come from game state or authored data.
- **Owner:** sv owns the number; py owns the derived physics value (inverse mass, world inertia).
- **Flow:** step 6. Bond.Bind `LaneToFloat` reads the sv lane, converts fixed point (scale, offset, reciprocal, clamp), compares with a shadow copy, writes only changed bodies and sets their dirty bits. py recomputes derived values for dirty bodies only.
- **Unused cost:** no row, no work. A row with no member bits in a chunk costs one compare per 64 bodies. A row whose source did not change writes nothing.
- **Combinations:**
  - sv Mass → py inverse mass and inertia scale (armor, cargo, a growth potion, a shrink ray)
  - sv equipment weight, summed by sv flow → mass; sv Strength → max push force
  - sv Friction, Restitution, Drag, AngularDrag, GravityScale, MaxSpeed, Buoyancy → the same py columns (ice boots, bouncy status, heavy curse, slow field)
  - sv Encumbrance → max speed and jump impulse of the character
  - tl params (`{"param":"name"}` clip fields bound to entity values) → py columns, authored per clip
  - SA `RagdollBuilder` masses and `ShapeInertia` → py masses when a ragdoll is built; sv mass scales them all
  - vehicle tunables from sv: engine torque from an EngineHealth stat, grip from a Tyre stat, suspension stiffness from upgrades

### P2. Enable flags and layers: timelines and state switch colliders on and off

- **What:** which colliders exist this frame, what layer they are on, what they hit.
- **Owner:** tl or sv owns the flag; py owns the collision filter and enable bits.
- **Flow:** step 6. Bond.Bind `FlagSelect` reads a flag (an sv lane or event level, a tl `While<T>` column, a Gi area bit) and writes `word = (word & ~mask) | ((on ? onBits : offBits) & mask)` into py's per-collider `BelongsTo` or `CollidesWith` or the per-body enable bits, and reports which changed, so py touches its broadphase only for those.
- **Unused cost:** as P1. tl's `While<T>` resets on `Idle`, so a span off writes nothing new.
- **Combinations:**
  - tl attack span → hitbox collider on for exactly the active frames
  - tl hurtbox span → hurtbox on; i-frames span → `CollidesWith` drops the enemy-attack layer
  - tl dash or phase span → "for a few ticks you are in layer X" (ghost through doors, pass through allies)
  - sv Dead event → ragdoll bodies enabled, capsule disabled; sv Stunned → body kinematic
  - sv Invisible or Ethereal flag → collider becomes trigger only
  - sv Team lane → `BelongsTo` team layer (friendly fire off by data)
  - Gi area entered (bond `AreaEnter` edge) → zone flags: no-collide zone, water layer, ladder layer
  - bond grant (a timed power) → layer change that ends exactly when the grant closes, also after a rewind

### P3. Forces and fields: influence, timelines and state push bodies

- **What:** continuous pushes and one-shot impulses from outside physics.
- **Owner:** Gi owns the field, tl the authored force, sv the stat that scales it; py owns the force accumulators.
- **Flow:** step 5 reads Gi gradients at py positions in one column call (`SenseGradientColumn(world, layer, xs, zs, ...)`, about 2 to 4 ns a body). Step 6 `AddScaled` adds `k * gradient` into py's force columns (2D x,y onto 3D x,z), and adds tl's `Force.Value` (a float3 per entity). One-shot impulses come as bond ops on the py ports in step 1.
- **Unused cost:** no row, no Gi call. py's field input is a generic struct with a no-field default that inlines away.
- **Combinations:**
  - Gi crowd field → followers steer and push each other (bond's 600-follower showcase, now with real bodies)
  - Gi wind, current, gravity well, repulsion field → bodies drift; Gi value as a scale → buoyancy, drag in mud, slow fields
  - tl Force span → knockback curve, jump pad, conveyor, scripted wind gust, boss shockwave
  - sv Power stat × tl flight span → thrust (Superman flight: hold the flight span, thrust along look direction scaled by Power)
  - bond op → impulse at a point (explosion: one masked op reaches every unit in a chunk mask)
  - SA `CatchFall` spin torque and `PoseDriveImpulse` → angular impulses on ragdoll bodies

### P4. Events back: physics drives state, timelines, rules and animation

- **What:** contacts, triggers, impacts and landings become game events.
- **Owner:** py owns the event buffers; each consumer owns what it makes of them.
- **Flow:** step 8. Py.Bond reads py's flat, sorted contact and trigger buffers and, per collider report bits, turns them into:
  - bond edges `ContactEnter`, `ContactLeave`, `TriggerEnter`, `TriggerLeave`, so text rules can start on them
  - sv records on a channel (amount = impulse × scale), so sv's own flow, absorb and bounds turn them into damage or heal
  - tl game pulses (`KindPulses<T>.To(entity, value)`), so a landing starts the land timeline and a hit starts a flash
  - SA `RagdollHit {Role, Impulse, Point}`, and contact flags for `StanceDrive` and `BalanceInput.Grounded`
  - Gi transient splats at the impact point (noise and danger that crowds sense)
- **Unused cost:** a collider with no report bits makes no event. No consumer row, no conversion.
- **Combinations:** fall damage from landing impulse; spikes and lava as trigger plus sv record; heal pads; pickups (trigger → sv inventory record or tl Inventory pulse); footstep pulses from foot contacts; hit-stop from impact size; sound and alarm spread through Gi from impacts; "when Hand touches Wall" rules.

### P5. Poses and motion: animation and physics share the body

- **What:** who moves the body, and who learns where it went.
- **Owner:** SA owns animation targets; py owns simulated state; tl owns authored kinematic paths.
- **Flow:**
  - in (step 6): tl Motion `Pose` → py kinematic target (moving platforms, doors and lifts authored as timelines); SA root motion (`RootMotion.Delta`, `MotionWarp`) → character desired velocity; SA `JointDrive` targets → py joint motors
  - out (step 8): py bodies → SA `RoleBody` spans; py batched rays → SA `SupportProbe` (feet, hands, walls, with the ground point velocity for moving platforms); py velocity → motion matching trajectory input; py positions → Gi `SyncTransforms` so emitters follow bodies, and dynamic bodies splat into a transient obstacle layer
  - load time: py static colliders → Gi obstacle layer once (walkability = food masked where obstacle ≤ 0)
- **Unused cost:** no row, no ray, no sync.
- **Combinations:** active ragdolls and balance, hit reactions with real impulses, get-up from the fitted pose, foot planting on slopes and moving platforms, capsule and animation reconciled through `FootLockMath.ClampRootOffset`, crowd emitters riding vehicles.

### P6. Links: bond turns grants into joints

- **What:** temporary physical links between entities, with exact ownership and rewind.
- **Owner:** bond's ledger owns the link's life; py owns the joint.
- **Flow:** a bond grant opens with a py port op (`PyJointOpen`, kind and anchors in the op) in step 1; py creates the joint keyed by the grant id; the grant closes (expiry, revoke, rule) with `PyJointClose`; a break in py (force over threshold) becomes an edge that bond can react to. Rewind restores the ledger and py together.
- **Unused cost:** no grant, no joint.
- **Combinations:**
  - Spider-Man swing: a command or input opens a grant; Py.Bond raycasts for an anchor; a distance joint from the hand body to the anchor; a tl span drives the reel speed; SA plays the swing clip and its `JointDrive` keeps the arms on the rope; sv drains stamina; releasing closes the grant and keeps the momentum
  - grab and carry, throw (close grant plus impulse), tether, leash, chains, wrecking ball, tow rope between vehicles, weld two bodies, pin to wall
  - many units, one op: a masked op links every unit in a chunk mask to a leader

### P7. Time: timelines and zones set how fast physics runs

- **What:** per-body or per-group time scale, hit-stop, bullet time.
- **Flow:** tl rate (sixteenths) or a Gi area (bullet-time zone) → py time-scale column in step 6. Hit-stop: a tl pulse pauses a body for N ticks. Rollback: the whole stack, py included, rewinds and resimulates on bond's frame counter.
- **Unused cost:** all scales 1, one compare per chunk.

### P8. Rules: text rules across every library

- **What:** bond reactors start on any edge, check sv state, and fire ops into any library, py included.
- **Examples:**
  - "when Player touches Lava, if Shield is 0, then send burn 5 for 60 frames"
  - "when area Wind entered, then set layer Floating for 120 frames"
  - "when HitButton is pressed, if Power is above 50, then push 800 for 1 frame"
- **Needs:** the four new edge kinds and the py port ops in section 7.

### P9. Spawn and lifecycle

- sv `Spawn(template)` and `Kill(slot)` → py creates or frees the body from the template's archetype, in the same chunk and row, so slot i is body i and no index map is needed.
- tl `Reset(entity)` and SA instance reuse follow the same slot.
- A row that is not aligned uses Bond.Bind's gather map (one int per body).

### P10. Rollback and desync bisection

- Every bridge captures frame f and restores it with the others. py adds `Capture(frame)`, `Restore(frame)`, `Digest()`.
- Per-library digests per frame name the first library that differs, so a desync points at py, sv, tl, Gi, SA or bond.

## 5. The pair and triple matrix

| | sv | tl | Gi | SA | bond |
|---|---|---|---|---|---|
| **py reads** | P1 properties, P2 flags, P3 force scales | P2 spans, P3 force, P5 kinematic paths, P7 rates | P3 gradients and values, P2 areas, P7 zones | P5 root motion, motors, ragdoll layouts, P1 masses | P3 impulses, P6 joints, P2 timed layers |
| **py writes** | P4 records (damage, heal, pickups) | P4 pulses (land, hit, step), P7 hit-stop | P5 emitter transforms, obstacle splats, impact splats | P5 bodies, probes, velocity, P4 hits and contacts | P4 edges for rules, P6 joint breaks |

Triples that only work because all of them exist:

- tl span + sv stat + py: flight thrust (span says when, stat says how much, py integrates)
- Gi + sv + py: crowds push harder when Panic is high; zones set drag from a Water lane
- py + sv + tl: landing impulse → fall damage record → stagger timeline
- bond + py + SA + tl: the swing (grant, joint, arm drives, reel span)
- py + Gi + bond: an impact splats noise, crowds sense it, a rule raises Alert
- SA + py + sv: hit reaction strength from a Poise stat, ragdoll when Poise breaks

## 6. Hooks py's core exposes

Sent to the py lead, character and vehicle sessions on 2026-12-17. Where py `main` (`26c34ee`) stands on each:

| Hook | In py today | What the bridges do with it |
|---|---|---|
| Per-body enable and `Filter {BelongsTo, CollidesWith, GroupIndex}`, writable between steps | `Body.Filter`, `Body.BaseFilter`, `Body.Mode` (`NoGravity`, `NoCollide`, `NoQuery`, `Frozen`, user bits) | flag rows write `Body.Filter.CollidesWith` and `Body.Mode` bits in place (stride 64 B), from tl spans, sv flags or Gi areas |
| Mode spans for `[StartTick, EndTick)` | `ModeSpan`, `World.ApplySpans(tick)` | a game that runs tl drives the same bits from tl's `While<T>` columns through flag rows instead, so time stays tl's. py's spans stay for py on its own and for tests |
| Property columns with dirty bits | `Motion.InvMass` and friends, set through `SetMass` | a gated lane row writes `Motion.InvMass` (stride 88 B) only for bodies whose sv value changed and reports dirty bits; py still needs a way to take changed masses into inertia |
| Forces and impulses | `World.Pushes` (a queue of `Push`) | fine for explosions and hits. For a field that pushes every body every frame (Gi, wind, tl `Force`), a per-body external force column would let an add row write it in place instead of queuing a million pushes |
| Stable ids, user data | body ids with a sorted free list, `Body.User` | `User` holds the sv slot; the bridge keeps a body-to-slot map for the rows |
| Contact and trigger buffers, sorted | planned (PLAN 2.7) | become `ContactEnter`, `TriggerEnter` and the rest as bond edges |
| `Capture`, `Restore`, `Digest` | planned (PLAN 2.8) | py joins bond's rewind beside sv, tl, Gi and SA |
| Batched casts with ground point velocity | `CastRay`, `CastShape` with collectors; batching planned | SA's `SupportProbe` and the vehicle wheels read them |
| Kinematic targets, joint motors and limits | planned (PLAN 2.5, 2.6) | SA `JointDrive` targets and bond grants feed them |

Measured cost of the struct layout (section 8): four rows into py-shaped `Body` and `Motion` arrays take about 28 ns per body at 1M and 4M bodies, against about 1 to 3 ns per row when the targets are separate columns. Each row walks a whole struct per body. The py lead keeps `Body` and `Motion` as the authoring layout, like Unity's split between rigid bodies and motion data, and has `World.Step` gather dense solver arrays (velocity, inverse mass and inertia, pose) by dynamic id each step. So the rows write into `Body` and `Motion` between steps and the solver reads its own columns. The 28 ns is the binding cost on the structs; the gated rows' dirty bits can tell `Step` which motions to gather again.

## 7. What bond adds

- **Ports:** `PyFirst` 104 to 119 for py ops (impulse, set enable, set layer, joint open, joint close, set time scale, teleport). The transport range shrinks from 96..127 to 96..103; it uses only 96 today.
- **Edge kinds:** `ContactEnter`, `ContactLeave`, `TriggerEnter`, `TriggerLeave`, with rule words ("touches", "stops touching", "enters", "leaves") and Bond.Gen rows.
- **Bond.Bind:** the binding table (section 8).
- **Py.Bond:** `PyHostBridge : IHostBridge` and the adapters.

## 8. Running millions at once

- **A binding is a row, not code.** Rows are grouped by kind (lane to float, flag select, add scaled) and run in table order, so there is no virtual call and the order is fixed.
- **Members are bitsets.** Each row has one ulong per 64 bodies. An empty word skips 64 bodies with one compare; a full word runs a straight SIMD loop; a partial word walks its set bits.
- **Change gating.** Property rows keep a shadow of the last source value and write only what changed, and they report dirty bits, so py's derived work follows changes, not body count.
- **Aligned indexing.** sv slot i, tl entity i and py body i are the same index, so bindings read and write straight through. A gather map covers the rest.
- **No cost for absence.** A missing library is a missing assembly. A missing row is no work. A body outside a row is a zero bit. A collider with no report bits makes no events.
- **Determinism.** Integer to float conversion, one multiply and one add, no fused multiply-add, the same bits from SIMD and scalar paths, rows in table order, events sorted.
- **Measured.** `tools/Bond.Bind.Perf` in bond checks vector, scalar and a hand-written loop agree bit for bit, then times paired runs on one pinned core (Xeon 2.1 GHz, AVX2, .NET 10). Six rows per body (inverse mass and friction gated, hurtbox filter, enabled bit, Gi push, tl force), 1% of bodies changing each frame:

| Bodies in the rows | Bond.Bind | Hand-written loop | Rows present, no members |
|---|---|---|---|
| 1M of 1M | 7 to 10 ms (about 1.3 ns per body per row) | 15 to 21 ms | 0.08 ms |
| 4M of 4M | 31 to 41 ms (about 1.5 ns per body per row) | 50 to 69 ms | 0.3 ms |
| 42k of 4M (1% of chunks) | 0.9 to 1.4 ms | 2.7 to 6.5 ms | 0.2 to 0.5 ms |

Warm allocation is 0 B. The ranges are separate runs on a shared machine.

## 9. Characters (`Py.Character`)

The character controller keeps one `CharacterState` per character in `CharacterSystem.States` (a `Buf<CharacterState>`), next to the character's body in the world. Its links:

| Link | Field or call in `Py.Character` | How it binds |
|---|---|---|
| Gi push, tl `Force`, wind | `CharacterState.ExternalAcceleration` (world space, m/s²), added to `RelativeVelocity` after `ControlVelocity` for any rules, then cleared | a Bond.Bind add row writes it in place each frame, stride `sizeof(CharacterState)`, before the character update runs, never during it |
| SA root motion and kinematic targets | `ICharacterRules.ControlVelocity` (struct rules); `CharacterControl.GetLinearVelocityForMovePosition(dt, delta)` turns a delta into a velocity | the game's rules struct reads SA's root motion column; no binding row needed |
| sv mass, speed, step height | `CharacterProperties.Mass`, `StepParams.MaxStepHeight`, `MaxGroundedSlopeDotProduct` | gated lane rows, written only when the sv value changes |
| tl and SA reading grounding | `CharacterState.IsGrounded`, `HasBecomeGrounded`, `HasBecomeUngrounded`, `GroundHit` (`Body`, `Position`, `Normal`, `Material`), `GroundingUp` | landing becomes a tl pulse and a bond edge; `GroundHit.Material` picks footstep and friction data in SA |
| Moving platforms | `BodyMath.BodyPointVelocity(in World, body, point)`, `TrackedTransform.PointVelocity(point, dt)` | a tl kinematic path moves the platform; the character follows through its parent |
| Hits | `CharacterContext.Hits` (`CharacterHit`), `CharacterSystem.Stateful` (enter, stay, exit) | enter and exit become `ContactEnter` and `ContactLeave` edges, the same as rigid bodies |
| Pushing other bodies | `CharacterContext.Deferred` (`DeferredImpulse`), applied in character order | stays inside py; bond sees the result as ordinary body motion |

Characters have no digest of their own yet, so for rewind the py bridge captures `CharacterSystem.States` with the world. Ragdoll joints, batched support probes for SA, per-collider enable bits and trigger events belong to py core and come with its joints and events.

## 10. Vehicles (`Py.Vehicles`)

Vehicles run as a batch over flat spans: `VehicleBatch.Step` takes `VehicleSpec`, `VehicleState`, `VehicleInput`, `VehicleBody`, `WheelState`, `WheelSpec`, `WheelContact` and `VehicleTelemetry` spans, and the ground comes in through a struct `IWheelGround`. Every vehicle is an index, so the binding rows reach them the same way they reach bodies.

| Link | Field or call in `Py.Vehicles` | How it binds |
|---|---|---|
| Player or AI input from tl | `VehicleInput.Throttle`, `Brake`, `Steering`, `Handbrake` | lane rows from tl columns, stride `sizeof(VehicleInput)`; the shift and engine toggles are flag rows |
| sv tuning (engine torque, brake torque, speed limit, drag) | `VehicleSpec.EngineMaxTorque`, `MaxBrakeTorque`, `SpeedLimit`, `DragCoefficient` | gated lane rows, so a nitro or damage stat writes only when it changes |
| Turning a vehicle off | `VehicleSpec.Disabled` | a flag row from a tl span or an sv flag |
| Surface friction from the ground | `WheelContact.Surface`, `WheelGroundHit.Surface`, per-wheel `WheelSpec.Friction` (`FrictionCurve`) | a table lookup from surface to friction curve; Bond.Bind has no row for copying a struct out of a table yet, so the game's `IWheelGround` does it for now |
| Gi zones (mud, ice, water) | the same surface id, or `DragCoefficient` | a Gi value lane picks the surface or scales drag |
| Wheel events to tl and SA | `WheelContact.Events` (`Landed`, `Lifted`), `VehicleTelemetry.Events` (`ShiftedUp`, `ShiftedDown`, `EngineStarted`, `EngineStopped`) | become tl pulses (landing shake, gear sounds) and bond edges |
| Push back onto the ground | `VehicleBatch.ApplyReactions` with a struct `IImpulseSink` | a sink that writes py pushes; deterministic in contact order |
| Rewind | `VehicleDigest` over the vehicle spans | the py bridge folds it into py's digest, so a vehicle desync shows up as py |

## 11. Status

| Item | Where | State |
|---|---|---|
| This map | py `docs/SYNERGY.md` | written, checked against py `b76efb9` (core, characters, vehicles) |
| Hooks in py core | py lead | sent; filters, modes, pushes and user ids are in; events, snapshots and joints are planned |
| Bond.Bind with tests and benchmark | bond branch `exp/bond-bind` | built: 14 tests against slow forms, vector and portable builds, numbers above |
| Py ports and edge kinds | bond | planned, a separate pull request because it touches the op and edge enums |
| Py.Bond bridge | bond | after py's events and snapshots land |
| Character external force | py `Py.Character` | in: `ExternalAcceleration` |
| Table lookup row (surface to friction curve) | bond `Bond.Bind` | not built; the game's `IWheelGround` covers it for now |

## 12. Core hooks landed

On py branch `core/hooks`:

- Mass refresh: `World.MassDirty` (`Buf<ulong>`, bit `id & 63` of word `id >> 6`), `World.SetMassDirty(id)`, `World.RefreshMasses()` (first thing in `Step`), kernel `WorldKernels.RefreshMasses`. Write `Motion.InvMass`, set the bit; inertia is rescaled from the shape, `InvMass` 0 means infinite.
- Force columns: `World.ForceX`, `ForceY`, `ForceZ`, `TorqueX`, `TorqueY`, `TorqueZ` (`Buf<float>`, world space, length `Bodies.Capacity`, a multiple of 64), applied after pushes and cleared by `Step`; kernels `WorldKernels.ApplyForces` and `ApplyForcesScalar` take ranges.
- Capacity: `Bodies`, `Motions`, `Bounds` and the columns are padded to multiples of 64, ids dense from 0.
- Spans: `ApplySpans` walks bodies only after `AddSpan`, `PruneSpans`, a body added or removed while spans exist, or a tick that crosses a span boundary. A binding that writes `BaseFilter` or `BaseMode` in place calls `World.MarkSpansDirty()`.
- Snapshots: `World.SnapshotSize`, `Capture(byte*)`, `Capture(byte*, workers)`, `Restore(byte*)`, `Digest()`, `Digest(workers)`. The digest is `PyHash` over the snapshot bytes (64-byte blocks, eight add-only lanes, defined in PLAN 2.8); it replaced FNV-1a 64 on `core/proof`, so digests stored before that change do not compare. Segments are padded to 64 bytes and the header carries a static stamp; the header magic is now `0x32535950`, and the old layout cannot be restored.
- Batched rays: `RayCastInput {Origin, Direction (unit), MaxDistance, Filter, IgnoreBody}`, `RayCastHit {Body (-1 on miss), Distance, Point, Normal, PointVelocity, Material, SubKey}`, `World.CastRays(RayCastInput*, RayCastHit*, start, count)`: closest solid hit, triggers and `None` skipped, safe on disjoint ranges from many threads.
- Face normals: `Narrow.SnapFaceNormal`; cast and distance hits inside a box or hull face (and ray hits on hulls) return the exact face normal.
