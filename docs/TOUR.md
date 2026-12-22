# py tour

One command shows what py can do and proves each claim with a check. It needs only the .NET 10 SDK: no Unity, browser, npm or network.

```sh
dotnet run -c Release --project tools/Py.Tour
```

It runs twelve stops in under ten seconds on a 4-core machine and prints numbers you can compare with your own machine. Each stop ends with PASS or FAIL lines, and the program exits with code 1 if any check fails. Add `-- --quick` for a two-second version with smaller crowds, or `-- --only <stop>` to run one stop (`determinism`, `rollback`, `speed`, `shapes`, `queries`, `events`, `joints`, `gameplay`, `characters`, `platformer`, `netcode`, `vehicles`). The gate runs the quick tour in `tests/Py.Examples/TourTests.cs`, so every check stays true as py changes.

| Stop | What you see | Read more |
|---|---|---|
| 1. Same bits on any number of threads | 1,000 tumbling crates, shoved on a script, give the same 64-bit world digest on 1, 2, 4 and 8 worker threads. | [Determinism](../README.md#determinism), [ARM.md](ARM.md) |
| 2. Save, rewind and replay | A snapshot is captured and restored in about a millisecond; a replay after the rewind matches on every tick; a client catches up from a small delta. | [MULTIPLAYER.md](MULTIPLAYER.md), [GETTING_STARTED.md](GETTING_STARTED.md#10-rollback-and-multiplayer) |
| 3. Speed at scale | Step time for a 1,000-crate heap on one thread, its cost once asleep, 100,000 rays as one batch, and zero managed allocations. | [Performance](../README.md#performance), [PERF.md](PERF.md) |
| 4. Every shape on real level geometry | Sphere, capsule, box, cylinder, convex hull, compound and closed triangle mesh bodies land in a heightfield valley; a ball rolls down a triangle-mesh ramp. | [GETTING_STARTED.md](GETTING_STARTED.md#4-bodies-and-shapes) |
| 5. Asking the world questions | Closest and piercing rays, a ray that ignores its shooter, sphere casts that do or do not fit through a gap, a box overlap and a nearest-surface query. | [GETTING_STARTED.md](GETTING_STARTED.md#6-queries-and-hit-checks) |
| 6. Triggers, contact events and collision lanes | Enter and leave events from a trigger zone, a landing reported with its point and impulse, and filters that let debris and players pass through each other. | [MULTIPLAYER.md](MULTIPLAYER.md) |
| 7. Joints and ragdolls | A door on a limited hinge, a hinge motor, a 2 m rope, a prismatic elevator with a motor, a weld that snaps, and a 12-bone ragdoll down eight stairs. | [GETTING_STARTED.md](GETTING_STARTED.md#5-joints) |
| 8. Gameplay physics | Explosion falloff, inverse-square planet gravity, buoyancy, a projectile with drag, a bullet body against a 1 cm plate, a wall that breaks into bricks and a particle rope that carries a crate. | [MULTIPLAYER.md](MULTIPLAYER.md), [MECHANICS.md](MECHANICS.md) |
| 9. Crowds of characters | 1,000 collide-and-slide characters walk, jump, step onto a ledge and push a crate, with the frame time for all of them. | [GETTING_STARTED.md](GETTING_STARTED.md#7-characters-built-from-blocks) |
| 10. Platformer moves | Tap, held and air jumps, a dash, a wall run and wall jump, a ledge grab and climb, a jump pad and a rope swing that keeps its momentum on release. | [MECHANICS.md](MECHANICS.md) |
| 11. Multiplayer | A client predicts its car over a 100 ms link with jitter and 5% loss and rewinds on every snapshot, 64 bodies sync as quantised state with the client's digest matching the server's, and lag compensation confirms a shot against where the target was. | [MULTIPLAYER.md](MULTIPLAYER.md), [vehicles.md](vehicles.md) |
| 12. Fleets of cars | One car's launch and braking distance, then 1,000 cars with raycast wheels, suspension, tyres and engines on one thread. | [vehicles.md](vehicles.md) |

The tour's source in [tools/Py.Tour](../tools/Py.Tour) is plain py code, one file per stop, so each stop is also a small example of the API. For a visual version of many of the same mechanics, build the [offline lab and arcade](SHOWCASE.md). For the Unity side, import the Playground sample ([UNITY.md](UNITY.md)).

## A recorded run

Recorded on 22 December 2026 on a 4-core Intel Xeon at 2.10 GHz (a cloud machine), Ubuntu 24.04 x64, .NET 10.0.16, Release build. Times depend on the machine. Every other number, the digests included, comes from the deterministic simulation and is expected to print the same on any x64 or ARM64 host.

```text
py tour: .NET 10.0.16, Ubuntu 24.04.5 LTS X64, 4 cores

1. Same bits on any number of threads
   A heap of 1,000 tumbling crates is shoved on a script and stepped on 1, 2, 4 and 8 worker threads.
   1 worker   digest 0xb7db45f79b5dac1f  after 360 ticks of 1000 crates
   2 workers  digest 0xb7db45f79b5dac1f  after 360 ticks of 1000 crates
   4 workers  digest 0xb7db45f79b5dac1f  after 360 ticks of 1000 crates
   8 workers  digest 0xb7db45f79b5dac1f  after 360 ticks of 1000 crates
   The golden scenarios make the same check on ARM64, under Burst and in Unity IL2CPP players (docs/ARM.md, docs/UNITY.md).
   PASS  the world state is bit-identical on 1, 2, 4 and 8 workers

2. Save, rewind and replay
   The world is saved mid-run, run on, rewound and replayed; a client is synced from a delta.
   snapshot of 256 crates: 215.6 KB, captured in 0.44 ms, restored in 2.29 ms
   replayed 300 ticks after the rewind: 0 ticks differ from the first run
   the pile settles, one crate is knocked, 6 ticks pass: the client catches up from a 3,057 byte delta instead of a 121,920 byte snapshot
   PASS  a rewind and replay gives the same bits on every tick
   PASS  the client rebuilt from the delta matches the server bit for bit

3. Speed at scale
   1,000 crates tumble into a heap on one thread, then settle and sleep; then 100,000 rays hit the heap.
   1,000 tumbling crates landing in a heap: 3.27 ms per step (median of ticks 30 to 240), up to 3,533 touching pairs and 8,322 contact points
   the heap fell asleep 12.0 s in; a sleeping step then costs 68 µs
   100,000 rays into the heap: 46.70 ms as one batch (2.1 million rays per second), 56.33 ms one at a time
   98,170 rays hit a crate, the rest hit the ground
   PASS  no managed memory allocated by warm steps (0 bytes over 120 steps)
   PASS  every crate in the settled heap is asleep
   PASS  the batch and the one-at-a-time rays agree on what they hit
   PASS  the ray batch allocates no managed memory

4. Every shape on real level geometry
   Seven kinds of body drop into a heightfield valley, and a ball rolls down a triangle-mesh ramp.
   sphere                rests 0.40 m above the terrain under it, moving at 0.47 m/s
   capsule               rests 0.30 m above the terrain under it, moving at 1.44 m/s
   box                   rests 0.32 m above the terrain under it, moving at 0.00 m/s, asleep
   cylinder              rests 0.42 m above the terrain under it, moving at 0.20 m/s
   convex hull rock      rests 0.38 m above the terrain under it, moving at 0.00 m/s, asleep
   compound table        rests 0.85 m above the terrain under it, moving at 0.00 m/s, asleep
   closed triangle mesh  rests 0.42 m above the terrain under it, moving at 0.00 m/s, asleep
   a ball rolled down a 20° triangle-mesh ramp, dropping 4.2 m, and on 46 m across the floor
   PASS  all seven shapes landed on the heightfield and none fell through it
   PASS  the ball rolled down the mesh ramp and on along the floor

5. Asking the world questions
   Rays, all-hits rays, sphere casts, box overlaps and nearest-surface queries against a row of posts.
   ray along the row: first hit is post 1 at x = 1.75 m, normal (-1, 0, 0)
   the same ray with an all-hits collector (a piercing shot): 5 posts
   sphere casts through the 1.5 m gap between posts 2 and 3: a 1.0 m ball fits, a 1.8 m ball is blocked after 4.25 m
   box overlap from x = 3 to 7 m (an explosion radius or a pickup zone): 2 posts
   nearest surface to a point 1 m in front of the row and 1.5 m up: post 3, 0.65 m away
   PASS  the closest-hit ray stops at the front face of the first post
   PASS  the piercing ray passes through all five posts
   PASS  a ray that ignores the shooter's own body hits the next post
   PASS  the small ball fits through the gap and the large one does not
   PASS  the overlap finds exactly the two posts inside the box
   PASS  the distance query finds the nearest post and the exact gap to it

6. Triggers, contact events and collision lanes
   A player crosses a trigger zone, a ball lands with contact reporting, and debris ignores the player.
   trigger zone: the player entered on tick 35 and left on tick 85, and the zone never pushed it
   contact event: a 2 kg ball dropped from 3 m landed on tick 44 at y = 0.05 m with a 14.7 N·s impact impulse
   PASS  one enter and one leave event, and the player passed straight through
   PASS  debris on a separate collision lane was not touched by the player flying through it
   PASS  the landing reports where it touched and how hard, for sounds and damage

7. Joints and ragdolls
   A door, a motor, an elevator, a weld that snaps, a rope and a ragdoll falling down stairs.
   door kicked open at 12 rad/s: swung to 69 degrees against a 69 degree limit, hinge moved 1.3 mm
   hinge motor set to 2 rad/s turns its arm at 2.00 rad/s; a 2 m rope swinging its weight stretched to 2.000 m at most
   prismatic elevator with a motor: rose 3.00 m to its 3 m stop, sideways drift 0.000 m, the crate on it 0.40 m above the deck
   weld with a 10 N·s break limit: held a 5 kg sign for a second, then snapped when the sign was hit
   12-bone ragdoll pushed down 8 stairs: pelvis travelled 1.3 m forward and 1.5 m down, joints stretched 33 mm at worst
   PASS  the hinge limit stops the door and the hinge stays put
   PASS  the motor holds its target speed
   PASS  the rope never stretches past its length
   PASS  the elevator rises to its limit along its rail, carrying the crate
   PASS  a breakable joint holds its load and snaps on a hard hit
   PASS  the ragdoll tumbles down the stairs and stays in one piece

8. Gameplay physics
   Explosions, water, planet gravity, projectiles, bullets through thin walls, breakable walls and cloth ropes.
   explosion: a crate 2 m from the blast flies off at 7.8 m/s, one 5 m away at 3.5 m/s; a rock 30 m from a planet's centre fell 0.56 m toward it in a second, as a ninth of surface gravity should give
   water: a 1 m cube at half the density of water floats with 0.50 m below the surface; one at three times the density is at y = -4.2 m and sinking
   projectile with drag fired at 80 m/s: hit the wall 19.5 m away on tick 14, and was removed
   a thin 30 cm shard spinning at 300 m/s toward a 1 cm plate 2.6 m away: as a normal body it tunnels through to x = 37.3 m, as a bullet body it bounces back to x = -13.1 m
   breakable wall: one rigid body until a 150 kg boulder hits it at 15 m/s, then 12 loose bricks
   particle rope (the cloth solver) pinned at 10 m holds a 2 kg crate at y = 7.74 m, coupled both ways
   PASS  the blast falls off with distance and the planet's gravity falls off with the square of distance
   PASS  buoyancy floats the light cube half under and sinks the heavy one
   PASS  the swept projectile reports its hit and retires
   PASS  continuous collision stops a bullet body at a plate thinner than one step of its motion
   PASS  the wall breaks into separate bricks on impact
   PASS  the rope carries the crate's weight instead of letting it fall

9. Crowds of characters
   A crowd walks forward, half of it jumps, the front row steps onto a ledge, and one pushes a crate.
   1,000 capsule characters, collide-and-slide on one thread: 0.81 ms per frame for all of them
   after 4 s: 1,000 walked forward (the slowest 30.6 m), 1,000 are grounded, 48 of the 48 front-row characters facing a 30 cm ledge stepped up onto it
   half of them jumped on tick 20 (peak 1.76 m); the first one shoved a 20 kg crate 6.2 m ahead of it
   PASS  every character walked forward and ended on the ground
   PASS  the front row climbed the 30 cm step
   PASS  jumping characters left the ground
   PASS  a character pushes a dynamic crate out of its way

10. Platformer moves
   Tap, held and double jumps, a dash, a wall run and wall jump, a ledge grab, a jump pad and a rope swing.
   jumps: a tap rises 1.76 m, holding the button 3.91 m, a second jump in the air 3.14 m
   dash: 3.75 m in 11 ticks from a standstill (set to 25 m/s for 0.15 s), then back to 0.0 m/s
   wall run: ran along a wall for 35 ticks at up to 1.5 m, then a wall jump threw the character 1.4 m away from it
   ledge: jumped at a 3 m wall, caught its edge after 15 ticks, hung with feet at 1.20 m, then climbed onto the top (3.01 m)
   jump pad launching at 15 m/s up and 5 m/s forward: peak 3.89 m (3.75 m is the ballistic height under the characters' 30 m/s² game gravity), landed 5.4 m ahead
   rope: grabbed an anchor 10 m up, swung out to x = 5.2 m, let go at 3.87 m/s and left the rope at 3.87 m/s, flying 1.9 m in half a second
   PASS  holding jump goes higher than a tap, and the air jump adds height
   PASS  the dash covers its set distance in a straight line
   PASS  the character runs along the wall and jumps off it
   PASS  the character grabs the ledge, hangs still and climbs up onto it
   PASS  the pad launches along its velocity to the height physics predicts
   PASS  the swing keeps its momentum when the character lets go

11. Multiplayer
   A client predicts its car over a lossy link, 64 bodies sync as quantised state, and the server rewinds a target to check a shot.
   predicted car over a 100 ms link with jitter and 5% loss each way, 15 s: the client rewound and replayed on each of 540 snapshots (7,391 ticks resimulated), and its prediction was off by 0.0 mm at worst
   bandwidth: 24.0 KB/s server to client (whole-world deltas), 13.99 KB/s client to server; 95 packets lost
   quantised state sync of 64 moving bodies: 220 bytes per tick instead of a 15,808 byte snapshot, and the client's world digest differed from the server's on 0 of 300 ticks
   lag compensation: a runner moving at 6 m/s, shot where a client saw it 10 ticks (167 ms) ago, is hit against the server's pose history; the same ray against the present world misses by 1 m
   PASS  the client predicts its own car, survives lost packets and stays within 5 cm of the server
   PASS  the client also sees the other car the server drives
   PASS  the server simulates the same quantised state it sends, so the client matches it bit for bit
   PASS  the server rewinds the target to what the shooter saw and confirms the hit

12. Fleets of cars
   Cars launch from rest, one brakes to a stop, and a fleet drives on one thread.
   one car, full throttle for 5 s: 64 m covered, 93 km/h; then full brakes: down to walking pace in 36.4 m and 2.8 s, 0.00 m off its line
   1,000 cars with 4 raycast wheels, suspension, tyres and an engine each, on one thread: 2.22 ms per frame for the whole fleet
   PASS  the car accelerates through its gears and brakes to a straight stop
   PASS  every car drove off upright (1,000 of 1,000)

All 46 checks passed.
```
