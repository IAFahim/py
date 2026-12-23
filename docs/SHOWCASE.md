# Py physics lab and arcade

For a terminal-only tour that needs no browser or npm, see [TOUR.md](TOUR.md).

The lab plays back fixed-step C# recordings. The arcade runs Py in WebAssembly for every shot. The same HTML file contains both, including the runtime, geometry, recordings and renderer. It works from disk with networking disabled. The Unity tab explains how to reproduce a related scene in the Editor.

## Multiplayer replay

From the repository root, use .NET 10 to record four cars and compare each server and client frame with an in-process control. The program binds only to ephemeral IPv4 loopback sockets and writes a self-contained HTML file. No Unity installation or browser build is required.

```sh
dotnet run -c Release --project tools/Py.Replay
```

Open the printed path, normally `tools/Py.Replay/bin/Release/net10.0/Py-Replay.html`. Pass an explicit HTML output path after `--` to write elsewhere. The browser reads the recorded poses and controls offline. Use **Follow driver** to inspect one car. The solid car is the server, the ring is the owning client and the diamond is the view buffered by client 01. The three positions represent different ticks. Use the correction readout to inspect reconciliation.

| Server tick | Try this | Expected result |
|---|---|---|
| 211 | Jump to **03 leaves** and advance a tick at a time | The server removes car 03. The observer briefly shows the older pose, then hides it. |
| 247 | Select **03 returns** | A new generation starts at another location with a separate trail. |
| 436 | Select **02 replaced** | The slot changes hands in one tick. No line bridges the old and new positions. |

The network simulator adds a fixed seed, delay, jitter and loss before socket delivery. The clean profile uses a one-tick delay and no loss. The other profiles use 3–5 ticks with 5% loss and 5–8 ticks with 12% loss. These are simulated conditions. Both ends run in one process on the same machine. A departure changes the car lifetime while its connection stays open.

Each profile records 720 server ticks and four predicted clients. The runner compares the five simulation digests, local rendering, the observer's view and resimulation counts to the corresponding control on every frame. It checks delivered bytes, join completion, capacity failures, vehicle lifetimes and native block cleanup. The profiles deliberately produce different trajectories. The test compares equivalent packet schedules. Its managed trace capture and socket calls are excluded from [engine performance measurements](PERF.md).

To test the page after recording, run these commands from the repository root. Set `PY_CHROME` to a Chromium executable if Chrome is unavailable.

```sh
cd tools/Py.Showcase
npm ci
npm run test:replay
```

## Build and play

Use a .NET SDK that can target .NET 10, Node.js 22 or later and npm. The first build downloads the .NET browser runtime and npm packages. The build uses the .NET interpreter and needs no native WebAssembly workload.

```sh
cd tools/Py.Showcase
npm ci
npm run verify
npm run build
```

Open `dist/Py-Showcase.html` in a current Chromium browser. Keep the file outside Git when sharing it. To embed a Playground camera capture, set `PY_PLAYGROUND` to a local PNG path before the build. Without that setting the Unity tab shows the instructions alone.

- **Lab** has 21 experiments, 47 takes and 5,839 recorded frames. Drag to orbit. Scroll or pinch to zoom. Pause with Space, move one frame with the arrow keys, then change a setting. A paused comparison keeps the frame where possible. Each plot shows the entire recording with a moving time marker. The result describes the whole take.
- **Arcade** has sixteen distinct games and 200 generated levels per game. Select a game and level, set both sliders and click **Play shot**. After a miss, adjust one control and try again. **Show solution** loads a winning input pair. **Next level** appears after a win. Progress is saved in browser storage when available. The 3,200 levels are variations of those sixteen games.
- **Unity** covers the imported Playground sample. The camera capture shows its first 18 physics bodies: the runner, car, ground, ramp, ten crates and four balls. The current sample also has a hinged gate and a wrecking ball on a rope. The interactive browser scenes use their own C# setups.

The renderer uses WebGL 2. A simplified canvas view is available when WebGL is disabled. It approximates silhouettes and depth, so use WebGL when judging contacts. The physics calculations do not depend on the renderer.

### Find and replay a challenge

Open **Level map** to see completed levels in green. Select **First open level** to resume, or choose any level. A link like `Py-Showcase.html#stunt-ramp/87` loads a specific game and level. Share the file along with the link. Browser storage permissions for local files can vary.

After finishing a shot, expand **Recent attempts** and select an entry to restore its two settings. Change just one slider and replay. The list holds your last five completed attempts on the current level. Switching levels clears that list and leaves completed levels intact.

To make a visual index, run `npm run gallery` after building. Open `dist/Gallery.html` beside `dist/Py-Showcase.html`. Search for a mechanic or API, then click a preview. The gallery takes its thumbnails from the player in Chromium. It uses one frame of a winning shot for each game and a recorded frame for each experiment.

## Experiments for designers

| Experiment | Change | Watch |
|---|---|---|
| Break the stack | Launch speed | Number of blocks displaced by at least 0.5 m |
| Bounce test | Restitution | Height of the first rebound |
| Proximity sensor | Range | Nearest surface, the hit flag and samples inside range |
| Collision lanes | Ball mask | Which coloured barrier stops the ball |
| Rewind the shot | Server query time | Target pose when the shot was sent versus 400 ms later |
| Prediction and rollback | Network delay | Corrections and resimulation work |
| Clear the wall | Jump hold time | Whether the runner clears a 2.2 m wall |
| Stair climb | Step limit | How many 40 cm treads the capsule climbs |
| Swing and release | Release timing | Landing distance |
| Moving platform | Deck speed | Horizontal drift after takeoff |
| Braking distance | Brake input | Distance from first braking to rest |
| Racing gates | Steering | Checkpoint crossings |
| Suspension drop | Damping | Chassis travel after a drop |
| Motor sweeper | Motor speed | Revolutions and blocks pushed outside the ring |
| Wind tunnel | Gust speed | Displacement of the pinned sheet’s free edge |
| Safety net | Two-way coupling | Whether the net catches the crate |
| Wrecking pendulum | Launch speed | Blocks knocked out of place |
| Stair tumble | Forward speed | Hip travel and separation between links |
| Breakable masonry | Ball mass | When the wall becomes individual bodies |
| Float or sink | Density | Depth and drift in moving water |
| Thin wall | Continuous collision detection | Fast shots stopped by a 4 cm barrier |

## Arcade rules

| Games | Player decisions | Win condition |
|---|---|---|
| Sky hop and Park it | Aim and power, steering and braking | Land in the ring, or stop in the bay without hitting the bumper |
| Crosswind Court and One Bank | Angle and power | Make a clean basket, or use the cushion once and finish in the ring |
| Precision demolition and Ring drop | Aim and power, swing speed and release | Break the panel, or catch the load inside the bin |
| Double dash and Slalom | Dash delays, successive steering inputs | Reach both pads through the shutters, or cross the racing gates in order |
| Ice house and Double intercept | Aim and strength, aim and delay | Stop inside the house, or tag both moving beacons with one pulse |
| Stunt ramp | Approach speed and ramp angle | Clear the window and settle on all four wheels on the landing deck |
| Harbor swing | Rope release and air drift | Land on the moving ferry and stay aboard |
| Lunar sling | Launch speed and radial burn | Pass two gates in order using the planet’s gravity |
| Tidal locks | Ballast and purge delay | Use buoyancy to swim through two staggered gates in a current |
| Cargo scale | Lever arm and drop delay | Keep both loads on the beam and finish within 3° of level |
| Split line | Starting lane and aim | Knock down three pins while leaving the protected pin upright inside its ring |

Each game computes a reproducible layout from the level number. The reference solution is used for the hint and verification. Scoring uses the simulated outcome, so other inputs can win too. The C# control inputs are integers from 0 to 100. Each round starts a new simulation. The visual models are explanatory geometry and the recorded poses are in metres with Y up.

## Try a change in Unity

1. Create a Universal 3D project. Add Entities, Entities Graphics and the Input System. Install the local package from `unity/com.iafahim.py/package.json`. Import **Playground** from the package’s Samples tab.
2. Choose **py Playground → Build Scene**. Open **Playground Objects** to position the ramp and obstacles. Use **Playground/Settings** to tune the shared assets. The scene builder keeps those assets when rebuilding the scene.
3. Select **Ball** and set **Restitution** to 0. Try Play Mode, stop, set it to 0.85 and compare the first bounce. Duplicate the asset first and reassign the copy on one object if you want just one ball to differ.
4. Select **Player**, tune **Jump Speed** or the step settings, then run with WASD and jump with Space. Give the step limit a little margin above the intended riser. A rounded foot can ride low edges as slopes. Check more than one approach speed.
5. Select **Car**, tune the wheel settings and torque curve, then drive with the arrow keys. Use Right Shift for the handbrake. Keep the starting speed the same when comparing stops.
6. For worker scheduling, allocation ownership, supported authoring shapes and optional Unity Physics queries, see [Unity integration](UNITY.md). Several lab mechanics, including cloth and rollback, need game code. The Playground Inspector covers a subset.

## Reproduce the checks

`npm run verify` runs the .NET recordings and checks distinct experiment readings, finite data, unique starting layouts, a reference win and at least one failed extreme input on every level. It checks the native Py memory counter after disposal.

For QA, run `npm run report` to repeat the .NET verification and write `dist/Solutions.csv`. Each row includes the two input names, one successful pair, one failed pair, both frame counts and the feedback. This file contains spoilers.

After building, set `PY_CHROME` to a Chrome or Chromium executable if Google Chrome is outside the default location. Run `npm test` for all experiment choices, both ends of each game’s level range and a narrow screen. Use `npm run test:all` to exercise all 3,200 solutions through the file’s controls with network access disabled. Full verification takes longer with software rendering. The regular .NET solution build does not require a browser, npm or the browser runtime.

The source lives in [Py.Showcase](../tools/Py.Showcase) and [Py.Browser](../tools/Py.Browser). The browser export links the same game sources as the desktop verifier. The packager resolves runtime module URLs against the document before mapping the resources to local blobs. The Unity tab contains the runtime and renderer license notices.

## Desktop coverage and limits

The 16-game build ran on Linux and Windows x64 under .NET 10. The offline Chromium runtime returned the same serialized shots as .NET for the winning and failing controls on all 3,200 layouts. That comparison covers frames, readings, feedback, scores and hints. It does not cover every possible slider combination.

The Unity 7 Playground camera and the browser renderer are separate. Unity ran 35 Play Mode tests. Linux x64 CoreCLR and IL2CPP standalone players matched all seven deterministic scenarios at one and four workers. The first incremental IL2CPP build crashed during Burst initialization. Moving the scratch project's Burst cache and player output aside and rebuilding produced three consecutive passing launches. The updated fixtures still need a physical ARM64 run.
