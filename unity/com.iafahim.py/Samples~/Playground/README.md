# py Playground

A ground, a ramp, a stack of crates, bouncing balls, a gate on a sprung hinge, a wrecking ball on a rope, a character and a car, all stepped by py inside a SubScene.

1. Import this sample from the Package Manager (py > Samples > Playground). It needs Entities, Entities Graphics, the Input System and a Universal render pipeline project.
2. Menu **py Playground > Build Scene**. It makes `Playground.unity`, `Playground Objects.unity` (the SubScene) and, on the first build only, the assets in `Settings/`.
3. Press **Play**. The wrecking ball swings down into the crate stack. WASD moves the character and Space jumps; walk forward into the green gate to push it open and watch it swing back shut. The arrow keys drive the car and Right Shift is the handbrake.

If a later Play session shows only sky, stop Play mode. On the Unity 7 Linux Vulkan Editor, **Edit > Project Settings > Editor > Enter Play Mode Settings > When entering Play Mode > Reload Code and Scene** restored visibility. Wait for the SubScene to load and check the Game view again before editing physics settings.

**py Playground > Rebuild Scene…** asks before replacing the two scenes and keeps everything in `Settings/`. If you built the scene with an older version of this sample, the copy under `Assets/Samples` is still the old one: back up `Settings/`, import Playground again from the Package Manager so the new builder replaces the old copy, and then rebuild to get the gate and the wrecking ball.

## What to change where

| To change | Edit | Read by |
|---|---|---|
| Gravity, solver passes, substeps, room for bodies | `Settings/World.asset` (py World Settings) | `PyWorldBootstrapSystem` |
| How a crate, a ball or the ground behaves: mode, mass, shape, friction, bounce, layers | `Settings/Crate.asset`, `Ball.asset`, `Ground.asset` (py Body) | `PyBodySpawnSystem` |
| A body's size | the object's scale in the SubScene (the asset's shape is for scale 1) | `PyBodyBaker` |
| The character's size, speeds, jump, gravity, slopes, steps, layers | `Settings/Player.asset` (py Character) | `PyCharacterSystem` |
| The car's chassis, wheels, suspension, tyres, engine, gears, steering, brakes | `Settings/Car.asset` (py Vehicle) | `PyVehicleSystem` |
| The gate's swing limits, how hard it springs shut, and where its hinge pin sits | the **Gate Hinge** object (py Joint: Hinge with Limit and a Target drive) | `PyStepSystem` |
| The wrecking ball's rope length and weight | the **Wrecking Ball Rope** object (py Joint: Rope, Maximum in metres) and `Settings/Wrecking Ball.asset` | `PyStepSystem`, `PyBodySpawnSystem` |
| Keys and gamepad buttons | `Settings/Controls.inputactions` | `PlaygroundInputSystem` |
| How often py steps | Entities' fixed step (`FixedStepSimulationSystemGroup.Timestep`, 60 per second by default); py follows it | `PyWorldBootstrapSystem` |

Add more: drop a cube, sphere or capsule into the SubScene and add **py > py Body** with a Body asset (Create > py > Body). To connect two bodies, add **py > py Joint** to an empty object and drag the two bodies into **Body A** and **Body B**; the gate and the wrecking ball are worked examples, and [docs/UNITY.md](https://github.com/IAFahim/py/blob/main/docs/UNITY.md#connect-two-bodies-with-a-joint) explains every field. Your own game code moves a character by writing `PyCharacterInput` and a car by writing `PyVehicleInput`; this sample's `PlaygroundInputSystem` is one such writer.

Asset edits reach a body, character or car when it is created, so change them outside Play mode (or rebuild the SubScene's entities) to see them; World settings apply at once.

The wheels you see are for looks only: they do not turn or spin with the wheels py simulates.
