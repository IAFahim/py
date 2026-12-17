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
| `WheelState` | rollback | steer angle, angular velocity, rotation angle, suspension length, slips, static anchor, grounded last step |
| `WheelContact` | output | grounded, hit body, `Surface` (the ground body's material id), `Grip` (the surface grip used), `Events` (`Landed`, `Lifted`), point, normal, ground velocity, suspension and friction impulses, motor and brake torque |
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

The car preset uses 2 sub-steps. Drive and stopping are the same within a few percent from 1 to 48 sub-steps; stiffer springs may want more.

## With the core world

`VehicleWorld` steps vehicles whose chassis are bodies in a `World`:

```
world.UpdateBroadphase();
VehicleWorld.Step(in world, bodyIds, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, dt, start, end);
VehicleWorld.Store(in world, bodyIds, chassis, specs, start, end);
VehicleWorld.ApplyReactions(ref world, contacts);
```

`Step` reads the world only, so ranges can run on separate threads against the same world. `Store` writes each chassis velocity back to its `Motion`. `ApplyReactions` then adds the opposite of every wheel impulse to the body it stands on as a `Push`, in wheel index order, so results do not depend on thread count. Static and kinematic ground takes no push; kinematic ground still carries the car through its point velocity.

Wheels cast as rays (`WheelShapes.Ray`) or as a shape from `WheelShapes.AddRoundWheel` (a sphere). `WheelShapes.AddWheel` makes a cylinder; avoid a single huge triangle or quad as ground under it until core covers that case. Casts use the wheel's `Filter`, skip the chassis itself, and ignore triggers and materials that do not collide.

`Motion.Angular` is read in the inertia frame: world angular velocity is `(pose.rot * CenterOfMass.rot) * Angular`.

## Without a world

`VehicleBatch.Step` takes `VehicleBody` arrays and any `IWheelGround`, for tests and hosts with their own physics. `VehicleBatch.ApplyReactions` sends the same reactions to an `IImpulseSink`.

## Tests and benchmark

- `tests/Py.Vehicles.Tests`: `ReferenceTests` (the 26 behaviours of the reference), `DrivingTests`, `DeterminismTests` (rewind, order, parallel, zero warm allocation, random inputs), `WorldTests`, `SpinTests` (closed-form slices against the loop) and `HookTests` (landing and lifting events, surface ids, the grip table, disabled vehicles).
- `benchmarks/Py.Vehicles.Bench`: `--count N`, `--frames N`, `--substeps N`, `--parallel`, `--verify` (rewind check before timing), `--world` (step against a core `World` with a per-phase split; add `--round` for sphere wheel casts). Results are in PLAN.md item 7.
