# Vehicle core — algorithm reference (from Unity Vehicles 0.1.1-exp.1)

Source studied: `com.unity.vehicles` 0.1.1-exp.1 (`Runtime/*.cs`, `Runtime/Authoring/*.cs`, `Documentation~`),
the Unity Physics helpers it calls (`com.unity.physics`), and how `ECS-Network-Racing-Sample` uses it.
Everything below is written in our own words and pseudocode so that `py` can re-implement the vehicle
core without Unity. Where the Unity code has a quirk or bug, it is called out with **QUIRK** and a
recommendation for `py` (keep-for-parity vs. fix). Nothing here depends on ECS.

Conventions (Unity): left-handed, Y up, +Z forward, +X right. `rotate(q, v)` rotates a vector.
`RotateY(a)` with positive `a` turns +Z towards +X (i.e. a positive steer angle steers **right**).
`math.EPSILON` = 1.1920929e-7f. All math is `float` (32-bit).

---------------------------------------------------------------------------------------------------

## 1. Data model

### 1.1 Vehicle (one per chassis rigid body)

| Field | Unit | Meaning / default |
|---|---|---|
| `BodyCollider` | collider | Chassis collider as authored (before wheel-protector children are added). |
| `SubstepCount` | int | Vehicle sub-steps per physics step. Authoring default **12**; inspector range 4..32; baked as `clamp(v, 1, 32)`. |
| `Dimensions` | m (x=width, y=height, z=length) | Default **(1.8, 2.0, 4.5)**; each component clamped to ≥ 1e-6. Used for `VirtualScale` and aero areas. |
| `UseContactFiltering` | bool | Default **true**. Enables chassis-vs-mesh contact normal smoothing (§4.1). |
| `ContactSurfaceNormalAngleThresholdCos` | – | `cos(10°)` by default (authored in degrees, baked as cosine). |
| `HardTerrainFeatureAngleThresholdCos` | – | `cos(60°)` by default. |
| `VirtualScale` | – | `clamp(Dimensions.z / 4, 0.01, 1)`. Size-relative speed reference used for thresholds (default 1.0). |
| `AntiCreepReferenceIsSet/Position` | – | Declared, **never used**. Ignore. |

The chassis is an ordinary dynamic rigid body: mass, inverse inertia (diagonal, in an "inertia frame"
with rotation `InertiaOrientation`), centre of mass `CoM` (body-local), linear velocity (world),
angular velocity (stored in the inertia frame, Unity convention).

### 1.2 Wheel (static configuration, per wheel)

| Field | Unit | Default (authoring) | Bake rule |
|---|---|---|---|
| `Radius` | m | 0.35 | clamp ≥ 1e-5 |
| `Width` | m | 0.2 | clamp ≥ 1e-5 |
| `Mass` | kg | 30 | clamp ≥ 1e-5. Only used for spin inertia. |
| `SuspensionMaxLength` | m | 0.3 | clamp ≥ 0. Full travel; spring is unloaded at full extension. |
| `SuspensionSpringRate` | **N/mm** | 50 | clamp ≥ 0. Converted to N/m by ×1000 at use. |
| `SuspensionDampingRate` | N·s/m | 6000 | clamp ≥ 0. Single coefficient for bump and rebound. |
| `VisualSuspensionSharpness` | 1/s | 30 | visual only. |
| `AntiRollBarStiffness` | N/m (doc says "max force") | 10000 | clamp ≥ 0 |
| `FrictionCurveMaximum` | (slip, μ) | (0.2, 1.75) | see below |
| `FrictionCurveMinimum` | (slip, μ) | (0.6, 1.0) | see below |
| `FrictionCircleStrength` | 0..1 | 0.75 | clamp [0,1] |
| `AddWheelProtectorColliders` | bool | true | |
| `WheelCollider` | convex shape | cylinder hull, 6 sides | see §2.2 |
| `SpinEntity` | – | – | visual only |

Friction-curve bake rules (in this order): if `Min.x < Max.x` then `Min.x = Max.x + EPSILON`;
`Max.x = saturate(Max.x)`; `Min.x = saturate(Min.x)`; `Max.y = max(Max.y,0)`; `Min.y = max(Min.y,0)`.

Wheel-collider authoring extras: `WheelColliderSideCount` = 6; `WheelProtectorColliderProvidesContacts`
= false (material response `Collide`, or `CollideRaiseCollisionEvents` if true); protector physics
material (friction/restitution/combine) defaults to Unity's default material; collision filter =
wheel GameObject layer + global layer matrix + include/exclude overrides (exclude wins).

### 1.3 WheelOnVehicle (per-wheel runtime state, stored on the vehicle in wheel order)

Topology (set when wheels are added):
- `SuspensionLocalTransform` (pos, rot): wheel mount in chassis space. **Origin = wheel centre at full
  compression (suspension length 0); travel direction = rot·(0,-1,0).**
- `AxlePairedWheelIndex` (−1 if none): the other wheel on the same axle (left/right pair), used by the
  anti-roll bar and Ackermann. `WheelProtectorChildColliderIndex` (−1 if none).
- `Wheel`: a copy of the wheel config (refreshed when a "wheel data dirty" flag is set).

Set by the control layer each tick (inputs to physics):
- `MotorTorque` (N·m, signed), `BrakeTorque` (N·m, ≥0), `AngularVelocityLimit` (rad/s; 0 = disabled),
  `SteerAngle` (**radians**; the Unity doc comment says degrees — QUIRK, it is radians),
  `DisableStaticFrictionSingleFrame` (bool).

Persistent dynamic state (carried between steps — must be saved for rollback, §5):
- `AngularVelocity` (rad/s, signed; positive = rolling forward),
- `RotationAngle` (rad, visual, wrapped with C-style fmod by 2π — can be negative),
- `SuspensionLength` (m; 0 = fully compressed, MaxLength = fully extended),
- `FrictionSlip` (float2; x = longitudinal slip ratio, y = normalised lateral slip, both in [−1,1];
  **read at the start of the next substep/step to compute the friction clamp**),
- `StaticFrictionReferenceIsSet`, `StaticFrictionRefPosition` (anti-creep anchor),
- `VisualSuspensionLength` (visual only).

Per-step outputs (cleared at the start of every step):
- `IsGrounded`, `WheelHit` (fraction, position, surface normal, body id/entity, material),
  `SuspensionImpulse` (float3, sum over substeps, N·s), `FrictionImpulse` (float3, N·s),
  `FrictionSpeed` (float2: x = forward, y = right contact-patch speed relative to ground, m/s).

### 1.4 WheelControl (per controllable wheel)

| Field | Default | Bake |
|---|---|---|
| `MaxSteerAngle` | authored as degrees (default 0, range −90..90) | **stored in radians**. Negative flips direction. |
| `AckermanCoefficient` | 0.7 | clamp [−1,1] |
| `MotorTorqueCoefficient` | 1 | saturate. Weight in torque split; >0 marks the wheel "driven". |
| `BrakeTorqueCoefficient` | 1 | saturate |
| `HandbrakeTorqueCoefficient` | 1 | saturate |
| `SpinResistanceTorque` | 0 N·m | max(0, v) |

### 1.5 VehicleControl (raw inputs, per tick)

`RawSteeringInput` [−1,1], `RawThrottleInput` [0,1], `RawBrakeInput` [0,1], `HandbrakeInput` [0,1],
`ShiftUpInput`, `ShiftDownInput`, `EngineStartStopInput` (toggle, edge).

### 1.6 VehicleControlData (powertrain config + state)

`RPM_TO_ANGULAR = 0.10472` (rad/s per RPM).

| Field | Default | Bake |
|---|---|---|
| `EngineMaxAngularVelocity` | 7000 RPM | ×0.10472, ≥ EPSILON |
| `EngineIdleAngularVelocity` | 700 RPM | ×0.10472, ≥ EPSILON (only used in auto-shift-to-neutral test) |
| `EngineAngularVelocityCalculation` | **Minimum** (enum Minimum=0, Average=1, Maximum=2) | |
| `EngineMaxTorque` | 300 N·m | ≥ 0 |
| `EngineTorqueCurve` | sampled curve, keys (0,0.5)→(1,1), 3 samples (component `Reset()` default) | §1.7 |
| `EngineBrakingIntensity` | 0.25 | saturate. **Declared but never used** (no engine braking exists). |
| `EngineAngularInertia` | 0.5 kg·m² | ≥ EPSILON |
| `EngineStartOnAwake` | true | sets the pending start request at spawn |
| `EngineStartOnThrottle` | false | |
| `TransmissionIsAutomatic` | true | |
| `TransmissionForwardGearRatios` | [8, 5.5, 4, 3, 2.2, 1.7] | ≤ 31 entries usable |
| `TransmissionReverseGearRatios` | [−7] | |
| `TransmissionFinalGearRatio` | 3 | clamp [EPSILON, 10000] |
| `TransmissionShiftUpAngularVelocity` | 6000 RPM | ×0.10472; forced < EngineMax and > ShiftDown (by EPSILON) |
| `TransmissionShiftDownAngularVelocity` | 2000 RPM | ×0.10472 |
| `SwapThrottleAndBrakeInReverse` | true | |
| `SteerSpeed` | 5 /s | ≥0 (steering position units per second) |
| `SteeringSensitivityLowSpeed` | 1 | [0,1] |
| `SteeringSensitivityHighSpeed` | 0.2 | [0,1] |
| `SteeringSensitivitySpeedReference` | 100 m/s | ≥0 |
| `MaxBrakeTorque` | 40000 N·m | ≥0 |
| `WheelAngularVelocityLimit` | −1 (off) | baked `max(v,0)`; **it is a linear speed in m/s**, divided by radius at use |
| `AeroDragCoefficient` | 0.35 | |
| `AeroDragOffset` | 0 (m, body-local, relative to CoM) | |
| `AeroDownforceCoefficient` | 0.1 | |
| `AeroDownforceOffset` | 0 | |

Runtime state: `EngineIsRunning`, `EngineAngularVelocity` (rad/s), `EngineTorque`,
`TransmissionCurrentGear` (int: 0 = N, +k = Dk, −k = Rk; **starts at 0**),
`TransmissionCurrentGearRatio` (= gear ratio × final ratio; 0 in N), `ThrottlePosition`,
`BrakePosition`, `SteeringPosition`, debug outputs `AeroDragImpulse/Position`,
`AeroDownforceImpulse/Position`, `RelativeForwardSpeed`, `WheelSpeed`.
`EngineStartStop { bool Start; enabled flag }` = pending engine start/stop request.
Control events (StartEngine, StopEngine, ShiftUp, ShiftDown) are output-only.

### 1.7 SampledCurve

Baked: `XRange = (firstKey.time, lastKey.time)`, `N = max(2, SamplesCount)` values,
`value[i] = curve(i * (XRange.y − XRange.x)/(N−1))`, NaN → 0.
**QUIRK:** sample positions do not add `XRange.x`; correct only when the curve starts at x = 0.
For `py`: store an explicit sample table; sample at `XRange.x + i·step`.

Evaluate(x):
```
x  = clamp(x, XRange.x, XRange.y)
u  = saturate((x - XRange.x) / (XRange.y - XRange.x))
fi = u * max(0, N - 1)
lo = clamp(floor(fi), 0, N-1); hi = clamp(ceil(fi), 0, N-1)
return lerp(value[lo], value[hi], fi mod 1)
```

### 1.8 Tyre friction curve (piecewise linear, three points)
```
F(t; Max, Min):
  if t <= 0 or Max.x <= 0 or Min.x <= 0: return 0
  if t > Min.x:                      return Min.y
  if t <= Max.x:                     return Max.y * (t / Max.x)
  /* Max.x < t <= Min.x */           return lerp(Max.y, Min.y, (t - Max.x)/(Min.x - Max.x))
```
`F(NaN) = 0` (all comparisons false).

---------------------------------------------------------------------------------------------------

## 2. Per-step physics (VehiclePhysicsSystem)

### 2.1 Where it runs and what dt is

Unity order inside one fixed physics tick (non-networked):
1. `VehicleControlSystem` (§2.10) — runs **once per rendered frame**, before the fixed-step group,
   with the *frame* `dt` (variable). In the netcode sample it runs inside the predicted loop, once per
   tick, with the *tick* `dt` (§5). `py` should always run it once per fixed tick.
2. Before physics: rebuild the vehicle compound collider if dirty (§4.2).
3. Rigid-body step: build world → contacts → **vehicle contact modification (§4.1)** → solve
   (gravity is added here) → integrate positions → export.
4. **After physics: vehicle step** (this section), using the *already integrated* chassis transform
   and velocity. The collision world it queries is the snapshot built at the start of the tick
   (Unity does not re-sync broadphase by default), so other dynamic bodies are seen at their
   pre-integration poses. Impulses written here change chassis velocity, which is integrated on the
   next tick.

`dt` = fixed physics step (default 1/60 s). `n = SubstepCount`. `h = dt / n` (if `n == 0` Unity uses
`h = dt` but then the substep loop runs zero times — nothing happens; baking guarantees n ≥ 1).
`invH = h == 0 ? 0 : 1/h`. `gV = gravity * h` (world gravity, default (0, −9.81, 0)).
Longitudinal slices `S = 12`, `hs = h / S`.

**Recommendation for py:** keep the same logical order (control → rigid-body solve/integrate →
vehicle), but run the wheel casts against an up-to-date collision world. Equivalent alternative:
control → vehicle → solve, which is the same cycle shifted; pick one and keep it fixed for determinism.

### 2.2 Wheel cast shape

The cast shape is a convex hull of a cylinder whose axle is local X:
`2·N` points `(±W/2, R·cos(2πk/N), R·sin(2πk/N))`, k = 0..N−1, N = `WheelColliderSideCount` (6).
Hull built with Unity defaults: bevel (convex) radius 0.05 m, simplification tolerance 0.015 m,
min angle 2.5°. (The bevel radius rounds edges without growing the hull.) The same shape is used as the
wheel-protector collider.

For `py`, any convex "wheel" shape is acceptable (cylinder hull, capsule along X, or a sphere/ray for a
cheaper variant) as long as the hit `fraction` is along the travel distance; record which one you use
because it changes behaviour on edges/kerbs.

### 2.3 Per-step pseudocode (one vehicle)

```
input : chassis pose (P, Q) after integration, mass props, velocity (v, ω_inertia),
        wheels[], gravity g, dt
derived: worldCoM = P + rotate(Q, CoM)

// ---------- Phase A: per wheel, once per step ----------
for each wheel i:
    clear IsGrounded, WheelHit, SuspensionImpulse, FrictionImpulse, FrictionSpeed
    // frames
    steeredLocal  = SuspensionLocalTransform ∘ (rotation RotateY(SteerAngle), pos 0)
    T             = (Q,P) ∘ steeredLocal                       // steered suspension world transform
    dir           = rotate(T.rot, (0,-1,0))                    // travel direction (down)
    fwd, right, up= rotate(T.rot, +Z), rotate(T.rot, +X), rotate(T.rot, +Y)
    R             = max(Radius, EPSILON); invR = 1/R
    I             = max(Mass * R*R, EPSILON); invI = 1/I       // (deliberately "a bit high": drivetrain)
    if wheel has a cast shape:
        L = max(SuspensionMaxLength, 0.05 * R)                 // cast distance
        hit = CastConvexClosest(shape, from = T.pos, to = T.pos + dir*L, orientation = T.rot,
                                filter = wheel filter, ignoreBody = this chassis,
                                accept only materials with response Collide / CollideRaiseEvents)
        if hit:
            if dot(hit.normal, up) > 0:
                IsGrounded = true; WheelHit = hit
                SuspensionLength = clamp(hit.fraction * L, 0, SuspensionMaxLength)
                hitVel = (hit body is non-static) ? pointVelocity(hitBody, hit.position) : 0
            // else: NOT grounded and SuspensionLength is left at its previous value (QUIRK)
        else:
            SuspensionLength = SuspensionMaxLength             // snap fully extended
    BrakeTorque = max(BrakeTorque, 0)
    if BrakeTorque != 0: MotorTorque = 0                       // brakes cut drive
    wheelCentre = T.pos + dir * SuspensionLength
    patch       = wheelCentre + dir * R                        // "centered thread point" = contact
    subLen      = SuspensionLength                             // substepped suspension length
```
Notes:
- `hitVel` is the hit body's linear velocity at the hit point (`v + ω×(p − com)`), for kinematic and
  dynamic bodies ("non-static" = body index < number of dynamic bodies). Static → 0.
- The contact patch used for friction and its application point is **not** the cast hit position; it is
  wheel centre + R along the suspension direction.
- Frames (`T`, `fwd/right/up`, `patch`) are **fixed for the whole step**; only velocities change in
  substeps.

```
// ---------- Phase B: substeps ----------
for s in 0 .. n-1:
    for each wheel i:   // all wheels read the same chassis velocity (Jacobi within a substep)
        load = 0; Fx = 0; Fy = 0

        // contact-patch speed
        vp  = chassisPointVelocity(patch) - hitVel
        vpp = vp - project(vp, WheelHit.normal)      // project onto ground plane (normal 0 if airborne → no-op)
        FrictionSpeed = (dot(vpp, fwd), dot(vpp, right))
        absVx = |FrictionSpeed.x|; absVy = |FrictionSpeed.y|

        // ===== suspension =====
        if IsGrounded:
            vs   = chassisPointVelocity(T.pos) + gV - hitVel        // note: + gravity*h anticipation
            prev = subLen
            subLen = clamp(subLen + dot(vs, WheelHit.normal) * h, 0, SuspensionMaxLength)
            k    = SuspensionSpringRate * 1000                     // N/m
            Fs   = (SuspensionMaxLength - subLen) * k              // spring, zero at full extension
            Fs  -= ((subLen - prev) * invH) * SuspensionDampingRate // damper on extension speed
            Fs   = max(Fs, 0)                                       // suspension can only push
            Jsusp_i = Fs * h * WheelHit.normal                       // along SURFACE NORMAL
            SuspensionImpulse += Jsusp_i
            load = Fs
        else:
            SuspensionImpulse = 0; Jsusp_i = 0

        if SuspensionMaxLength <= 0 and IsGrounded:                 // rigid wheel, no suspension
            load = effectiveMass(chassis, dir, patch) * dot(g, dir) // see QUIRK below

        // ===== friction clamp from PREVIOUS slip =====
        sx = |FrictionSlip.x|; sy = |FrictionSlip.y|
        maxFx = (sx < Max.x ? Max.y : F(sx)) * load
        maxFy = (sy < Max.x ? Max.y : F(sy)) * load

        // ===== lateral =====
        vxRef = max(absVx, VirtualScale)
        FrictionSlip.y = IsGrounded ? atan2(FrictionSpeed.y, vxRef) * (180/π) * 0.01111 : 0
        Fy = (FrictionSlip.y >= 0 ? -1 : +1) * F(|FrictionSlip.y|) * load

        // ===== longitudinal: S = 12 slices of explicit Euler on wheel spin =====
        a     = invI * hs
        dωM   = MotorTorque * a
        dωB   = BrakeTorque * a
        c     = R * a
        vxDen = sign(FrictionSpeed.x) * max(absVx, 0.2)            // sign(0) = 0 → see QUIRK
        repeat S times:
            if BrakeTorque == 0: ω += dωM
            if IsGrounded:
                d   = ω*R - FrictionSpeed.x                         // >0 wheelspin, <0 wheel slip
                FrictionSlip.x = d / vxDen
                f   = sign(d) * load * F(|FrictionSlip.x|)
                ω  -= f * c                                         // reaction torque f*R on the wheel
                Fx += f / S                                         // average over slices
            if BrakeTorque > 0:
                ω0 = ω
                ω -= (ω > 0 ? dωB : -dωB)
                if (ω0 < 0 and ω >= 0) or (ω0 > 0 and ω <= 0): ω = 0   // brakes never reverse spin
        FrictionSlip.x = IsGrounded ? (ω*R - FrictionSpeed.x) / vxDen : 0

        // output can never exceed what the input torque could transmit
        if BrakeTorque > 0: Fx = clamp(Fx, -BrakeTorque*invR, BrakeTorque*invR)
        else:               Fx = clamp(Fx, -|MotorTorque|*invR, |MotorTorque|*invR)
        FrictionSlip = clamp(FrictionSlip, -1, 1)

        // ===== speed limiter =====
        if AngularVelocityLimit != 0:
            ω = clamp(ω, -AngularVelocityLimit, AngularVelocityLimit)
            if IsGrounded:
                over = absVx - AngularVelocityLimit * R
                if over > 0: Fx += load * over * (FrictionSpeed.x >= 0 ? -1 : +1)

        // ===== static friction (anti-creep) =====
        thr = 0.2 * VirtualScale
        if !DisableStaticFrictionSingleFrame and IsGrounded and absVx < thr and absVy < thr
           and MotorTorque == 0 and |ω| < 0.5:
            if !StaticFrictionReferenceIsSet:
                StaticFrictionReferenceIsSet = true; StaticFrictionRefPosition = patch
            else:
                StaticFrictionRefPosition += projectOnPlane(hitVel * h, up)   // ride moving ground
                off = projectOnPlane(StaticFrictionRefPosition - patch, up)
                Fpos = off * 1e4 * load * h                                   // spring-to-anchor term
                Fx += dot(Fpos, fwd); Fy += dot(Fpos, right)
        else:
            StaticFrictionReferenceIsSet = false
        DisableStaticFrictionSingleFrame = false     // consumed by the FIRST substep only

        Fx = clamp(Fx, -maxFx, maxFx); Fy = clamp(Fy, -maxFy, maxFy)

        // ===== friction circle (combined slip) =====
        r  = saturate(|FrictionSlip.x| / Max.x) * FrictionCircleStrength
        Fy *= 1 - r^3

        Jfric_i = (Fx * fwd + Fy * right) * h        // axes are wheel axes, NOT re-projected to ground
        FrictionImpulse += Jfric_i

    // ---- apply all wheels' impulses to the chassis once per substep ----
    JL = 0; JA = 0
    for each wheel i:
        if AxlePairedWheelIndex >= 0 and AntiRollBarStiffness > 0 and SuspensionMaxLength > 0
           and IsGrounded(i) and IsGrounded(pair):
            arb = (subLen(pair) - subLen(i)) * AntiRollBarStiffness * 0.5 * h
            Jsusp_i += arb          // QUIRK: scalar added to all 3 components; see below
        JL += Jsusp_i;  JA += cross(T_i.pos - worldCoM, Jsusp_i)   // suspension acts at the mount
        JL += Jfric_i;  JA += cross(patch_i - worldCoM, Jfric_i)   // friction acts at the patch
    v += JL * invMass
    ω_inertia += rotate(inverse(Q), JA) * invInertiaDiag             // QUIRK: body frame, not inertia frame

// ---------- Phase C: once per step ----------
for each wheel i:
    RotationAngle = fmod(RotationAngle + ω * dt, 2π)                // full dt
    queue impulse  -(SuspensionImpulse + FrictionImpulse) at WheelHit.position on WheelHit.body
after ALL vehicles are stepped:
    for each queued impulse: if body exists, is dynamic and not kinematic → apply at point
```

Integration scheme summary:
- Chassis: velocity-level impulses, `n` times per step, symplectic with the engine's position
  integration once per step (positions never move inside substeps).
- Suspension length: explicit Euler on the relative normal velocity inside substeps, **re-initialised
  every step from the geometric cast**. The damper therefore sees the anticipated relative velocity
  `dot(v_mount + g·h − v_ground, n)`.
- Wheel spin: explicit Euler with `n × 12` slices per step (144 at default settings), motor first,
  tyre reaction second, brake last (so brakes can lock the wheel).
- `dt` enters as: `h = dt/n` for every impulse (`F·h`), `gV = g·h`, `hs = h/12` for wheel spin,
  static-friction term `·h` inside the force and `·h` again when turned into impulse, `RotationAngle`
  uses full `dt`.

### 2.4 Suspension details

- Spring: linear, `F = k·(Lmax − L)`, no preload, no bump stop force (at `L = 0` the wheel-protector
  collider takes over via the rigid-body solver, §4.2), no droop force (clamped to ≥ 0 total force).
- Damper: linear, symmetric, on `(L_new − L_prev)/h`.
- Direction: the impulse is along the **hit surface normal**, applied at the **suspension mount point**
  (steered suspension origin), not at the contact.
- Tyre load (`load`) = spring+damper force magnitude after clamping. Anti-roll bar is **not** included
  in the load and **not** included in `SuspensionImpulse` (so it is not reacted onto the ground body).
- Zero-travel wheel (`SuspensionMaxLength <= 0`): no spring impulse at all; load is computed from an
  "effective mass" times gravity along the suspension axis. Unity's helper (QUIRK): computes
  `j = cross(normalize(point − com), normalize(dir))`, `invEff = Σ (j·j) * invInertiaDiag`, returns
  `invEff < 1e-5 ? 0 : 1/invEff` — it ignores inverse mass and is called with the CoM-local transform
  instead of the body's world transform, so a wheel directly under the CoM gets load 0.
  **py:** implement as `1 / (invMass + (r×d)·I⁻¹_world·(r×d))` and mark divergence, or drop
  zero-travel wheels from scope.
- Anti-roll bar: per wheel, `F = (L_pair − L_self) · K_arb · 0.5` added on the *more compressed* side
  as positive suspension force; only if both paired wheels are grounded.
  **QUIRK:** Unity adds the scalar impulse to x, y and z of the impulse vector. **py:** apply
  `arb · WheelHit.normal` (the obvious intent); note the divergence.

### 2.5 Tyre model

- Slips:
  - Longitudinal slip ratio `κ = (ωR − vx) / (sign(vx)·max(|vx|, 0.2))`, clamped to [−1,1] for storage.
  - Lateral slip `σ = atan2(vy, max(|vx|, VirtualScale)) / 90°` (constant `0.01111 ≈ 1/90`), in
    (−1, 1). `σ = 1` means a 90° slip angle.
- Same three-point curve `F` is used for both directions; force = `μ(|slip|) × load` (linear load
  sensitivity: no load-dependent μ).
- Lateral force opposes `vy`; longitudinal force sign = `sign(ωR − vx)` (wheelspin pushes car forward,
  locked wheel pulls it back).
- Combined slip: lateral force scaled by `1 − (saturate(|κ|/Max.x) · FrictionCircleStrength)^3`.
  Longitudinal force is not reduced by lateral slip.
- Grip ceiling: each axis clamped to `μ_clamp × load`, where `μ_clamp` comes from the *previous*
  slip (peak μ while below peak slip). This clamp is applied after the speed limiter and static
  friction terms are added.
- **Free-rolling wheels generate no longitudinal force**: with `MotorTorque = 0` and `BrakeTorque = 0`
  the output `Fx` is clamped to `0`. There is **no rolling resistance** except `SpinResistanceTorque`
  (which the control layer turns into a brake torque when no drive torque is applied).
- **QUIRK (division by zero):** if `FrictionSpeed.x` is exactly 0 then `vxDen = 0` and `κ = d/0`
  (±∞, or NaN when `d = 0`). Unity happens to survive because its NaN-aware `min/max` turn
  `clamp(NaN,−1,1)` into 1 and `saturate(NaN)` into 1. **py must define this:** use
  `vxDen = (vx >= 0 ? +1 : −1) * max(|vx|, 0.2)`. Record it as an intentional divergence.
- **QUIRK (brake on a stopped wheel):** when `ω == 0` exactly the brake step does `ω += dωB` (the
  "ω > 0" test fails) and the zero-crossing guard does not fire, so a braked stationary wheel jitters
  by ±dωB. **py:** if `ω == 0` leave it 0.

### 2.6 Steering, Ackermann (control layer, §2.10)

`SteerAngle = SteeringPosition × MaxSteerAngle` (radians). If `AckermanCoefficient != 0`:
`side = SuspensionLocalTransform.pos.x < 0 ? −1 : +1`; if `side == sign(SteerAngle)` (this wheel is
on the inside of the turn) `SteerAngle *= lerp(1, 1 + Ackerman, |SteerAngle| / MaxSteerAngle)`.
The steer rotation is about the suspension's local Y axis.

### 2.7 Engine, transmission, "differential"

- Engine speed is **kinematically locked** to the wheels when connected (`gearRatio != 0` and at least
  one driven wheel): `ωe = ω_ref × gearRatio`, where `ω_ref` over driven wheels (`MotorTorqueCoefficient
  > 0`) is: Minimum (smallest |ω|, signed value kept; start at +∞), Maximum (largest |ω|; start at 0,
  compares |ω| to the stored signed value — QUIRK), or Average (mean ω, mean radius, and the hit-body
  velocity of the **last** driven wheel divided by count — QUIRK).
- `EngineTorque = curve(saturate(ωe/ωmax)) × Tmax × throttle` (only if running and throttle > 0).
- Disconnected (neutral / no driven wheels): `ωe += (EngineTorque / Ie) × dt` (free-revving; it never
  decays because there is no friction/engine braking — QUIRK).
- `ωe = clamp(ωe, 0, ωmax)`.
- Transmission torque `Tt = gearRatio × EngineTorque` (gearRatio already includes the final drive and
  is negative in reverse).
- No differential model: each driven wheel gets `Tt × coef_i / Σcoef` (fixed split; an open/locked
  diff is not modelled — wheels are coupled only through the chassis).
- Rev limiter: driven wheels get `AngularVelocityLimit = min(WheelAngularVelocityLimit/R or ∞,
  ωmax / |gearRatio|)`.

Gear changes (`ShiftInto(target)`): target 0 → ratio 0; target k>0 → `Forward[k−1] × final` (fails if
out of range); target k<0 → `Reverse[−k−1] × final` (fails if out of range). Events are emitted with
reversed names (moving to a lower gear number emits "ShiftUp") — QUIRK, cosmetic.

Automatic shifting (speed = `RelativeForwardSpeed`, radius = reference wheel radius, VS = VirtualScale):
```
up   = ShiftUpAngVel   / gearRatio * radius        // speeds; negative in reverse
down = ShiftDownAngVel / gearRatio * radius
if gear == 0:
    if speed > -0.4*VS and RawThrottle > 0: gear = 1
    elif speed < 0.4*VS and RawBrake > 0:   gear = -1
elif gearRatio == 0: nothing
elif gear > 0:
    if speed >= up: gear+1 (if exists)
    elif speed < down:
        if gear == 1 and RawThrottle == 0 and RelativeForwardSpeed < VS and ωe <= ωidle: gear = 0
        elif gear > 1: gear-1
else (gear < 0):
    if speed <= up: gear-1 (if exists)
    elif speed > down:
        if gear == -1 and RawBrake == 0 and RelativeForwardSpeed > -VS: gear = 0
        elif gear < -1: gear+1
```
Manual: `ShiftUpInput` → gear+1, else `ShiftDownInput` → gear−1.

### 2.8 Braking and handbrake

Per controllable wheel: `BrakeTorque = max(BrakePosition·MaxBrake·brakeCoef,
Handbrake·MaxBrake·handbrakeCoef)`; if `|MotorTorque| <= EPSILON` then
`BrakeTorque = max(BrakeTorque, SpinResistanceTorque)`. In physics any `BrakeTorque > 0` zeroes the
motor torque and switches the `Fx` clamp to `BrakeTorque/R`.

### 2.9 Aerodynamics (control layer)

Areas from `Dimensions (x,y,z)`: frontal `Az = x·y`, side `Ax = y·z`, top `Ay = x·z`.
Local chassis velocity `u = rotate(inverse(Q), v)`.
- Drag (if Cd > 0): local impulse component `i` = `−0.6125·Cd·A_i·u_i·|u_i|·dt` (0.6125 = ½·1.225 kg/m³),
  rotated to world, applied at `world(CoM + AeroDragOffset)`.
- Downforce (if Cl > 0): `−0.6125·Cl·Ay·u_z²·dt · chassisUp`, applied at `world(CoM + AeroDownforceOffset)`.
  No lift; symmetric for forward/backward.
Applied as a point impulse (linear + angular, correctly via the inertia frame), before the rigid-body solve.

### 2.10 Control step pseudocode (VehicleControlJob), once per tick

```
dt = max(dt, 1e-6); clear control events
u = rotate(inverse(Q), v); vF = u.z
target = lerp(LowSens*RawSteer, HighSens*RawSteer, |vF| / SpeedRef)   // unclamped lerp (QUIRK above SpeedRef)
SteeringPosition = stepTowards(SteeringPosition, target, SteerSpeed*dt)  // linear rate limit
compute ω_ref, radius_ref, hitVel_ref over driven wheels (§2.7)
WheelSpeed = ω_ref * radius_ref
RelativeForwardSpeed = vF - dot(hitVel_ref, chassisForward)
connected = gearRatio != 0 and drivenCount > 0
thr = 0.3*VS
if SwapInReverse and (RelativeForwardSpeed < -thr or gearRatio < 0) and WheelSpeed < thr:
    ThrottlePosition = RawBrake; BrakePosition = RawThrottle
else:
    ThrottlePosition = RawThrottle; BrakePosition = RawBrake
if EngineStartStopInput: request(stop if running else start)
if !running and StartOnThrottle and ThrottlePosition > 0: request(start)
engine update (§2.7); shift (auto or manual); Tt = gearRatio * EngineTorque
for each wheel with WheelControl:
    steering (§2.6)
    if |Tt| > 0.01: DisableStaticFrictionSingleFrame = true
    MotorTorque = connected and coef != 0 and Σcoef > 0 ? Tt * coef/Σcoef : 0
    BrakeTorque (§2.8); AngularVelocityLimit (§2.7)
aero (§2.9)
then (separate pass): apply pending EngineStartStop: Start → running=true (+event);
                      Stop → running=false, ωe=0 (+event); clear request
```
Note the engine start/stop request takes effect **after** this tick's torque was computed, i.e. the
first tick after spawning still produces no torque.

---------------------------------------------------------------------------------------------------

## 3. Constants and epsilons (complete list)

| Value | Where |
|---|---|
| `EPSILON = 1.1920929e-7` | floor for radius and wheel inertia; spin-resistance "no motor" test; friction-curve min-x nudge; bake floors |
| `0.05 · R` | minimum cast distance |
| `12` | longitudinal slices per substep |
| `1000` | N/mm → N/m |
| `0.01111` (≈1/90) | degrees → normalised lateral slip |
| `0.2` m/s | floor on |vx| in the longitudinal-slip denominator |
| `VirtualScale = clamp(len/4, 0.01, 1)` | lateral-slip speed floor; thresholds below |
| `0.2·VS` m/s, `0.5` rad/s, `1e4` | static-friction speed threshold, spin threshold, anchor gain |
| `3` | friction-circle exponent |
| `0.5` | anti-roll bar factor |
| `0.6125` | ½ρ air |
| `1e-6` | control dt floor |
| `0.3·VS`, `0.4·VS`, `1.0·VS` | reverse-swap, neutral-exit, neutral-entry speed thresholds |
| `0.01` N·m | transmission torque that disables static friction this step |
| `0.10472` | RPM → rad/s |
| `1e-5` | wheel radius/width/mass floor (bake); effective-mass cut-off |
| `1e-6` | Dimensions floor (bake) |
| substeps 1..32 (default 12), sides 6 | bake |
| hull bevel 0.05 m, tolerance 0.015 m, min angle 2.5° | wheel cast hull |
| `cos 10°`, `cos 60°`, `1 − cos10°` | contact filtering (§4.1) |
| gravity (0,−9.81,0), dt 1/60 | engine defaults (sample uses defaults) |

---------------------------------------------------------------------------------------------------

## 4. Collider-side systems

### 4.1 VehicleContactModificationSystem (chassis-vs-mesh normal smoothing)

Runs between narrow-phase contact creation and Jacobian building. For every non-trigger contact
manifold where exactly one body is a vehicle with `UseContactFiltering`, and the other body's collider
is a composite (mesh/terrain/compound) whose hit leaf is a triangle or quad:

On the first contact point of a manifold:
```
scale = 1
nFace = world normal of the hit triangle/quad (body rot × child rot × polygon plane normal)
vC    = chassis velocity at the contact point
if |vC|² > EPSILON:
    if dot(-normalize(vC), nFace) > HardTerrainFeatureAngleThresholdCos (cos60): return  // driving INTO a face (wall, step riser): keep real contact
nC = contact normal oriented towards the vehicle
c  = dot(nFace, nC)
if c > cos(10°) or c < 1 - cos(10°): return       // already face-aligned, or ~perpendicular: keep
scale = c
manifold.normal = nFace
```
For every contact point of that manifold (including the first): if `scale < 1`, `distance *= scale`.
Purpose: stop the chassis and wheel-protector colliders snagging on internal triangle edges when sliding
across a mesh, while keeping genuine collisions with walls/steps.
QUIRKs: the lower bound is `1 − cos θ` (≈0.015), not `cos(90° − θ)` as the docs say; the replaced
normal is not flipped when the vehicle is body B. `py`: implement as a contact-modification hook; use the
documented intent (flip to the A→B convention) and keep the `1 − cosθ` bound only if parity matters.

### 4.2 VehicleCollidersSystem (compound collider)

Whenever wheels are added/removed (dirty flag), rebuild the chassis collider as a compound:
child 0 = `BodyCollider` at identity; then, for each wheel with `AddWheelProtectorColliders`, the wheel
cast shape placed at `SuspensionLocalTransform` (= wheel at **full compression**, not steered), and the
child index is stored in `WheelProtectorChildColliderIndex`. Purpose: when the suspension bottoms out or
a wheel is hit from the side, the rigid-body solver handles it as a normal collision of the chassis body.
The protector colliders use the wheel material/filter. Mass properties of the chassis are authored
explicitly in the sample (protectors do not need to change them).

Wheel add/remove also re-derives `AxlePairedWheelIndex` from the paired wheel identity and records a
`WheelAdded/WheelRemoved` event (cleared at the start of each frame).

### 4.3 Visual-only systems (not needed in py core)

- Visual suspension: `VisualLen = lerp(VisualLen, SuspensionLength, saturate(1 − exp(−sharpness·dt)))`.
- Spin interpolation between physics ticks:
  `angle = lerp(RotationAngle − ω·dtPhys, RotationAngle, saturate((now − lastPhysTime)/dtPhys))`,
  spin entity rotation = `RotateX(angle)`.

---------------------------------------------------------------------------------------------------

## 5. Netcode prediction (racing sample)

- Inputs: a per-tick input command (`Vertical`, `Horizontal`, `Break`, `Handbreak`, `EngineStartStop`)
  is mapped to `VehicleControl` at the start of each predicted tick: `Vertical > 0 → throttle =
  Vertical`, else `brake = |Vertical|`; the brake button sets brake 1; steering = Horizontal.
- `VehicleControlSystem` is filtered to local (non-netcode) worlds, so the sample re-schedules the same
  control job inside the predicted simulation group (first, before the predicted fixed-step physics
  group) with the tick dt. The vehicle physics step runs inside predicted physics (after-physics group).
  Predicted ticks are therefore: input → control → rigid-body step → vehicle step, at 60 Hz default.
- Replicated ("ghost") state:
  - Chassis: transform (position, rotation) and velocity (linear, angular) — the default predicted-
    physics ghost fields.
  - `VehicleControlData`: `SteeringPosition`, `TransmissionCurrentGear`,
    `TransmissionCurrentGearRatio`, `EngineAngularVelocity`, `EngineIsRunning`.
  - Each `WheelOnVehicle`: `SteerAngle`, `AngularVelocity`, `RotationAngle`, `SuspensionLength`,
    `FrictionSlip`, `StaticFrictionReferenceIsSet`, `StaticFrictionRefPosition`.
  - Everything else on the wheel is `SendData = false` (topology, torques, hit, impulses, speeds).
  - Sample-only: `Reset {TargetPosition, TargetRotation, Wheels, Transform}`, `VehicleChassis.DownForce`
    (quantised ×10000).
- Exact deterministic resimulation in `py` needs this **complete** per-vehicle snapshot (superset of the
  above):
  - chassis position, rotation, linear velocity, angular velocity;
  - per wheel: `AngularVelocity`, `SuspensionLength` (it persists when the hit normal faces away, and
    seeds visuals), `FrictionSlip` (sets next step's grip clamp), `StaticFrictionReferenceIsSet`,
    `StaticFrictionRefPosition`, `SteerAngle`, `DisableStaticFrictionSingleFrame` (recomputed each tick
    by control, but save it if control can be skipped), `RotationAngle` (visual, cheap to keep);
  - control: `SteeringPosition`, `TransmissionCurrentGear`, `TransmissionCurrentGearRatio`,
    `EngineAngularVelocity`, `EngineIsRunning`, pending `EngineStartStop` request (+enabled);
  - the input stream per tick;
  - any other dynamic bodies the wheels touch (they receive reaction impulses).
  Per-step outputs (`IsGrounded`, hit, impulses, `FrictionSpeed`, `EngineTorque`, aero debug) are
  recomputed and need not be saved. `MotorTorque/BrakeTorque/AngularVelocityLimit` are recomputed by
  control each tick (physics may zero `MotorTorque`).
- Determinism hazards to handle in `py`: transcendental functions (`atan2`, `pow`, `exp`, `sin/cos` for
  steering rotation), parallel scheduling (apply cross-vehicle reaction impulses in a fixed order:
  vehicle id ascending, wheel index ascending), and the order in which vehicles see each other (Unity:
  every vehicle's wheel step reads the world before any vehicle's reaction impulses are applied).
- Sample note: netcode clients may run partial ticks; `py` should only simulate whole fixed ticks and
  interpolate for rendering.

---------------------------------------------------------------------------------------------------

## 6. Physics-world services the vehicle needs

1. **Convex cast, closest hit** — in: shape (convex hull/primitive), start, end, orientation,
   collision filter, body to ignore (the chassis, which includes its own compound children because hit
   identity is per rigid body), and a material-response filter (accept solid colliders only; reject
   triggers / no-response). out: fraction ∈ [0,1] along the segment, world hit position, world
   surface normal (pointing out of the hit surface), hit body id, hit body type (static / kinematic /
   dynamic), leaf/collider key (optional), material. Fraction 0 when starting in overlap.
2. **Point velocity of a body** — `v + ω_world × (p − worldCoM)` for kinematic/dynamic bodies; 0 static.
3. **Chassis rigid-body access** — pose, CoM, invMass, invInertia (+ inertia orientation), linear and
   angular velocity read/write; `applyLinearImpulse`, `applyAngularImpulse (world)`,
   `applyImpulseAtPoint`.
4. **Reaction impulse on other bodies** — `applyImpulseAtPoint(body, J, p)` only for dynamic
   (non-kinematic) bodies, deferred to after all vehicles stepped.
5. **Effective mass along a direction at a point** (zero-travel wheels only).
6. **Gravity vector** of the world and the fixed `dt`.
7. **Compound collider construction** (chassis shape + wheel-protector shapes with per-child material
   and filter) and per-child entity/key mapping.
8. **Contact-modification hook** after narrow phase: per manifold, body ids, contact normal (with a
   defined A/B orientation), per-point distance/position, and for mesh/terrain hits the leaf polygon's
   face normal; ability to rewrite manifold normal and point distances.
9. Optional (sample only): ray cast closest-hit with filter.

---------------------------------------------------------------------------------------------------

## 7. Racing-sample additions around the vehicle

- **No custom gravity**, no boost, no nitro. Default gravity and 60 Hz tick.
- Sample car tuning (CarBase prefabs): chassis mass 1200 kg, explicit CoM (0, −0.5, 0), angular
  damping 0.05, `SubstepCount` 12, `Dimensions` (3, 1.3, 8) → VirtualScale 1; wheels R 0.5, W 0.3,
  mass 30, MaxLength 0.1 m, spring 30 N/mm, damper 6000, ARB 10000, curve max (0.2, 2.4), min
  (0.6, 1.8), circle 0.6; front wheels steer 25° (Ackermann 0.7), motor coef 1, brake 1, handbrake 0;
  rear wheels no steer, motor coef 0.8, brake 0.5, handbrake 1; engine max 10000 RPM, idle 700,
  Average mode, 300 N·m, curve (0,0.5)→(1,1) 12 samples, start on awake and on throttle, automatic
  6-speed default ratios, final 3; aero drag and downforce **0**; contact filtering on.
- `ChasesDownforceSystem` (**disabled** in OnCreate): if a ray from `pos − 5·CoM` to `pos − CoM − up`
  finds nothing (airborne), applies impulse `DownForce · (−up)` at the chassis position every step (not
  scaled by dt).
- Reset/teleport: a `Reset` component with target pose and flags. Teleport sets position/rotation,
  zeroes linear and angular velocity, and clears the flag (the `Wheels` flag is set but never consumed,
  so wheel spin/slip/anchors are **not** reset — `py` should reset wheel state too). Server RPC can
  request a reset; race start / lobby place cars by setting the target pose. A flip checker (in a
  disabled system) rotates the car 180° about its local Z if `|up − worldUp|² > 3.9`; an out-of-bounds
  check (also disabled) resets to the target.
- Input quirk: the brake/handbrake buttons use "pressed this frame", so they are 1 for a single frame
  only.

---------------------------------------------------------------------------------------------------

## 8. Behaviours worth testing (expected outcomes from the formulas)

Notation: `m` chassis mass, `g = 9.81`, `n` substeps, `dt` tick, `k = rate·1000`, `c` damping,
`W_i` static weight on wheel i (`m·g/4` for a symmetric 4-wheeler with CoM centred).

1. **Rest equilibrium (momentum).** Car dropped on flat static ground, no input, settles; after settling,
   per step `Σ_i |SuspensionImpulse_i| ≈ m·g·dt` (exactly cancels the gravity added by the solver) and
   vertical velocity → 0, height constant to < 1e-4 m.
2. **Rest equilibrium (compression).** Within a step the chassis vertical velocity ramps from 0 to `g·dt`;
   the damper sees on average `(n−3)/(2n)·g·dt` of extension speed. Expect
   `Lmax − L_i ≈ (W_i + c·(n−3)/(2n)·g·dt) / k` (±2 %). Default car (1500 kg, k = 50 000, c = 6000,
   n = 12, dt = 1/60): ≈ (3679 + 368)/50 000 ≈ 0.081 m. Symmetric CoM → all four equal; CoM moved
   forward → front compressions larger by the static moment split.
3. **Free fall.** No ground within `Lmax`: `IsGrounded = false`, `SuspensionLength = Lmax`, zero
   impulses, `FrictionSlip = 0`; chassis acceleration = g exactly.
4. **Cast distance floor.** `Lmax = 0` → cast length `0.05·R`, wheel grounded when the shape is within
   that distance.
5. **Upside down.** Hit normal · wheel up ≤ 0 → not grounded, no forces.
6. **Coasting has no rolling resistance.** Grounded, straight, `MotorTorque = BrakeTorque = 0`,
   no aero: horizontal speed constant (Fx clamped to 0 each substep, lateral 0), and free wheel spin
   converges to `vx/R`.
7. **Drive force cap.** Driven wheel with torque `T` on high-grip ground: per-wheel `|Fx| ≤ T/R` and
   `≤ Max.y·load`; car acceleration ≤ `Σ T_i/R / m`.
8. **Locked-wheel braking.** From `v0`, full brake (40 000 N·m ≫ grip): wheels reach ω = 0 within the
   first substep, |κ| = 1 > Min.x, so μ = Min.y; deceleration ≈ `Min.y·g` and stopping distance
   ≈ `v0²/(2·Min.y·g)` (default Min.y = 1 → 20 m/s stops in ≈ 20.4 m), until |vx| < 0.2·VS where
   the slip denominator floor and static friction take over and the car stops completely.
   Lateral grip during lock is scaled by `1 − 0.75³ ≈ 0.578`.
9. **Brake torque cap.** Small brake torque `Tb` (no lock): `|Fx| ≤ Tb/R` per wheel.
10. **Static friction / slope hold.** Parked on a slope of angle θ with `tanθ < Max.y`, no input: after
    the anchor is set, horizontal drift stays bounded (≲ a few mm) and velocity → 0; applying throttle
    (|Tt| > 0.01) releases it.
11. **Lateral force linear region.** Pure side slip at angle α° (< 90·Max.x = 18° default),
    `|vx| ≥ VS`: `|Fy| = Max.y·(α/90)/Max.x·load`, i.e. `1.75·α/18·load` by default, opposing vy.
    Beyond `Min.x·90° = 54°`, `|Fy| = Min.y·load`.
12. **Steady-state cornering.** Constant steer δ, constant speed V with motor torque balancing zero
    drag: converges to a steady yaw rate; total lateral force ≈ `m·V²/R_turn` and never exceeds
    `Max.y·m·g`.
13. **Friction circle.** With |κ| ≥ Max.x and strength s, lateral force multiplier = `1 − s³`.
14. **Speed limiter.** `WheelAngularVelocityLimit = Vlim`: wheel ω never exceeds `Vlim/R`, and chassis
    speed settles at ≈ Vlim.
15. **Rev limiter.** In gear g with ratio r: driven ω ≤ `ωmax/|r|`.
16. **Steering rate.** `SteeringPosition` moves by at most `SteerSpeed·dt` per tick; target at speed v is
    `lerp(low, high, v/ref)·input`.
17. **Ackermann.** Steering right at full lock: right (inner) wheel angle = `δ·(1+A)`, left = δ; at half
    lock the inner wheel factor is `1 + A/2`.
18. **Gearbox.** Starting from N with throttle → D1; upshift when forward speed ≥ `ωup/r_g·R`;
    downshift below `ωdown/r_g·R`; braking from rest → R1; throttle/brake swap in reverse.
19. **Engine.** Neutral with throttle: `ωe` grows at `curve·Tmax·throttle/Ie` and clamps at ωmax;
    in gear `ωe = ω_ref·r`.
20. **Aero.** Drag on a car at speed V: impulse = `0.6125·Cd·(x·y)·V²·dt`; terminal speed where
    `ΣT/R = 0.6125·Cd·x·y·V²` (if grip allows). Downforce adds `0.6125·Cl·x·z·V²` to total
    suspension load.
21. **Reaction on dynamic ground.** Car resting on a free dynamic platform (gravity off for the check):
    platform receives `−Σ(SuspensionImpulse + FrictionImpulse)`; total momentum change of
    car+platform from vehicle forces = 0.
22. **Moving platform.** Car on a kinematic platform moving at constant u: car's relative speed → 0
    (friction and anchor use `hitVel`), car's world velocity → u.
23. **Anti-roll bar.** Paired wheels with compressions differing by Δ, both grounded: extra force on the
    compressed side `0.5·K·Δ` (py: along normal); none if either wheel is airborne.
24. **Substep invariance.** Same scenario at n = 12 vs n = 24: settled compression differs only by the
    damper bias term in test 2; trajectories close.
25. **Determinism.** Identical inputs ⇒ bit-identical state; saving the §5 snapshot at tick N, running to
    M, restoring and re-running reproduces tick M bit-for-bit; two vehicles stepped in shuffled order
    give the same result.
26. **NaN safety.** vx exactly 0 with ω = 0 (car dropped vertically) produces no NaN (py's defined
    sign(0)).
