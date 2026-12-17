# Kinematic character controller — algorithm reference

Source studied: Unity Character Controller package v1.4.5 (`com.unity.charactercontroller`), mainly
`KinematicCharacterUtilities`, `PhysicsUtilities`, `MathUtilities`, `CharacterControlUtilities`, the
support systems (tracked transforms, deferred impulses, interpolation, state save) and the Standard
Characters samples. This document restates the behaviour in our own words and pseudocode, so that
`py` can re-implement it without Unity. Where the source has a quirk or bug, it is flagged
**[quirk]**, with a recommendation for `py`.

Conventions:

- Right-handed, Y up as Unity.Mathematics: `up=(0,1,0)`, `forward=(0,0,1)`, `right=(1,0,0)`;
  `cross(up, forward) = right`.
- `EPS` = `1.1920929e-7` (float epsilon).
- `normalizesafe(v)` returns 0 when `lengthsq(v) <= ~1.17549435e-38` (smallest normal float).
- `projectOnPlane(v, n) = v - n*dot(v, n)` (n is unit).
- `projectOnVector(a, b) = b * dot(a,b)/dot(b,b)`, 0 when `b` is degenerate.
- `LookRotationSafe(fwd, up)` returns identity when `fwd` or `up` is zero or they are parallel.
- A "body" is an entry in the physics world. Dynamic bodies have indices `[0, NumDynamicBodies)`.
  Static bodies come after them. Kinematic bodies are in the dynamic range with inverse mass 0.
- `dt` is the fixed physics step. The samples use `1/60`. The tests use `0.02`.

---

## 1. Data

### 1.1 Constants

| Name | Value | Use |
|---|---|---|
| `CollisionOffset` | 0.01 | Skin width. Casts are lengthened by it and hits are shortened by it. Snapping re-adds it upward. Step probes use it as a horizontal and vertical nudge. |
| `MinVelocityLengthSqForGroundingIgnoreCheck` | 0.0001 | Below this speed², velocity can't prevent grounding. |
| `DotProductSimilarityEpsilon` | 0.001 | General "same direction / facing" tolerance for dots. |
| `DefaultReverseProjectionMaxLengthRatio` | 10 | Clamp for reverse projection in vertical decollision. |
| `GroundedHitDistanceTolerance` | 0.06 | Secondary grounding hits must be within this distance of the closest hit. The squared value 0.0036 is used. |
| `StepGroundingDetectionHorizontalOffset` | 0.01 | Horizontal nudge for step probes. |
| `MinVelocityDotRatioWithGroundingUpForSteppingUpHits` | −0.85 | Step-up is not attempted when moving more steeply downward than this. |
| `MinDotRatioForVerticalDecollision` | 0.1 | Grounded hits whose normal has `dot(up,n)` above this decollide straight up. |
| Default ground probe length (not snapping) | 0.03 | Used by grounding when snapping doesn't apply. |
| Min step forward probe | 0.03 | Minimum forward distance over a step. |
| Temp list capacity | 24 | Initial capacity of temp hit lists (irrelevant for correctness). |

### 1.2 Enums

- `GroundingEvaluationType`: `Default=0, GroundProbing=1, OverlapDecollision=2, InitialOverlaps=3, MovementHit=4, StepUpHit=5`.
  It is passed to `IsGroundedOnHit` so user logic can vary by context.
- `CharacterHitState`: `Enter, Stay, Exit`.

### 1.3 `KinematicCharacterProperties` (configuration, authoring defaults)

| Field | Default | Meaning |
|---|---|---|
| `EvaluateGrounding` | true | Run ground detection at all. |
| `SnapToGround` | true | While grounded, probe the longer `GroundSnappingDistance` and snap down. |
| `GroundSnappingDistance` | 0.5 | Probe length used when snapping. |
| `EnhancedGroundPrecision` | false | Recompute the exact ground distance when the cast reports 0 (see §3.3). |
| `MaxGroundedSlopeDotProduct` | cos(60°) = 0.5 | Grounded if `dot(GroundingUp, n) > this`. Authored as an angle in degrees. |
| `DetectMovementCollisions` | true | Collide-and-slide on/off. Off means `pos += v*dt`. |
| `DecollideFromOverlaps` | true | Run the overlap solver after movement. |
| `ProjectVelocityOnInitialOverlaps` | false | Treat overlaps at the start of movement as velocity-projecting hits. |
| `MaxContinuousCollisionsIterations` | 8 (byte) | Max cast/slide iterations per tick. |
| `MaxOverlapDecollisionIterations` | 2 (byte) | Max decollision iterations per tick. |
| `DiscardMovementWhenExceedMaxIterations` | true | If iterations run out, drop the remaining distance. |
| `KillVelocityWhenExceedMaxIterations` | true | If iterations run out, set velocity to 0. |
| `DetectObstructionsForParentBodyMovement` | false | Cast when carried by a moving parent. |
| `SimulateDynamicBody` | true | Character exchanges impulses with dynamic bodies as a body of `Mass`. |
| `Mass` | 1 | Character mass for impulses. |
| `InterpolatePosition` | true | Render interpolation of position. |
| `InterpolateRotation` | false | Render interpolation of rotation. |

Derived:

- `ShouldIgnoreDynamicBodies() = !SimulateDynamicBody`.
- `SetCollisionDetectionActive(a)` sets `EvaluateGrounding`, `DetectMovementCollisions` and `DecollideFromOverlaps` to `a`, and sets the collider's collision response to Collide (a) or None (!a).

### 1.4 `KinematicCharacterBody` (runtime state)

Persistent across ticks (state that matters for rollback):

| Field | Default | Meaning |
|---|---|---|
| `IsGrounded` | false | Grounded at the end of the last update. |
| `RelativeVelocity` | 0 | Velocity relative to the parent body. World velocity = `RelativeVelocity + ParentVelocity`. |
| `ParentEntity` | null | Current moving platform. |
| `ParentLocalAnchorPoint` | 0 | Contact point on the parent, in the parent's body space. |
| `ParentVelocity` | 0 | Velocity of the parent at the character, computed in ParentMovement / ParentMomentum. |
| `GroundHit` | default | Last ground hit (`BasicHit`). |

Recomputed every tick:

| Field | Meaning |
|---|---|
| `GroundingUp` | Up for slope tests. Default `(0,1,0)`; the samples use the transform's up. |
| `PreviousParentEntity` | Parent at the start of this tick. |
| `RotationFromParent` | Rotation delta that the parent applied this tick. Identity if none. |
| `LastPhysicsUpdateDeltaTime` | dt of the last fixed update. |
| `WasGroundedBeforeCharacterUpdate` | `IsGrounded` at the start of this tick. |

Derived: `HasBecomeGrounded = !Was && IsGrounded`; `HasBecomeUngrounded = Was && !IsGrounded`.

### 1.5 Hit records

- **`BasicHit`**: `Entity, RigidBodyIndex, ColliderKey, Position, Normal, Material`.
- **`KinematicCharacterHit`**: the `BasicHit` fields, plus:
  - `WasCharacterGroundedOnHitEnter`
  - `IsGroundedOnHit`
  - `CharacterVelocityBeforeHit`
  - `CharacterVelocityAfterHit`

  This is the output buffer, refilled each tick, and it drives dynamic-body interaction.
- **`KinematicVelocityProjectionHit`**: `Entity, RigidBodyIndex, ColliderKey, Position, Normal, Material, IsGroundedOnHit`.
  It is the list of planes that constrain velocity this tick. A *virtual* hit (only a normal and grounded flag) has `RigidBodyIndex = -1`.
- **`StatefulKinematicCharacterHit`**: `State, Hit`. Kept across ticks.
- **`KinematicCharacterDeferredImpulse`**: `OnEntity, LinearVelocityChange, AngularVelocityChange, Displacement`.
  Impulses applied after all characters have updated.
- **`StoredKinematicCharacterData`**: `SimulateDynamicBody, Mass, RelativeVelocity, ParentVelocity`.
  A snapshot of each character, taken before any character updates. Characters read *each other* only through this snapshot. This keeps results independent of update order.

Per-character buffers:

- Hits (`KinematicCharacterHit`), cleared every tick.
- Velocity projection hits, cleared every tick.
- Deferred impulses, cleared every tick.
- Stateful hits, persistent.

### 1.6 `BasicStepAndSlopeHandlingParameters` (defaults)

| Field | Default | Meaning |
|---|---|---|
| `StepHandling` | false | Enable step up/down detection. |
| `MaxStepHeight` | 0.5 | Highest step considered. |
| `ExtraStepChecksDistance` | 0.1 | Extra horizontal reach for step probes (catches rounded or narrow edges). |
| `CharacterWidthForStepGroundingCheck` | 1 | Used to account for slope on top of a step. 0 disables the check. |
| `PreventGroundingWhenMovingTowardsNoGrounding` | true | Ungrounds when about to walk off a ledge. |
| `HasMaxDownwardSlopeChangeAngle` | false | Enable the downward slope-change limit. |
| `MaxDownwardSlopeChangeAngle` | 90 (degrees) | Ungrounds when the slope ahead drops by more than this. |
| `ConstrainVelocityToGroundPlane` | true | Grounded: non-ground hits slide along the ground/wall crease instead of lifting off. |

### 1.7 Processor (user callbacks)

The core calls back into a user "processor":

| Callback | Default behaviour |
|---|---|
| `UpdateGroundingUp(ref body)` | `body.GroundingUp = rotate(rotation, up)` (the transform up). |
| `CanCollideWithHit(hit) -> bool` | `IsCollidable(hit.Material)`: response is `Collide` or `CollideRaiseCollisionEvents`. |
| `IsGroundedOnHit(hit, evalType) -> bool` | `Default_IsGroundedOnHit` (§3.4). |
| `OnMovementHit(ref hit, ref remainingDelta, ref remainingDist, origDelta, hitDist)` | `Default_OnMovementHit` (§4.4). |
| `OverrideDynamicHitMasses(ref massA, ref massB, hitA, hitB)` | Does nothing. |
| `ProjectVelocityOnHits(ref v, ref grounded, ref groundHit, hits, origDir)` | `Default_ProjectVelocityOnHits` (§4.3). |

---

## 2. Update order and steps

### 2.1 Frame and tick order

Each fixed tick:

1. **Physics step** for rigid bodies. Character contacts with dynamic bodies are disabled in the solver (§5.5).
2. **TrackedTransform update** for every body that can be a platform: `Previous = Current; Current = transform after the step`.
3. **Character group**, in this order:
   1. `StoreKinematicCharacterBodyProperties` (first): snapshot `StoredKinematicCharacterData` for every character.
   2. `CharacterInterpolationRememberTransform` (first): store the interpolation "from" pose (§7.1).
   3. Each character's physics update (§2.2). Characters may run in parallel. They read other characters only through the stored snapshot. Writes to other bodies only go through deferred impulses.
   4. `DeferredImpulses` (last): apply all characters' deferred impulses (§5.4).

Per render frame (variable rate):

- Variable-rate character update. For example, the third-person sample rotates toward the move direction and the first-person sample applies look input. It also folds in parent rotation (§6.5).
- Interpolation of render transforms (§7.1).

**Collision world timing.** By default Unity's character queries run against a collision world that was built before the physics step. Bodies' query poses lag by one step unless the world is re-synchronized. For `py`, run character queries against **post-integration** poses of all bodies (the same poses the TrackedTransform `Current` holds). Document this as the policy.

### 2.2 Fixed update steps (Standard Character order)

```
UpdateCharacter(character, dt, ctx):
  Update_Initialize(dt)
  Update_ParentMovement(constrainRotationToGroundingUp = body.WasGroundedBeforeCharacterUpdate)
  Update_Grounding()
  HandleVelocityControl()                                   // user/game code, §8
  Update_PreventGroundingFromFutureSlopeChange(stepParams,  // §3.6
        verticalOffset=0.05, downDetectionDepth=0.05, secondaryNoGroundingCheckDistance=0.25)
  Update_GroundPushing(gravity, forceMultiplier=1)          // §5.2
  Update_MovementAndDecollisions()                          // §4
  Update_MovingPlatformDetection()                          // §6.3
  Update_ParentMomentum()                                   // §6.4
  Update_ProcessStatefulCharacterHits()                     // §4.9
```

### 2.3 `Update_Initialize(dt)`

```
clear(hits); clear(velocityProjectionHits); clear(deferredImpulses)   // stateful hits are kept
body.WasGroundedBeforeCharacterUpdate = body.IsGrounded
body.PreviousParentEntity = body.ParentEntity
body.RotationFromParent = identity
body.IsGrounded = false
body.GroundHit = default
body.LastPhysicsUpdateDeltaTime = dt
processor.UpdateGroundingUp(ref body)
```

### 2.4 `Update_MovementAndDecollisions()`

```
originalVelocityDirection = normalizesafe(body.RelativeVelocity)
confirmedNoOverlaps = MoveWithCollisions(...)              // §4.1
if props.DecollideFromOverlaps and !confirmedNoOverlaps:
    SolveOverlaps(originalVelocityDirection)               // §4.6
if hits not empty:
    ProcessCharacterHitDynamics(originalVelocityDirection) // §5.1
```

`originalVelocityDirection` is the direction *before* the movement step.

---

## 3. Grounding

### 3.1 `Update_Grounding()`

```
if !props.EvaluateGrounding: return
probeLen = (props.SnapToGround and body.WasGroundedBeforeCharacterUpdate)
           ? props.GroundSnappingDistance : 0.03
(isGrounded, groundHit, distanceToGround) = GroundDetection(probeLen)   // §3.2

if isGrounded and props.SnapToGround:
    position -= body.GroundingUp * distanceToGround
    position += body.GroundingUp * CollisionOffset        // keep the skin gap

if isGrounded:
    velocityProjectionHits.add(ProjectionHit(groundHit, grounded=true))
    tmpGrounded = body.WasGroundedBeforeCharacterUpdate
    tmpGroundHit = groundHit
    before = body.RelativeVelocity
    processor.ProjectVelocityOnHits(ref body.RelativeVelocity, ref tmpGrounded, ref tmpGroundHit,
                                    velocityProjectionHits, normalizesafe(before))
    hit = CharacterHit(groundHit, wasGroundedOnEnter=body.WasGroundedBeforeCharacterUpdate,
                       groundedOnHit=true, velBefore=before, velAfter=body.RelativeVelocity)
    hits.add(hit)

body.IsGrounded = isGrounded
body.GroundHit = tmpGroundHit if isGrounded else groundHit   // the projection callback may rewrite it
```

The ground probe is a separate query from movement. It snaps the character down by the probe distance minus the skin.

### 3.2 `GroundDetection(probeLen)`

```
castDir = -body.GroundingUp
allHits = ColliderCastAll(collider, start=pos, end=pos + castDir*probeLen, rot)
(found, closest) = FilterColliderCastHitsForGroundProbing(allHits, castDir, ignoreDynamic=props.ShouldIgnoreDynamicBodies())
if !found: return (false, default, 0)

distance = probeLen * closest.Fraction
if props.EnhancedGroundPrecision and closest.Fraction <= 0:
    distance = RefineGroundDistance(closest)    // §3.3

grounded = processor.IsGroundedOnHit(BasicHit(closest), GroundProbing)
groundHit = BasicHit(closest)

if !grounded and allHits.count > 1:
    stableSortBy(allHits, Fraction)             // see determinism note
    for h in allHits:
        if h.RigidBodyIndex == closest.RigidBodyIndex and h.ColliderKey == closest.ColliderKey: continue
        hd = probeLen * h.Fraction
        if (hd - distance)^2 > 0.0036: break   // beyond GroundedHitDistanceTolerance
        if processor.IsGroundedOnHit(BasicHit(h), GroundProbing):
            grounded = true; groundHit = BasicHit(h); distance = hd   // the snap uses this hit
            break
return (grounded, groundHit, distance)
```

`FilterColliderCastHitsForGroundProbing` removes each rejected hit by swapping it with the last hit, and returns the hit with the smallest fraction. A hit is kept if all of these hold:

- its entity is not the character itself;
- `dot(hit.SurfaceNormal, castDir) < -0.001` (it faces against the cast);
- it passes the dynamic filter: if `ignoreDynamic` is set and the body is dynamic, drop it;
- `processor.CanCollideWithHit(hit)` is true.

The closest hit is the one with the smallest fraction among the kept hits.

The source sorts with an unstable sort, and the order of the remaining hits after swap-removal depends on query order. For `py`, use a stable sort with tie-breakers `(Fraction, RigidBodyIndex, ColliderKey)`.

### 3.3 `EnhancedGroundPrecision` refinement

This applies when the cast starts in contact (fraction 0). The cast can't tell the distance, so a distance query is run against the hit's leaf collider:

```
d = DistanceQuery(characterCollider at pose, against the leaf collider (hit body + key))  // signed
n = that query's normal
if dot(-n, -GroundingUp) > 0:          // ground is below
    angle = AngleRadians(-n, -GroundingUp)
    d = d / sin(PI/2 - angle)          // convert the normal distance to a vertical distance
d = clamp(d, 0, CollisionOffset)
```

### 3.4 `Default_IsGroundedOnHit(hit, evalType, stepParams?)`

```
if ShouldPreventGroundingBasedOnVelocity(hit): return false
groundedOnSlope = dot(GroundingUp, hit.Normal) > props.MaxGroundedSlopeDotProduct
if groundedOnSlope: return true
if stepParams.StepHandling and stepParams.MaxStepHeight > 0
   and dot(GroundingUp, hit.Normal) > 0.001          // the hit is not a ceiling or pure wall
   and evalType in {GroundProbing, StepUpHit}
   and !IsBodyDynamic(hit.RigidBodyIndex):
    return IsGroundedOnSteps(hit, stepParams)        // §3.5
return false
```

The samples call this with their step parameters. Without them, the step branch is skipped.

`ShouldPreventGroundingBasedOnVelocity(hit)`:

```
v = body.RelativeVelocity
if body.WasGroundedBeforeCharacterUpdate: return false
if dot(v, hit.Normal) <= 0.001 or lengthsq(v) <= 0.0001: return false
// The character moves away from the surface.
if DoesBodyHavePhysicsVelocityAndMass(hit.RigidBodyIndex):   // index < NumDynamicBodies
    groundPointVel = bodyVelocityAtPoint(hit.RigidBodyIndex, hit.Position)
    return dot(v, hit.Normal) > dot(groundPointVel, hit.Normal)  // separating faster than the surface
return true
```

This stops a jumping character from being re-grounded on the first tick of the jump.

### 3.5 `IsGroundedOnSteps(hit, stepParams)`

The hit is not groundable as a slope, for example the edge of a step that the capsule touches at a rounded edge. Rays test whether there is groundable floor behind the edge (lower) and in front of it (higher), within `MaxStepHeight`.

```
up = GroundingUp; maxH = MaxStepHeight; extra = ExtraStepChecksDistance
backDir = normalizesafe(projectOnPlane(hit.Normal, up))     // horizontal, away from the step face, toward the "lower" side
off = 0.01                                                  // StepGroundingDetectionHorizontalOffset

// Back (lower) side
backGrounded = false; backDist = 0
r = Raycast(from = hit.Position + backDir*off, dir = -up, len = maxH)
if r.hit and r.distance > 0:
    backDist = r.distance; backGrounded = IsGroundedOnSlopeNormal(r.normal)
elif extra > off:
    r = Raycast(from = hit.Position + backDir*extra, dir = -up, len = maxH)
    if r.hit and r.distance > 0:
        backDist = r.distance; backGrounded = IsGroundedOnSlopeNormal(r.normal)

forwardGrounded = false
if backGrounded:
    forwardHeight = maxH - backDist
    fStart = hit.Position + up*forwardHeight
    r = Raycast(from = fStart, dir = -backDir, len = off)              // anything in front at that height?
    if r.hit and r.distance > 0:
        forwardGrounded = IsGroundedOnSlopeNormal(r.normal)
    if !forwardGrounded:
        r = Raycast(from = fStart - backDir*off, dir = -up, len = forwardHeight)  // down on the upper side
        if r.hit: forwardGrounded = IsGroundedOnSlopeNormal(r.normal)
    if !forwardGrounded and extra > off:
        r = Raycast(from = fStart, dir = -backDir, len = extra)
        if r.hit and r.distance > 0: forwardGrounded = IsGroundedOnSlopeNormal(r.normal)
        if !forwardGrounded:
            r = Raycast(from = fStart - backDir*extra, dir = -up, len = forwardHeight)
            if r.hit: forwardGrounded = IsGroundedOnSlopeNormal(r.normal)

return backGrounded and forwardGrounded
```

`IsGroundedOnSlopeNormal(n) = dot(up, n) > MaxGroundedSlopeDotProduct`.

All step rays use the character collider's filter. They ignore the character itself, and use `CanCollideWithHit`.

### 3.6 `Update_PreventGroundingFromFutureSlopeChange(stepParams, verticalOffset=0.05, downDepth=0.05, secondaryDist=0.25)`

```
if !body.IsGrounded: return
if !(stepParams.PreventGroundingWhenMovingTowardsNoGrounding or stepParams.HasMaxDownwardSlopeChangeAngle): return
(towardNoGrounding, foundSlope, slopeAngleRad) = DetectFutureSlopeChange(...)
if (stepParams.PreventGroundingWhenMovingTowardsNoGrounding and towardNoGrounding)
   or (stepParams.HasMaxDownwardSlopeChangeAngle and foundSlope
       and degrees(slopeAngleRad) < -stepParams.MaxDownwardSlopeChangeAngle):
    body.IsGrounded = false
```

`DetectFutureSlopeChange`:

```
towardNoGrounding = false; found = false; angle = 0
if !IsGroundedOnSlopeNormal(body.GroundHit.Normal): return     // only for slope-grounded
up = GroundingUp
depth = stepParams.StepHandling ? max(stepParams.MaxStepHeight, downDepth) + verticalOffset
                                : downDepth + verticalOffset
moveVec = body.RelativeVelocity * dt
rayLen = length(moveVec)
if rayLen <= EPS: return
velDir = normalizesafe(moveVec)
start = body.GroundHit.Position + up*verticalOffset

r = Raycast(start, velDir, rayLen)                                    // obstacle ahead?
if r.hit:
    found = true; angle = CalculateAngleOfHitWithGroundUp(groundN, r.normal, velDir, up)
else:
    end = start + velDir*rayLen
    r = Raycast(end, -up, depth)
    if r.hit:
        found = true; angle = CalculateAngleOfHitWithGroundUp(...)
        if !IsGroundedOnSlopeNormal(r.normal): towardNoGrounding = true
    else:
        towardNoGrounding = true

    if towardNoGrounding:
        s2 = end + velDir*secondaryDist
        r = Raycast(s2, -up, depth)
        if r.hit:
            if !found: found = true; angle = CalculateAngleOfHitWithGroundUp(...)
            if IsGroundedOnSlopeNormal(r.normal): towardNoGrounding = false
        else:
            backStart = s2 - up*depth
            r = Raycast(backStart, -velDir, rayLen + secondaryDist)  // the far wall of a drop going down
            if r.hit:
                found = true; angle = CalculateAngleOfHitWithGroundUp(...)
                if IsGroundedOnSlopeNormal(r.normal): towardNoGrounding = false
return (towardNoGrounding, found, angle)
```

`CalculateAngleOfHitWithGroundUp(groundN, hitN, velDir, up)` gives a signed slope change along the motion:

```
right = normalizesafe(cross(velDir, -up))
g = normalizesafe(projectOnPlane(groundN, right))
h = normalizesafe(projectOnPlane(hitN, right))
a = AngleRadians(g, h)
if dot(g, velDir) < dot(h, velDir): a = -a          // the surface tilts away = downward change
return a
```

---

## 4. Collide-and-slide

### 4.1 `MoveWithCollisions(origDir) -> confirmedNoOverlaps`

`origDir` is `normalizesafe(RelativeVelocity)` taken in §2.4, before the grounding projection below.

```
confirmedNoOverlaps = false
if !props.DetectMovementCollisions:
    position += body.RelativeVelocity * dt
    return false

if body.IsGrounded:
    ProjectVelocityOnGrounding(ref body.RelativeVelocity, body.GroundHit.Normal, GroundingUp)  // §4.2

remainingDist = length(body.RelativeVelocity) * dt
dir = normalizesafe(body.RelativeVelocity)

if props.ProjectVelocityOnInitialOverlaps:
    overlaps = DistanceQueryAll(collider at pos, maxDistance = 0)
    for o in filterForInitialOverlaps(overlaps):      // not self, CanCollide, dynamic filter
        if dot(o.SurfaceNormal, body.RelativeVelocity) < 0.001:    // velocity goes into it
            grounded = props.EvaluateGrounding and processor.IsGroundedOnHit(o, InitialOverlaps)
            ph = ProjectionHit(o, grounded); velocityProjectionHits.add(ph)
            ch = CharacterHit(o, wasGroundedOnEnter = body.IsGrounded, grounded, before = body.RelativeVelocity)
            processor.OnMovementHit(ref ch, ref dir, ref remainingDist, origDir, hitDist = 0)
            ch.AfterVel = body.RelativeVelocity; hits.add(ch)
            // [quirk] Default_OnMovementHit also adds a projection hit, so this plane
            // appears twice in the projection list. Harmless (same-plane skip), but py may dedupe.

iterations = 0
while iterations < props.MaxContinuousCollisionsIterations and remainingDist > 0:
    castLen = remainingDist + CollisionOffset
    all = ColliderCastAll(collider, pos, pos + dir*castLen, rot)
    (found, closest, foundAnyOverlaps) = FilterColliderCastHitsForMove(all, dir, ignoredEntity = null)
    confirmedNoOverlaps = !foundAnyOverlaps
    if found:
        hitDist = max(0, castLen*closest.Fraction - CollisionOffset)
        grounded = props.EvaluateGrounding and processor.IsGroundedOnHit(closest, MovementHit)
        ch = CharacterHit(closest, wasGroundedOnEnter = body.IsGrounded, grounded,
                          before = body.RelativeVelocity)
        processor.OnMovementHit(ref ch, ref dir, ref remainingDist, origDir, hitDist)   // §4.4
        ch.AfterVel = body.RelativeVelocity
        hits.add(ch)
    else:
        position += dir * remainingDist
        remainingDist = 0
    iterations++

if remainingDist > 0:          // ran out of iterations
    if props.KillVelocityWhenExceedMaxIterations: body.RelativeVelocity = 0
    if !props.DiscardMovementWhenExceedMaxIterations: position += dir * remainingDist
return confirmedNoOverlaps
```

`dir` and `remainingDist` describe the motion still to do this tick. `OnMovementHit` updates them.

**`FilterColliderCastHitsForMove(hits, castDir, ignoredEntity)`.** No hits are removed. The source iterates in reverse order. For each hit:

- skip it if its entity is `ignoredEntity` or the character itself;
- skip it unless `CanCollideWithHit`;
- set `foundAnyOverlaps = true` if `Fraction <= 0`, or if the character is kinematic for impulses (`!SimulateDynamicBody`) and the body is dynamic. The second case keeps the solver running, so kinematic characters push dynamics by displacement;
- skip it if `ignoreDynamic` is set and the body is dynamic;
- skip it unless `dot(SurfaceNormal, castDir) < -0.001`.

Among the remaining hits, choose the one with the smallest `Fraction`. On an exact tie, prefer the one with the smaller `dot(normal, castDir)`, which faces the motion more directly. For `py`, add final tie-breakers `(RigidBodyIndex, ColliderKey)`.

### 4.2 `ProjectVelocityOnGrounding(ref v, groundN, up)`

This re-aims the velocity along the ground plane. It keeps the "horizontal intent" and scales the speed so that walking up or down slopes keeps consistent ground speed.

```
if lengthsq(v) <= 0: return
len = length(v); dir = v/len
reoriented = normalizesafe(ReorientVectorOnPlaneAlongDirection(v, groundN, up))
dotOrig = dot(dir, up); dotReor = dot(reoriented, up)
if dotOrig < dotReor: ratio = abs(dotOrig + 1) / abs(dotReor + 1)
else:                 ratio = abs(dotOrig - 1) / abs(dotReor - 1)
v = reoriented * len * ratio
```

Guard for `py`: if a denominator is below `EPS`, use `ratio = 1`. This happens when `reoriented` is exactly ±up.

`ReorientVectorOnPlaneAlongDirection(v, n, along)`:

```
len = length(v); if len <= EPS: return 0
return normalizesafe(cross(n, cross(v, along))) * len
```

### 4.3 `Default_ProjectVelocityOnHits(ref v, ref grounded, ref groundHit, hits, origDir)`

`hits` is the velocity projection list. It holds every plane met this tick, with the newest last.

```
if lengthsq(v) <= 0 or lengthsq(origDir) <= 0: return
up = GroundingUp
first = hits[last]
vdir = normalizesafe(v)
if dot(vdir, first.Normal) >= 0: return            // not moving into the newest plane (must be < 0)

// --- Single-plane projection ---
if grounded:
    if first.IsGroundedOnHit:
        v = ReorientVectorOnPlaneAlongDirection(v, first.Normal, up)
    else if stepParams.ConstrainVelocityToGroundPlane:
        crease = normalizesafe(cross(groundHit.Normal, first.Normal))
        v = projectOnVector(v, crease)
    else:
        v = projectOnPlane(v, first.Normal)
else:
    if first.IsGroundedOnHit:
        v = projectOnPlane(v, up)
        v = ReorientVectorOnPlaneAlongDirection(v, first.Normal, up)
    else:
        v = projectOnPlane(v, first.Normal)

if (first.IsGroundedOnHit or !stepParams.ConstrainVelocityToGroundPlane)
   and first.RigidBodyIndex >= 0 and dot(up, first.Normal) > 0.001:
    grounded = first.IsGroundedOnHit; groundHit = BasicHit(first)
```

The non-grounded, non-constrain case with an upward-facing wall can set `grounded = false`.

The rest of the function handles two and three planes. It is pseudocode for the constraint search:

```
// Virtual plane: the original velocity direction, so the velocity never reverses past it.
virt.Normal = grounded ? normalizesafe(projectOnPlane(origDir, up)) : origDir
virt.IsGroundedOnHit = false
virt.RigidBodyIndex = 0      // [quirk] a default struct, not -1. Harmless because only the normal is read below.
secondCandidates = [virt] + hits[0 .. last-1]

for second in secondCandidates:
    if lengthsq(v) <= EPS: break
    if dot(first.Normal, second.Normal) > 0.999: continue          // same plane
    vdir = normalizesafe(v)
    if dot(vdir, second.Normal) > -0.001: continue                 // not moving into it

    v = projectOnPlane(v, second.Normal)
    vdir = normalizesafe(v)
    if dot(vdir, first.Normal) > -0.001: continue                  // sliding on second clears first

    // Stuck in the crease of first and second.
    if grounded and !first.IsGroundedOnHit and !second.IsGroundedOnHit:
        v = 0; break                                               // grounded in a two-wall corner
    crease = normalizesafe(cross(first.Normal, second.Normal))
    if second.IsGroundedOnHit:
        v = ReorientVectorOnPlaneAlongDirection(v, second.Normal, up)
    v = projectOnVector(v, crease)

    // A third plane blocks the crease: stop.
    vdir = normalizesafe(v)
    for third in secondCandidates:
        if third same plane as first or second: continue           // see quirk
        if dot(vdir, third.Normal) < -0.001:
            v = 0; break
```

**[quirk] Third-plane skip.** The source skips a third plane only if it equals the first **and** the second, a `&&` that can never hold. In practice the dot test still filters most cases, because `vdir` lies on the crease and is perpendicular to both normals. For `py`, implement the intended "skip if same plane as first OR second" using `dot > 0.999`. Add a regression test with two hits on the same plane.

### 4.4 `Default_OnMovementHit(ref hit, ref dir, ref remainingDist, origDir, hitDist, stepParams)`

```
steppedUp = false
if stepParams.StepHandling and !hit.IsGroundedOnHit
   and dot(normalizesafe(body.RelativeVelocity), GroundingUp) > -0.85:
    steppedUp = CheckForSteppingUpHit(ref hit, ref dir, ref remainingDist, hitDist, stepParams)  // §4.5

velocityProjectionHits.add(ProjectionHit(hit))

if !steppedUp:
    position += dir * hitDist
    remainingDist -= hitDist
    before = body.RelativeVelocity
    tmpG = body.IsGrounded; tmpGH = body.GroundHit
    processor.ProjectVelocityOnHits(ref body.RelativeVelocity, ref tmpG, ref tmpGH,
                                    velocityProjectionHits, origDir)
    body.IsGrounded = tmpG; body.GroundHit = tmpGH
    // Remaining distance scales with the speed lost to the projection.
    remainingDist *= length(body.RelativeVelocity) / length(before)
    dir = normalizesafe(body.RelativeVelocity)
```

Guard for `py`: if `length(before) <= EPS`, set `remainingDist = 0`. The source divides without a guard.

### 4.5 `CheckForSteppingUpHit(ref hit, ref dir, ref remainingDist, hitDist, stepParams) -> bool`

```
if !(props.EvaluateGrounding and stepParams.StepHandling and !hit.IsGroundedOnHit
     and stepParams.MaxStepHeight > 0 and !IsBodyDynamic(hit.RigidBodyIndex)):
    return false
up = GroundingUp; maxH = stepParams.MaxStepHeight

// 1. Up
u = ColliderCastClosest(dir = up, len = maxH, from = pos, filterObstructingOnly)
upDist = u.hit ? max(0, u.distance - CollisionOffset) : maxH
if upDist <= 0: return false
startF = pos + up*upDist

// 2. Forward
distOverStep = length(projectOnVector(dir*(remainingDist - hitDist), hit.Normal))
endF = startF + dir*(remainingDist + CollisionOffset)
if distOverStep < 0.03: endF += -hit.Normal * (0.03 - distOverStep)     // ensure we get onto the step
fwdVec = endF - startF; fwdLen = length(fwdVec); fwdDir = normalizesafe(fwdVec)
f = ColliderCastClosest(fwdDir, fwdLen, from = startF, filterObstructingOnly)
fwdDist = f.hit ? max(0, f.distance - CollisionOffset) : fwdLen
if fwdDist <= 0: return false
startD = startF + fwdDir*fwdDist

// 3. Down
d = ColliderCastClosest(dir = -up, len = upDist, from = startD, filterAll)
if !(d.hit and d.distance > 0): return false
stepHit = d
if !processor.IsGroundedOnHit(stepHit, StepUpHit): return false
hitHeight = upDist - d.distance
stepped = max(0, hitHeight + CollisionOffset)

// 4. Slope on top of the step
if stepParams.CharacterWidthForStepGroundingCheck > 0:
    slopeDir = -normalizesafe(cross(cross(up, stepHit.Normal), stepHit.Normal))
    r = Raycast(stepHit.Position + up*0.01 + slopeDir*0.01, -up, maxH)
    if r.hit:
        stepped += tan(AngleRadians(up, r.normal)) * stepParams.CharacterWidthForStepGroundingCheck * 0.5

if stepped >= maxH: return false

// Commit
position += up*hitHeight + fwdDir*fwdDist
body.IsGrounded = true
body.GroundHit = BasicHit(stepHit)
body.RelativeVelocity = projectOnPlane(body.RelativeVelocity, up)
dir = normalizesafe(body.RelativeVelocity)
remainingDist -= fwdDist
// The recorded hit becomes the step top:
hit = CharacterHit(stepHit, wasGroundedOnEnter = body.IsGrounded /* now true */, groundedOnHit = true,
                   before = velocity before the projection above, after = body.RelativeVelocity)
return true
```

"Obstructing only" filtering means `FilterColliderCastHitsForMove` against the given direction, which requires `dot(n, dir) < -0.001`. The down cast uses the same filter. A step is "stepped" only if the step height plus the slope allowance stays below `MaxStepHeight`.

Stepping *down* has no special code. It falls out of ground snapping with `GroundSnappingDistance >= step height`, plus the step-grounding check in §3.5.

### 4.6 `SolveOverlaps(origVelDir)`

This pushes the character out of penetrations left by moving bodies, rounding or parent motion.

```
processedDynamicBodies.clear()
for it in 0 .. props.MaxOverlapDecollisionIterations-1:
    all = DistanceQueryAll(collider at pos, maxDistance = 0)
    f = FilterDistanceHitsForSolveOverlaps(all)
        // Over valid hits (not self, CanCollide; dynamic bodies excluded if ignoreDynamic):
        //   f.mostPen        = the most negative Distance overall
        //   f.mostPenDyn     = the most negative among dynamic bodies
        //   f.mostPenNonDyn  = the most negative among non-dynamic bodies
        //   f.dynamicHits    = all valid dynamic hits (the list keeps only these)
    if props.SimulateDynamicBody:
        decolHit = none; decolGrounded = false
        if f.mostPenNonDyn.valid and f.mostPenNonDyn.Distance < 0:
            decolHit = f.mostPenNonDyn
            decolGrounded = props.EvaluateGrounding and processor.IsGroundedOnHit(decolHit, OverlapDecollision)
        for h in f.dynamicHits:
            g = props.EvaluateGrounding and processor.IsGroundedOnHit(h, OverlapDecollision)
            if h.RigidBodyIndex == f.mostPen.RigidBodyIndex and h.ColliderKey == f.mostPen.ColliderKey:
                decolHit = h; decolGrounded = g             // the dynamic hit wins if it is the most penetrating
        if decolHit == none: break
        DecollideFromHit(decolHit, -decolHit.Distance, origVelDir, decolGrounded, addToHits = true,
                         projectVelocity = true, isDynamic = IsBodyDynamic(decolHit))
    else:   // kinematic for impulses: push dynamics by displacement, decollide only from non-dynamics
        lastIteration = !(f.mostPenNonDyn.valid and f.mostPenNonDyn.Distance < 0)
                        or it == props.MaxOverlapDecollisionIterations-1
        if lastIteration:
            for h in f.dynamicHits:
                hits.add(CharacterHit(h, grounded = false, before = after = RelativeVelocity))
                if h.RigidBodyIndex not in processedDynamicBodies:
                    processedDynamicBodies.add(h.RigidBodyIndex)
                    deferredImpulses.add({OnEntity = h.Entity, Displacement = h.SurfaceNormal * h.Distance})
                    // The normal points toward the character and the distance is negative, so the body is pushed away.
        if f.mostPenNonDyn.valid and f.mostPenNonDyn.Distance < 0:
            g = props.EvaluateGrounding and processor.IsGroundedOnHit(f.mostPenNonDyn, OverlapDecollision)
            DecollideFromHit(f.mostPenNonDyn, -f.mostPenNonDyn.Distance, origVelDir, g, true, true, false)
        else: break
```

Note for `py`: each distance query returns a hit per overlapping leaf. "Most penetrating" means the smallest signed `Distance`. Break ties by `(RigidBodyIndex, ColliderKey)`.

### 4.7 `DecollideFromHit(hit, decolDist, origVelDir, hitGrounded, addToHits, projectVelocity, hitIsDynamic)`

```
up = GroundingUp; n = hit.SurfaceNormal
dirDecol = n; vecDecol = n * decolDist
if hitGrounded and dot(up, n) > 0.1:
    dirDecol = up
    vecDecol = ReverseProjectOnVector(n*decolDist, up, 10*decolDist)    // vertical push, same normal clearance
else if body.IsGrounded and !hitIsDynamic:
    dirDecol = normalizesafe(projectOnPlane(n, body.GroundHit.Normal))  // stay on the ground plane
    vecDecol = ReverseProjectOnVector(n*decolDist, dirDecol, 10*decolDist)

if props.SimulateDynamicBody and hitIsDynamic:
    // Don't push the character into a third body. Cast first.
    c = ColliderCastClosest(dirDecol, length(vecDecol)... = decolDist, filterObstructing, ignoreDynamic = true)
    if c.hit and c.Entity != hit.Entity:
        position += dirDecol * c.distance
        if hit.RigidBodyIndex not in processedDynamicBodies:
            processedDynamicBodies.add(hit.RigidBodyIndex)
            deferredImpulses.add({OnEntity = hit.Entity, Displacement = -n * (decolDist - c.distance)})
    else:
        position += vecDecol
else:
    position += vecDecol

if addToHits or projectVelocity:
    velocityProjectionHits.add(ProjectionHit(hit, hitGrounded))
    before = body.RelativeVelocity
    if projectVelocity and dot(body.RelativeVelocity, n) < 0:
        tmpG = body.IsGrounded; tmpGH = body.GroundHit
        processor.ProjectVelocityOnHits(ref body.RelativeVelocity, ref tmpG, ref tmpGH,
                                        velocityProjectionHits, origVelDir)
        body.IsGrounded = tmpG; body.GroundHit = tmpGH
    if addToHits:
        hits.add(CharacterHit(hit, wasGroundedOnEnter = body.IsGrounded, hitGrounded, before,
                              after = body.RelativeVelocity))
```

`ReverseProjectOnVector(p, dir, maxLen)`: find the length along `dir` whose projection onto `p`'s direction has length `|p|`.

```
ratio = dot(normalizesafe(p), dir)
if ratio == 0: return p           // perpendicular: no reverse projection possible
return dir * clamp(length(p)/ratio, 0, maxLen)
```

The source compares exactly with 0. For `py`, use `abs(ratio) <= EPS`.

### 4.8 Hit construction

`CharacterHit(src, wasGroundedOnEnter, grounded, before, after)` copies:

- `Entity, RigidBodyIndex, ColliderKey`;
- `Position` = the contact point;
- `Normal` = the surface normal;
- `Material`;
- the flags and velocities.

`ProjectionHit(src, grounded)` copies the same base fields and `IsGroundedOnHit`.

### 4.9 `Update_ProcessStatefulCharacterHits()`

```
oldCount = stateful.count
// 1. New hits, one per entity
for h in hits, first occurrence of each Entity only:
    prev = stateful[0..oldCount) entry with the same Entity
    state = prev == none ? Enter : (prev.State == Exit ? Enter : Stay)
    stateful.add({state, h})
// 2. Exits
for p in stateful[0..oldCount):
    if p.State != Exit and no new entry has p.Hit.Entity:
        stateful.add({Exit, p.Hit})
// 3. Remove the old block
stateful.removeRange(0, oldCount)
```

The result is that old Enter or Stay becomes Stay, an entity no longer touching becomes Exit for one tick, and then the entry disappears.

---

## 5. Character vs dynamic bodies

### 5.1 `ProcessCharacterHitDynamics(origVelDir)`

This runs after movement and decollision, over `hits`.

```
processed = {}
for hit in hits:
    if hit.RigidBodyIndex < 0: continue
    if hit.Entity == body.ParentEntity: continue
    if !DoesBodyHavePhysicsVelocityAndMass(hit.RigidBodyIndex): continue   // index < NumDynamicBodies
    if hit.RigidBodyIndex in processed: continue
    processed.add(hit.RigidBodyIndex)

    // --- Self ---
    selfVel = body.RelativeVelocity + body.ParentVelocity
    selfMass = CharacterPhysicsMass(props)       // invMass = SimulateDynamicBody ? 1/Mass : 0; invInertia = 0; identity frames
    selfTransform = (position, rotation)

    // --- Other ---
    otherTransform = WorldFromBody(hit.RigidBodyIndex)
    otherIsCharacter = StoredCharacterData exists for hit.Entity
    if otherIsCharacter:
        sd = stored[hit.Entity]
        otherIsDynamic = sd.SimulateDynamicBody
        otherVel = (linear = sd.RelativeVelocity + sd.ParentVelocity, angular = 0)
        otherMass = CharacterPhysicsMass(sd)
    else:
        (_, otherVel, otherMass) = GetBodyComponents(hit.RigidBodyIndex)
        otherIsDynamic = otherMass.invMass > 0

    // --- Effective normal ---
    n = hit.Normal
    if hit.WasCharacterGroundedOnHitEnter and !hit.IsGroundedOnHit:
        n = normalizesafe(projectOnPlane(n, GroundingUp))    // horizontal push only
    else if hit.IsGroundedOnHit:
        n = GroundingUp
    if otherIsDynamic and !hit.IsGroundedOnHit:
        n = hit.Normal                                       // dynamic bodies get the raw normal

    // --- Mass handling ---
    if props.SimulateDynamicBody and otherIsDynamic and !otherIsCharacter
       and selfMass.invMass > 0 and otherMass.invMass > 0:
        processor.OverrideDynamicHitMasses(ref selfMass, ref otherMass, BasicHit(hit))
    if !props.SimulateDynamicBody and !otherIsDynamic:
        // Kinematic character vs a kinematic body or kinematic character: act as unit mass.
        selfMass.invMass = 1
        if otherIsCharacter and dot(otherVel.linear, n) > 0:
            otherVel.linear = projectOnPlane(otherVel.linear, n)   // ignore its approach (prevents bumping)
    // (A kinematic character never pushes a simulate-dynamic one: its invMass is 0. This is a documented limitation.)

    // --- Restore the speed lost to this hit, then solve ---
    lost = projectOnVector(hit.CharacterVelocityBeforeHit - hit.CharacterVelocityAfterHit, n)
    selfVel.linear += lost
    (impulseOnSelf, impulseOnOther) = SolveCollisionImpulses(selfVel, otherVel, selfMass, otherMass,
                                         selfTransform, otherTransform, hit.Position,
                                         normalBtoA = n)       // n points from the other body to the character
    prev = selfVel.linear
    selfVel.linear += selfMass.invMass * impulseOnSelf         // linear only
    body.RelativeVelocity += lost + (selfVel.linear - prev)

    if hit.IsGroundedOnHit and dot(body.RelativeVelocity, hit.Normal) < -0.001:
        body.RelativeVelocity = projectOnPlane(body.RelativeVelocity, GroundingUp)
        body.RelativeVelocity = ReorientVectorOnPlaneAlongDirection(body.RelativeVelocity, hit.Normal, GroundingUp)

    // --- Effect on the other ---
    // If another character moves toward us (dot(otherVel.linear, n) > 0.001, using the possibly-projected
    // velocity), it solves this collision in its own update, so nothing is applied to it here.
    otherMovingTowardUs = otherIsCharacter and dot(otherVel.linear, n) > 0.001
    if !otherMovingTowardUs and otherIsDynamic and lengthsq(impulseOnOther) > 0:
        ov = otherVel; ApplyImpulse(ref ov, otherMass, otherTransform, impulseOnOther, hit.Position)
        deferredImpulses.add({OnEntity = hit.Entity,
                              LinearVelocityChange = ov.linear - otherVel.linear,
                              AngularVelocityChange = ov.angular - otherVel.angular})
```

The point of `lost`: the slide projection already removed the approaching velocity. That velocity is added back so the impulse solve can redistribute it by mass. A light character bounces off a heavy box, and a heavy character keeps most of its velocity.

### 5.2 `SolveCollisionImpulses(velA, velB, massA, massB, xfA, xfB, point, normalBtoA)`

```
vA = PointVelocity(velA, massA, xfA, point)
vB = PointVelocity(velB, massB, xfB, point)
rel = vB - vA
s = dot(rel, normalBtoA)
if s <= 0: return (0, 0)             // separating
rA = point - worldCOM(A); rB = point - worldCOM(B)
angA = rotate(inverse(xfA.rot), cross(rA, normalBtoA))    // [quirk] uses the body rotation, not body*inertiaFrame
angB = rotate(inverse(xfB.rot), cross(normalBtoA, rB))
invEff = dot(angA*angA, massA.invInertia) + dot(angB*angB, massB.invInertia) + massA.invMass + massB.invMass
impulse = -normalBtoA * (s / invEff)
return (onA = -impulse, onB = impulse)
```

**[quirk]** The angular term uses the body's world rotation rather than `bodyRot * mass.InertiaOrientation`. This is equal when the inertia frame is identity. `py` should use the motion (inertia-frame) rotation and document the difference.

`invEff == 0` happens when both are kinematic. Return 0 in that case.

Test values: A at x=+1 moving −10x, B at x=−1 moving +10x, contact point at the origin, `normalBtoA = +x`, unit-sphere inertia. Closing speed is 20. With equal masses of 1, expect `onA = +10x`, which is fully inelastic along the normal (no restitution). With masses 1 (A) and 2 (B), expect `onA = 20/(1 + 0.5) = 13.33x`. In both cases `onB = -onA`.

`PointVelocity` and `ApplyImpulse` follow standard rigid-body formulas:

- `PointVelocity(v, m, xf, p) = v.linear + cross(rotate(xf.rot * m.inertiaOrientation, v.angular), p - worldCOM)`. Here `v.angular` is in the inertia (motion) space.
- `ApplyImpulse`:
  - `v.linear += m.invMass * J`
  - `v.angular += m.invInertia * rotate(inverse(xf.rot * m.inertiaOrientation), cross(p - worldCOM, J))`

### 5.3 `Update_GroundPushing(gravity, forceMultiplier=1)`

The character weighs down on a dynamic ground body.

```
if !(body.IsGrounded and props.SimulateDynamicBody and IsBodyDynamic(body.GroundHit.RigidBodyIndex)): return
(gXf, gVel, gMass) = GetBodyComponents(body.GroundHit.RigidBodyIndex)
selfVel = PointVelocity(gVel, gMass, gXf, GroundHit.Position) + gravity*dt   // the character falls relative to the ground
selfMass = CharacterPhysicsMass(props)      // invMass = 1/Mass
processor.OverrideDynamicHitMasses(ref selfMass, ref gMass, ...)
(_, onGround) = SolveCollisionImpulses(selfVel, gVel, selfMass, gMass, selfXf, gXf,
                                       GroundHit.Position, normalBtoA = -normalizesafe(gravity))
onGround *= forceMultiplier
gv = gVel; ApplyImpulse(ref gv, gMass, gXf, onGround, GroundHit.Position)
deferredImpulses.add({OnEntity = GroundHit.Entity,
                      LinearVelocityChange = gv.linear - gVel.linear,
                      AngularVelocityChange = gv.angular - gVel.angular})
```

It doesn't change the character's own velocity.

### 5.4 Deferred impulse application (after every character has updated)

```
for character in characters:
  for imp in character.deferredImpulses:
    if imp.OnEntity is a character:
        if stored[imp.OnEntity].SimulateDynamicBody:
            other.body.RelativeVelocity += imp.LinearVelocityChange
        // Kinematic characters ignore velocity changes.
    else if imp.OnEntity has a PhysicsVelocity:
        vel.Linear += imp.LinearVelocityChange
        vel.Angular += imp.AngularVelocityChange
    if imp.Displacement != 0:
        transform(imp.OnEntity).Position += imp.Displacement   // characters too
```

Determinism: apply in a fixed order. Iterate characters by a stable id, then the buffer in insertion order. Additions commute mathematically but not bit-exactly in floats.

### 5.5 Physics-world integration rules

- The character's rigid body is **kinematic**, with gravity factor 0. The character never writes its own body velocity, which stays 0. The character controller moves the transform directly.
- **Disable solver contacts** between a character with `SimulateDynamicBody` and any dynamic body whose collider is collidable. The character side (§5.1) handles them. Contacts with characters that don't simulate dynamics stay enabled: dynamic bodies collide with them as with a kinematic body of infinite mass.
- Documented limitations:
  - A kinematic character can't push a simulate-dynamic one.
  - Joints on characters are unsupported.
  - Interactions are only accurate pairwise (no stacks of bodies resolved in one solve).

---

## 6. Moving platforms (parenting)

### 6.1 TrackedTransform

Any body that can carry characters stores `Previous` and `Current` rigid transforms, updated right after the physics step. Helpers:

- `CalculatePointDisplacement(p) = Current.transform(Previous.inverseTransform(p)) - p`.
- `CalculatePointVelocity(p, dt) = CalculatePointDisplacement(p) / dt`.

`CalculatePointDisplacementFromVelocity(dt, bodyXf, linear, angular, p)` integrates the transform: position += `linear*dt`, and rotation = `rot * EulerXYZ(angular*dt)`. It then measures the displacement of the point. It is used where a velocity is known instead of a tracked transform.

### 6.2 `Update_ParentMovement(constrainRotationToGroundingUp)`

```
if body.ParentEntity != null and !hasTrackedTransform(body.ParentEntity): body.ParentEntity = null
if body.PreviousParentEntity == null: body.ParentVelocity = 0      // note: only reset when not already parented
if body.ParentEntity == null: return

tt = TrackedTransform(body.ParentEntity)
targetPos = tt.Current.transform(tt.Previous.inverseTransform(position))
targetRot = tt.Current.rot * inverse(tt.Previous.rot) * rotation
if constrainRotationToGroundingUp:
    anchorW = tt.Current.transform(body.ParentLocalAnchorPoint)
    corrected = CreateRotationWithUpPriority(GroundingUp, forward(targetRot))
    (targetPos, targetRot) = SetRotationAroundPoint(targetRot -> corrected, targetPos, anchorW)
       // rotate targetPos about anchorW by (corrected * inverse(targetRot)); targetRot = corrected

disp = targetPos - position
body.ParentVelocity = disp / dt
body.RotationFromParent = inverse(rotation) * targetRot       // the transform rotation itself is NOT written here

if props.DetectMovementCollisions and props.DetectObstructionsForParentBodyMovement and lengthsq(disp) > EPS:
    len = length(disp); dir = disp/len
    all = ColliderCastAll(collider, position, targetPos, rotation)
    (found, closest, _) = FilterColliderCastHitsForMove(all, dir, ignoredEntity = body.ParentEntity)
    position += found ? dir * (len*closest.Fraction) : disp
else:
    position = targetPos
```

The source does not write the rotation in the fixed step. Characters apply `RotationFromParent` in their variable-rate update (§6.5), and the samples also rotate their control vectors by it. Because of this, the test for this step only checks position and the rotation delta.

`SetRotationAroundPoint(ref rot, ref pos, aroundPoint, targetRot)`:

```
delta = targetRot * inverse(rot)
pos = aroundPoint + rotate(delta, pos - aroundPoint)
rot = targetRot
```

`CreateRotationWithUpPriority(up, fwd)`:

```
if abs(dot(fwd, up)) == 1: fwd = (0,0,1)
return LookRotationSafe(normalizesafe(projectOnPlane(fwd, up)), up)
```

### 6.3 `Update_MovingPlatformDetection()`

```
if body.IsGrounded and hasTrackedTransform(body.GroundHit.Entity):
    body.ParentEntity = body.GroundHit.Entity
    body.ParentLocalAnchorPoint = inverse(WorldFromBody(GroundHit.RigidBodyIndex)).transform(GroundHit.Position)
else:
    body.ParentEntity = null
    body.ParentLocalAnchorPoint = 0
```

User code may also set `ParentEntity` and anchor manually, for example to attach to a ladder.

### 6.4 `Update_ParentMomentum()`

This converts between relative and world velocity when the parent changes.

```
if body.ParentEntity != null and !hasTrackedTransform(body.ParentEntity): body.ParentEntity = null
if body.ParentEntity == body.PreviousParentEntity: return
if body.PreviousParentEntity != null:
    body.RelativeVelocity += body.ParentVelocity      // keep the platform's momentum on leaving
    body.ParentVelocity = 0
if body.ParentEntity != null:
    tt = TrackedTransform(body.ParentEntity)
    body.ParentVelocity = tt.CalculatePointVelocity(position, dt)
    body.RelativeVelocity -= body.ParentVelocity      // velocity becomes relative to the new parent
    if body.IsGrounded:
        ProjectVelocityOnGrounding(ref body.RelativeVelocity, body.GroundHit.Normal, GroundingUp)
```

When the previous parent no longer exists, its `ParentVelocity` from this tick's ParentMovement is still the last known value. It is added back.

### 6.5 Variable-rate rotation from parent

Each render frame, before rotation logic:

```
AddVariableRateRotationFromFixedRateRotation(ref rotation, body.RotationFromParent, frameDt, body.LastPhysicsUpdateDeltaTime):
    if RotationFromParent != identity:
        rotation = rotation * slerp(identity, RotationFromParent, frameDt / lastFixedDt)
```

For deterministic simulation in `py`, the authoritative rotation should not depend on render dt. Apply `RotationFromParent` once in the fixed step, as `rotation = rotation * RotationFromParent` right after ParentMovement. Rotate the control vectors (MoveVector, RelativeVelocity) by it as the samples do, and leave only the visual smoothing to the frame. Document this as a deliberate deviation.

---

## 7. Interpolation and save/restore

### 7.1 Render interpolation

At the start of each fixed tick, before the character update:

```
interp.From = (position, rotation)        // the pose at the previous tick's end
interp.SkipBits = 0                       // bit 1: skip position, bit 2: skip rotation (one-off teleports)
```

Each frame:

```
t = clamp((elapsedTime - lastFixedUpdateElapsedTime) / fixedDt, 0, 1)
renderPos = (InterpolatePosition and !skipPos) ? lerp(From.pos, current.pos, t) : current.pos
renderRot = (InterpolateRotation and !skipRot) ? slerp(From.rot, current.rot, t) : current.rot
```

The render transform is separate from the simulation transform, so interpolation never touches simulation state. To teleport, set the skip bits for that tick.

### 7.2 Unity's state save (reference)

`KinematicCharacterStateSave` serializes:

- the transform;
- `KinematicCharacterProperties`;
- `KinematicCharacterBody`;
- the collider blob;
- all four buffers: hits, projection hits, deferred impulses and stateful hits.

**[quirk/bug]** Buffer copy uses the element count as the byte count, so buffers are truncated. `py` should copy whole elements.

### 7.3 What `py` must snapshot for rollback

Hits, projection hits and deferred impulses are cleared at the start of every tick, so they don't need to be saved at tick boundaries.

Required per character, at tick boundaries:

- `position`, `rotation` (and scale if used).
- `RelativeVelocity`, `IsGrounded`, `ParentEntity`, `ParentLocalAnchorPoint`, `ParentVelocity`. ParentVelocity is read when the parent changes.
- `GroundHit`. It is read by ParentMovement (via `WasGrounded` only) and next tick's grounding (`WasGrounded`). Save it anyway for exactness: user code and DetectFutureSlopeChange read it after grounding re-sets it, and its presence makes replays bit-identical.
- Stateful hits, if gameplay reads Enter/Exit.
- Mutable `KinematicCharacterProperties`, for example `SetCollisionDetectionActive`, and the collider shape (crouch).
- User control and character component state, for example input, jump buffering and the first-person view pitch.
- Interpolation `From` (render-only, optional).

Required in the world:

- Platform `TrackedTransform` (Previous, Current) for every parent-capable body.
- Rigid body poses and velocities.

Not required at tick boundaries: hits, projection hits, deferred impulses, the stored-data snapshot, `RotationFromParent`, `WasGroundedBeforeCharacterUpdate`, `PreviousParentEntity` and `LastPhysicsUpdateDeltaTime`. All of them are recomputed in Initialize or the Store step.

Entity references (Parent, GroundHit.Entity) must be stable ids that survive rollback, not array indices. `RigidBodyIndex` is only valid within one world build.

---

## 8. Control helpers and samples

### 8.1 Math utilities

- `GetSharpnessInterpolant(sharpness, dt) = saturate(1 - exp(-sharpness*dt))`.
- `AngleRadians(a, b)`:
  ```
  denom = sqrt(lengthsq(a)*lengthsq(b))
  return denom < EPS ? 0 : acos(clamp(dot(a,b)/denom, -1, 1))
  ```
- `ClampToMaxLength(v, max)`: if `lengthsq(v) > max²`, return `normalizesafe(v)*max`.
- `GetAxisSystemFromForward(fwd)`:
  ```
  up0 = abs(dot(fwd, up)) > 0.9 ? right : up
  r = normalizesafe(cross(up0, fwd))
  u = cross(fwd, r)
  ```
- `ReorientVectorOnPlaneAlongDirection`, `ReverseProjectOnVector`, `CreateRotationWithUpPriority`, `SetRotationAroundPoint` and `CalculatePointDisplacement(FromVelocity)`: see above.

### 8.2 `CharacterControlUtilities`

- **`StandardGroundMove_Interpolated(ref v, target, sharpness, dt, up, groundN)`:**
  ```
  v      = ReorientVectorOnPlaneAlongDirection(v, groundN, up)
  target = ReorientVectorOnPlaneAlongDirection(target, groundN, up)
  v = lerp(v, target, GetSharpnessInterpolant(sharpness, dt))
  ```
- **`StandardGroundMove_Accelerated(ref v, accel, maxSpeed, dt, up, groundN, forceMaxSpeed)`:** reorient `v` and the acceleration onto the ground, then add `accel*dt`. Then clamp: `ClampToMaxLength` if `forceMaxSpeed`, otherwise only clamp when the addition increased speed beyond max.
- **`StandardAirMove(ref v, accel, maxSpeed, up, dt, forceMaxSpeed)`:**
  ```
  added = accel*dt
  ClampAdditiveVelocityToMaxSpeedOnPlane(ref added, v, maxSpeed, up, forceMaxSpeed)
  v += added
  ```
- **`ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, orig, max, up, force)`:**
  ```
  if force:
      tot = orig + add
      totH = projectOnPlane(tot, up)
      clamped = ClampToMaxLength(totH, max)
      add = (clamped + (tot - totH)) - orig            // the vertical part is untouched
  else:
      origH = projectOnPlane(orig, up)
      addH = projectOnPlane(add, up)
      totH = origH + addH
      if lengthsq(totH) > max²:
          fwd = normalizesafe(origH)
          if dot(addH, fwd) > 0:  // in a frame where `fwd` is the original direction
              fwdComp = clamp(dot(totH, fwd), -inf, max(max, length(origH)))
              rightDir = normalizesafe(cross(up, fwd))
              rightComp = clamp(dot(totH, rightDir), -max, max)
              totH = fwd*fwdComp + rightDir*rightComp
          else:
              totH = ClampToMaxLength(totH, max(max, length(origH)))
          add = (totH - origH) + (add - addH)
  ```
  The effect: air control can't push speed past `max` (or past the existing speed if that's already higher), but can always steer and brake. Test vector: `ClampAdditive((1,1,0), orig=(1,0,0), max=1.5, up, force=true) = (0.5,1,0)`.
- **`StandardJump(ref body, jumpVel, cancelVelBeforeJump, velCancelingUp)`:**
  ```
  body.IsGrounded = false; body.GroundHit = default
  if cancel: v = projectOnPlane(v, velCancelingUp)
  v += jumpVel
  ```
- **`ApplyDragToVelocity(ref v, dt, drag)`:** `v *= 1/(1 + drag*dt)`. With `drag = 1` and `dt = 1`, a velocity halves.
- **`SlerpRotationTowardsDirectionAroundUp(ref rot, dt, dir, up, sharpness)`:**
  ```
  if lengthsq(dir) > 0:
      rot = slerp(rot, LookRotationSafe(dir, up), GetSharpnessInterpolant(sharpness, dt))
  ```
- **`SlerpCharacterUpTowardsDirection(ref rot, dt, dir, sharpness)`:** rotates the character's up toward `dir`, keeping forward as close as possible.
- **`GetSlopeAngleTowardsDirection(useDegrees, dir, groundN, up)`:**
  ```
  projDir = normalizesafe(projectOnPlane(dir, up))
  slopeDir = normalizesafe(ReorientVectorOnPlaneAlongDirection(projDir, groundN, up))
  angle = AngleRadians(projDir, slopeDir)
  angle is negative if dot(slopeDir, up) < 0
  ```
- **`MovementWouldHitNonGroundedObstruction(movement) -> bool`:** cast the collider by `movement` with `FilterColliderCastHitsForMove`. Return true if there is a hit that `IsGroundedOnHit(Default)` rejects.

### 8.3 Sample `HandleVelocityControl` (fixed step)

Default parameters:

| Parameter | Default |
|---|---|
| `RotationSharpness` | 25 |
| `GroundMaxSpeed` | 10 |
| `GroundedMovementSharpness` | 15 |
| `AirAcceleration` | 50 |
| `AirMaxSpeed` | 10 |
| `AirDrag` | 0 |
| `JumpSpeed` | 10 |
| `Gravity` | (0,−30,0) |
| `PreventAirAccelerationAgainstUngroundedHits` | true |
| `StepAndSlopeHandling` | the defaults in §1.6 |

```
if body.ParentEntity != null:                   // third/first person only; the test processor skips this
    control.MoveVector = rotate(body.RotationFromParent, control.MoveVector)
    body.RelativeVelocity = rotate(body.RotationFromParent, body.RelativeVelocity)

if body.IsGrounded:
    target = control.MoveVector * GroundMaxSpeed
    StandardGroundMove_Interpolated(ref v, target, GroundedMovementSharpness, dt, GroundingUp, GroundHit.Normal)
    if control.JumpPressed:
        StandardJump(ref body, GroundingUp * JumpSpeed, cancel = true, GroundingUp)
else:
    airAccel = control.MoveVector * AirAcceleration
    if lengthsq(airAccel) > 0:
        tmp = v
        StandardAirMove(ref v, airAccel, AirMaxSpeed, GroundingUp, dt, force = false)
        if PreventAirAccelerationAgainstUngroundedHits and MovementWouldHitNonGroundedObstruction(v*dt):
            v = tmp
    v += Gravity * dt
    ApplyDragToVelocity(ref v, dt, AirDrag)
```

`MoveVector` comes from the player: camera-relative input on the plane, clamped to length 1.

### 8.4 Sample variable-rate rotation

- **Third person:** after folding in `RotationFromParent` (§6.5), rotate toward the move direction:
  ```
  SlerpRotationTowardsDirectionAroundUp(ref rot, frameDt, normalizesafe(MoveVector), GroundingUp, RotationSharpness)
  ```
- **First person:** the character body handles yaw only, and a view entity handles pitch.
  ```
  rot = rot * AxisAngle(up, radians(yawDelta))
  pitch = clamp(pitch + pitchDelta, MinViewAngle = -90, MaxViewAngle = 90)
  viewLocalRot = AxisAngle(-right, radians(pitch)) * AxisAngle(forward, radians(roll))
  ```
  When the character's up changes, `canceledPitch` (the pitch that rotating onto the new up undid) is added back, so the view stays steady.

---

## 9. Physics queries the character needs from `py`

All queries take a world snapshot (see §2.1 timing) and must return **deterministically ordered** results. Use broadphase traversal order with explicit sorting by `(fraction or distance, bodyIndex, colliderKey)` where the algorithm picks "closest".

| Query | Inputs | Outputs used |
|---|---|---|
| **ColliderCastAll** | Collider shape, start, end, orientation, (scale), the collider's own collision filter. | All hits with `0 <= Fraction <= 1`. For each hit: `Fraction` (of start→end), `Position` (contact point on the hit surface), `SurfaceNormal` (pointing from the hit surface toward the caster; for edge or vertex contacts the separating direction, e.g. on a 45°-rotated box peak a downward cast must report ≈ up), `RigidBodyIndex`, `ColliderKey` (leaf id inside compounds/meshes), `Material`, `Entity`. An initial overlap gives `Fraction = 0`. |
| **ColliderCastClosest** | Same, plus a filter callback. | The closest hit that passes the filter. It can be built on ColliderCastAll plus §4.1 filtering. |
| **DistanceQueryAll** (collider vs world) | Shape, pose, `MaxDistance` (0 for overlaps). | For each body or leaf within range: signed `Distance` (negative = penetration depth), `SurfaceNormal` (points toward the character, the direction to push it out), `Position`, `RigidBodyIndex`, `ColliderKey`, `Material`, `Entity`. |
| **Distance vs one leaf** | Character shape and pose against a specific body and key. | Signed distance and normal (§3.3). |
| **RaycastClosest / All** | Origin, direction × length, the character collider's filter, ignoring self and `!CanCollideWithHit`. | `Fraction`, `Position`, `SurfaceNormal`, `RigidBodyIndex`, `Entity`. |

Body and world accessors:

- `NumDynamicBodies`. Dynamic bodies are indices `[0, NumDynamicBodies)`.
- `IsBodyDynamic(i) = i < NumDynamicBodies && invMass(i) > 0`.
- `DoesBodyHavePhysicsVelocityAndMass(i) = i < NumDynamicBodies`. This includes kinematic bodies.
- `GetBodyComponents(i)`: rigid transform, velocity (linear, angular in the inertia frame), mass (`invMass`, `invInertia` diagonal, `InertiaOrientation`, `CenterOfMass` local). Returns false for static bodies and non-bodies.
- `WorldFromBody(i)`.
- `bodyVelocityAtPoint(i, p)`.
- `ApplyImpulse` / `PointVelocity` math (§5.2).
- Lookups by entity: `TrackedTransform`, `StoredKinematicCharacterData`, and whether the entity is a character.
- Material: `CollisionResponse ∈ {None, Collide, Trigger, CollideRaiseCollisionEvents}`.
  - `IsCollidable` is true for `Collide` and `CollideRaiseCollisionEvents`.
  - `HasPhysicsTag(material, tag) = (material.CustomTags & tag) == tag`.
  - Collision response can be set for a whole collider or one leaf by key (used by `SetCollisionDetectionActive`).
- Optional: `GetHitFaceNormal(body, key, ...)` for triangle and quad leaves, giving the true face normal rather than the contact normal (useful for custom grounding).
- Solver hook: disable contacts between simulate-dynamic characters and collidable dynamic bodies (§5.5).

Shapes the sample uses: a capsule with height 2 and radius 0.5, with segment vertices at y 0.5 and 1.5, so the transform origin is at the feet. Boxes, convex hulls and meshes are needed for tests (floors, slopes, steps).

---

## 10. Test plan (one line each)

Fixture: `dt = 0.02`; the character is the capsule above; floors are boxes with their top at y 0; tolerance 0.005 unless noted. Use the test processor: default callbacks and the sample velocity control without the parent rotation.

**Update steps (from CharacterAspectUpdateStepsTests):**

1. **Initialize:**
   - RelativeVelocity, ParentEntity, ParentVelocity, ParentLocalAnchorPoint and stateful hits are preserved.
   - Was = old IsGrounded; PreviousParent = Parent; LastDt = dt.
   - RotationFromParent = identity; IsGrounded = false; GroundHit = default; the hits, projection and deferred buffers are empty.
2. **ParentMovement:** a kinematic platform with linear 5·right and angular (10°, 5°, 7°)/s, with the character on it. Expect:
   - the position follows `Current∘Previous⁻¹`;
   - `ParentVelocity = displacement/dt`;
   - `RotationFromParent = inv(rot)·(cur·inv(prev)·rot)`.
3. **Grounding_FlatGround:** grounded, normal ≈ up, 1 hit, 1 projection hit.
4. **Grounding_NoGround:** not grounded, 0 hits.
5. **Grounding_SmallAngle (30° slope):** grounded.
6. **Grounding_SteepAngle (70° slope):** GroundHit is still filled (Entity and normal), but not grounded and 0 hits.
7. **Grounding_SlopePeak (box 5×10×10 rotated 45° about X, character on the edge):** grounded, ground normal ≈ up.
8. **PreventGrounding_FlatGround:** moving on flat ground stays grounded.
9. **PreventGrounding_Cliff (10×10 floor, character at z 4.95, velocity 10·forward):** ungrounded.
10. **PreventGrounding_TriangleSlope (character at z −0.05 on a ridge):** MaxDownwardSlopeChangeAngle 100° → stays grounded; 45° → ungrounded.
11. **GroundPushing_Dynamic (character at a corner of a dynamic floor, 20 ticks):** 1 deferred impulse per tick. The floor velocity stays 0 until the impulses are applied; after that, linear and angular are non-zero.
12. **GroundPushing_Kinematic:** 0 deferred impulses.
13. **Movement_FlatGround (v = 10·forward):** velocity unchanged, displacement > 0.18, 1 hit (ground).
14. **Movement_FlatGroundWithObstacle (wall at z 5, v = 10000·forward):** velocity → 0, displacement > 1, 2 hits, `hits[1]` is the wall.
15. **Movement_SlopedGround (−20° slope, moving up):** `v.y > 0.1`, 1 hit.
16. **Movement_StepUp (StepHandling, MaxStepHeight 0.6, 1×1×1 box at z 1.01):** velocity unchanged, `y > 0.4`, 2 hits, `hits[1]` is the step.
17. **Movement_StepDown (snap distance 0.6, start on a step at (0,0.5,0.5), move 0.6 forward):**
    - tick 1: `y > 0.4`, grounded on the step;
    - tick 2: `y < 0.02`, grounded on the floor, 1 hit.
18. **Movement_PushDynamic (2×2×2 dynamic box rotated 45° about Y, character at x −0.25 moving into it):** character `v.x < -0.1`, box `v.x > 0.1`, box angular ≠ 0 after the impulses, 2 hits.
19. **PlatformDetection_NoTrackedTransform:** parent null, anchor 0.
20. **PlatformDetection_Kinematic and _Dynamic:** parent = floor, anchor = (10, 0.5, 10) in the floor body's space.
21. **ParentMomentum_Linear (platform 10·forward, character 15·forward world):**
    - ticks 1–2: Relative = 5, ParentVelocity = 10;
    - tick 3 (platform destroyed): Relative = 15, ParentVelocity = 0;
    - tick 4: parent and previous parent are both null.
22. **ParentMomentum_Angular (platform 300°/s, character at (10, 0.01, 10), tolerance 0.1):** attaching subtracts the tangential platform velocity from Relative; detaching adds it back.
23. **ProcessStatefulCharacterHits:** standing on a floor gives Enter → Stay → (floor destroyed) Exit → empty.

**Physics utilities (from PhysicsUtilitiesTests):**

24. **DoesBodyHavePhysicsVelocityAndMass:** static false, dynamic true, kinematic true.
25. **IsBodyDynamic:** static false, dynamic true, kinematic false.
26. **HasPhysicsTag:** superset rule `(tags & t) == t` over 10 combinations. Examples: none & none → true; 0b0101 has 0b0100 → true; 0b0101 has 0b0110 → false.
27. **GetBodyComponents:** a non-body entity → false; static → false; kinematic and dynamic → true, with the correct transform, velocity and mass.
28. **IsCollidable:** None false, Trigger false, Collide true, CollideRaiseCollisionEvents true.
29. **SetCollisionResponse:** changes the whole collider, and a single leaf by key.
30. **SolveCollisionImpulses:** A at +x moving −10x and B at −x moving +10x, normal B→A = +x. Equal masses of 1 → `onA = (10,0,0)`; masses 1 and 2 → `onA = (13.33,0,0)`. In both cases `onB = -onA`.
31. **Character physics mass** (from properties and from stored data): `invMass = 1/Mass` when `SimulateDynamicBody`, else 0; inverse inertia 0.

**Recommended extras (math and control):**

32. `ReverseProjectOnVector((1,1,0), up, 10) = (0,2,0)`.
33. `ClampAdditiveVelocityToMaxSpeedOnPlane((1,1,0), (1,0,0), 1.5, up, force=true) = (0.5,1,0)`.
34. `ApplyDragToVelocity((1,1,1), dt=1, drag=1) = (0.5,0.5,0.5)`.
35. `CalculatePointDisplacement` for a 90° rotation about Z of point (10,0,0) → `(-10,10,0)`.
36. Determinism: the same scene stepped twice, and stepped with characters in reversed update order, gives bit-identical state.
37. Rollback: save at tick N, run M ticks, restore, rerun → bit-identical.
38. Regressions for the quirks fixed in `py`:
    - third-plane skip with duplicate planes;
    - zero-length `before` in OnMovementHit;
    - `ProjectVelocityOnGrounding` with the reoriented direction = ±up.
