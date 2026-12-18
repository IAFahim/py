using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    public static unsafe class CharacterControl
    {
        public static float GetSlopeAngleTowardsDirection(bool useDegrees, V3 moveDirection, V3 slopeNormal, V3 groundingUp)
        {
            var onSlope = M.NormalizeSafe(M.ProjectOnPlane(moveDirection, slopeNormal));
            float angle = CharacterMath.AngleRadians(onSlope, groundingUp);
            return useDegrees ? 90f - angle / M.DegToRad : M.Pi * 0.5f - angle;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void StandardGroundMoveInterpolated(ref V3 velocity, V3 target, float sharpness, float dt, V3 groundingUp, V3 groundNormal)
        {
            velocity = CharacterMath.ReorientVectorOnPlaneAlongDirection(velocity, groundNormal, groundingUp);
            target = CharacterMath.ReorientVectorOnPlaneAlongDirection(target, groundNormal, groundingUp);
            InterpolateVelocityTowardsTarget(ref velocity, target, dt, sharpness);
        }

        public static void StandardGroundMoveAccelerated(ref V3 velocity, V3 acceleration, float maxSpeed, float dt, V3 groundingUp, V3 groundNormal, bool forceNoMaxSpeedExcess)
        {
            var added = acceleration * dt;
            velocity = CharacterMath.ReorientVectorOnPlaneAlongDirection(velocity, groundNormal, groundingUp);
            added = CharacterMath.ReorientVectorOnPlaneAlongDirection(added, groundNormal, groundingUp);
            ClampAdditiveVelocityToMaxSpeedOnPlane(ref added, velocity, maxSpeed, groundNormal, forceNoMaxSpeedExcess);
            velocity += added;
        }

        public static void StandardAirMove(ref V3 velocity, V3 acceleration, float maxSpeed, V3 planeUp, float dt, bool forceNoMaxSpeedExcess)
        {
            var added = acceleration * dt;
            ClampAdditiveVelocityToMaxSpeedOnPlane(ref added, velocity, maxSpeed, planeUp, forceNoMaxSpeedExcess);
            velocity += added;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void InterpolateVelocityTowardsTarget(ref V3 velocity, V3 target, float dt, float sharpness)
        {
            velocity = M.Lerp(velocity, target, CharacterMath.GetSharpnessInterpolant(sharpness, dt));
        }

        public static void ClampAdditiveVelocityToMaxSpeedOnPlane(ref V3 additive, V3 original, float maxSpeed, V3 planeUp, bool forceNoMaxSpeedExcess)
        {
            if (forceNoMaxSpeedExcess)
            {
                var total = original + additive;
                var up = CharacterMath.ProjectOnVector(total, planeUp);
                var horizontal = CharacterMath.ClampToMaxLength(total - up, maxSpeed);
                additive = horizontal + up - original;
                return;
            }
            var addUp = CharacterMath.ProjectOnVector(additive, planeUp);
            var addPlane = additive - addUp;
            var origPlane = original - CharacterMath.ProjectOnVector(original, planeUp);
            var totalPlane = origPlane + addPlane;
            if (M.LengthSq(totalPlane) <= maxSpeed * maxSpeed) return;
            var fwd = M.NormalizeSafe(origPlane);
            V3 clamped;
            if (M.Dot(M.NormalizeSafe(totalPlane), fwd) > 0f)
            {
                var right = M.NormalizeSafe(M.Cross(fwd, planeUp));
                var f = CharacterMath.ClampToMaxLength(CharacterMath.ProjectOnVector(totalPlane, fwd), M.Max(maxSpeed, M.Length(origPlane)));
                var r = CharacterMath.ClampToMaxLength(CharacterMath.ProjectOnVector(totalPlane, right), maxSpeed);
                clamped = f + r;
            }
            else
                clamped = CharacterMath.ClampToMaxLength(totalPlane, maxSpeed);
            additive = clamped - origPlane + addUp;
        }

        public static void StandardJump(ref CharacterState body, V3 jumpVelocity, bool cancelVelocityBeforeJump, V3 cancelingUp)
        {
            body.IsGrounded = false;
            body.GroundHit = BasicHit.None;
            if (cancelVelocityBeforeJump) body.RelativeVelocity = M.ProjectOnPlane(body.RelativeVelocity, cancelingUp);
            body.RelativeVelocity += jumpVelocity;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void ApplyDragToVelocity(ref V3 velocity, float dt, float drag)
        {
            velocity *= 1f / (1f + drag * dt);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 GetLinearVelocityForMovePosition(float dt, V3 delta) => dt > 0f ? delta / dt : default;

        public static void SlerpRotationTowardsDirection(ref Q rotation, float dt, V3 direction, float sharpness)
        {
            if (M.LengthSq(direction) <= 0f) return;
            rotation = M.Slerp(rotation, CharacterMath.LookRotationSafe(direction, V3.Up), CharacterMath.GetSharpnessInterpolant(sharpness, dt));
        }

        public static void SlerpRotationTowardsDirectionAroundUp(ref Q rotation, float dt, V3 direction, V3 up, float sharpness)
        {
            if (M.LengthSq(direction) <= 0f) return;
            rotation = M.Slerp(rotation, CharacterMath.CreateRotationWithUpPriority(up, direction), CharacterMath.GetSharpnessInterpolant(sharpness, dt));
        }

        public static void SlerpCharacterUpTowardsDirection(ref Q rotation, float dt, V3 direction, float sharpness)
        {
            var target = CharacterMath.CreateRotationWithUpPriority(direction, rotation * V3.Forward);
            rotation = M.Slerp(rotation, target, CharacterMath.GetSharpnessInterpolant(sharpness, dt));
        }

        public static bool MovementWouldHitNonGroundedObstruction<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 movement, out CastHit hit) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            float len = M.Length(movement);
            if (!CharacterQueries.CastClosestObstruction(ref rules, ref world, ref s, s.State->Pose, M.NormalizeSafe(movement), len, CharacterConstants.None, out hit, out _)) return false;
            return s.Props->EvaluateGrounding && !rules.IsGroundedOnHit(ref world, ref s, BasicHit.From(hit), GroundingEvaluation.Default);
        }
    }

    [Serializable]
    public struct BasicControlParams
    {
        public float RotationSharpness;
        public float GroundMaxSpeed;
        public float GroundedMovementSharpness;
        public float AirAcceleration;
        public float AirMaxSpeed;
        public float AirDrag;
        public float JumpSpeed;
        public bool PreventAirAccelerationAgainstUngroundedHits;
        public bool RotateWithParent;

        public static BasicControlParams Default => new BasicControlParams
        {
            RotationSharpness = 25f,
            GroundMaxSpeed = 10f,
            GroundedMovementSharpness = 15f,
            AirAcceleration = 50f,
            AirMaxSpeed = 10f,
            AirDrag = 0f,
            JumpSpeed = 10f,
            PreventAirAccelerationAgainstUngroundedHits = true,
            RotateWithParent = true
        };
    }

    [Serializable]
    public struct BasicInput
    {
        public V3 Move;
        public bool Jump;
    }

    public unsafe struct BasicRules : ICharacterRules
    {
        public DefaultRules Base;
        public BasicControlParams Control;
        public Buf<BasicInput> Inputs;

        public static BasicRules Create(Buf<BasicInput> inputs) => new BasicRules { Base = DefaultRules.Create(), Control = BasicControlParams.Default, Inputs = inputs };

        public readonly StepParams Steps => Base.StepAndSlope;
        public void UpdateGroundingUp(ref CharacterStep s) => CharacterDefaults.UpdateGroundingUp(ref s);
        public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => CharacterDefaults.CanCollideWithHit(ref s, hit);
        public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld => CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, Base.StepAndSlope);
        public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld => CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, Base.StepAndSlope);
        public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
        public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) => CharacterDefaults.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection, Base.StepAndSlope);
        public readonly V3 Gravity(ref CharacterStep s) => Base.GravityVector;

        public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var c = ref Control;
            var input = (uint)s.Index < (uint)Inputs.Length ? Inputs.Ptr[s.Index] : default;
            var move = input.Move;
            if (c.RotateWithParent && b.Parent >= 0)
            {
                move = b.RotationFromParent * move;
                b.RelativeVelocity = b.RotationFromParent * b.RelativeVelocity;
            }
            if (b.IsGrounded)
            {
                CharacterControl.StandardGroundMoveInterpolated(ref b.RelativeVelocity, move * c.GroundMaxSpeed, c.GroundedMovementSharpness, s.Dt, b.GroundingUp, b.GroundHit.Normal);
                if (input.Jump) CharacterControl.StandardJump(ref b, b.GroundingUp * c.JumpSpeed, true, b.GroundingUp);
                return;
            }
            var airAccel = move * c.AirAcceleration;
            if (M.LengthSq(airAccel) > 0f)
            {
                var before = b.RelativeVelocity;
                CharacterControl.StandardAirMove(ref b.RelativeVelocity, airAccel, c.AirMaxSpeed, b.GroundingUp, s.Dt, false);
                if (c.PreventAirAccelerationAgainstUngroundedHits && CharacterControl.MovementWouldHitNonGroundedObstruction(ref this, ref world, ref s, b.RelativeVelocity * s.Dt, out _))
                    b.RelativeVelocity = before;
            }
            b.RelativeVelocity += Base.GravityVector * s.Dt;
            CharacterControl.ApplyDragToVelocity(ref b.RelativeVelocity, s.Dt, c.AirDrag);
        }
    }
}
