namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        public static void ProcessCharacterHitDynamics<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 origVelDir) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            ref var ctx = ref *s.Context;
            ctx.Processed.Clear();
            for (int i = 0; i < ctx.Hits.Length; i++)
            {
                var hit = ctx.Hits.Ptr[i];
                int other = hit.Hit.Body;
                if (other < 0 || other == b.Parent) continue;
                if (!world.BodyComponents(other, out var otherXf, out var otherVel, out var otherMass)) continue;
                if (Contains(ref ctx.Processed, other)) continue;
                ctx.Processed.Add(other);

                var selfVel = new BodyVelocity { Linear = b.RelativeVelocity + b.ParentVelocity };
                var selfMass = BodyMass.Character(props.SimulateDynamicBody, props.Mass);
                var selfXf = b.Pose;

                int otherChar = world.CharacterOf(other);
                bool otherIsCharacter = otherChar >= 0;
                bool otherIsDynamic;
                if (otherIsCharacter)
                {
                    ref var sd = ref s.System->Stored.Ptr[otherChar];
                    otherIsDynamic = sd.SimulateDynamicBody;
                    otherVel = new BodyVelocity { Linear = sd.RelativeVelocity + sd.ParentVelocity };
                    otherMass = BodyMass.Character(sd.SimulateDynamicBody, sd.Mass);
                }
                else
                    otherIsDynamic = otherMass.InvMass > 0f;

                var n = hit.Hit.Normal;
                if (hit.WasCharacterGroundedOnHitEnter && !hit.IsGroundedOnHit)
                    n = M.NormalizeSafe(M.ProjectOnPlane(n, b.GroundingUp));
                else if (hit.IsGroundedOnHit)
                    n = b.GroundingUp;
                if (otherIsDynamic && !hit.IsGroundedOnHit)
                    n = hit.Hit.Normal;

                if (props.SimulateDynamicBody && otherIsDynamic && !otherIsCharacter && selfMass.InvMass > 0f && otherMass.InvMass > 0f)
                    rules.OverrideDynamicHitMasses(ref s, ref selfMass, ref otherMass, hit.Hit);
                if (!props.SimulateDynamicBody && !otherIsDynamic)
                {
                    selfMass.InvMass = 1f;
                    if (otherIsCharacter && M.Dot(otherVel.Linear, n) > 0f)
                        otherVel.Linear = M.ProjectOnPlane(otherVel.Linear, n);
                }

                var lost = CharacterMath.ProjectOnVector(hit.CharacterVelocityBeforeHit - hit.CharacterVelocityAfterHit, n);
                selfVel.Linear += lost;
                BodyMath.SolveCollisionImpulses(selfVel, otherVel, selfMass, otherMass, selfXf, otherXf, hit.Hit.Position, n, out var onSelf, out var onOther);
                var prev = selfVel.Linear;
                selfVel.Linear += onSelf * selfMass.InvMass;
                b.RelativeVelocity += lost + (selfVel.Linear - prev);

                if (hit.IsGroundedOnHit && M.Dot(b.RelativeVelocity, hit.Hit.Normal) < -CharacterConstants.DotProductSimilarityEpsilon)
                {
                    b.RelativeVelocity = M.ProjectOnPlane(b.RelativeVelocity, b.GroundingUp);
                    b.RelativeVelocity = CharacterMath.ReorientVectorOnPlaneAlongDirection(b.RelativeVelocity, hit.Hit.Normal, b.GroundingUp);
                }

                bool otherMovingTowardUs = otherIsCharacter && M.Dot(otherVel.Linear, n) > CharacterConstants.DotProductSimilarityEpsilon;
                if (!otherMovingTowardUs && otherIsDynamic && M.LengthSq(onOther) > 0f)
                {
                    var ov = otherVel;
                    BodyMath.ApplyImpulse(ref ov, otherMass, otherXf, onOther, hit.Hit.Position);
                    ctx.Deferred.Add(new DeferredImpulse
                    {
                        Body = other,
                        LinearVelocityChange = ov.Linear - otherVel.Linear,
                        AngularVelocityChange = ov.Angular - otherVel.Angular
                    });
                }
            }
        }

        public static void GroundPushing<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 gravity, float forceMultiplier) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            if (!(b.IsGrounded && props.SimulateDynamicBody && world.IsDynamic(b.GroundHit.Body))) return;
            if (world.CharacterOf(b.GroundHit.Body) >= 0) return;
            world.BodyComponents(b.GroundHit.Body, out var gXf, out var gVel, out var gMass);
            var selfVel = new BodyVelocity { Linear = BodyMath.PointVelocity(gVel, gMass, gXf, b.GroundHit.Position) + gravity * s.Dt };
            var selfMass = BodyMass.Character(true, props.Mass);
            rules.OverrideDynamicHitMasses(ref s, ref selfMass, ref gMass, b.GroundHit);
            BodyMath.SolveCollisionImpulses(selfVel, gVel, selfMass, gMass, b.Pose, gXf, b.GroundHit.Position, -M.NormalizeSafe(gravity), out _, out var onGround);
            onGround *= forceMultiplier;
            var gv = gVel;
            BodyMath.ApplyImpulse(ref gv, gMass, gXf, onGround, b.GroundHit.Position);
            s.Context->Deferred.Add(new DeferredImpulse
            {
                Body = b.GroundHit.Body,
                LinearVelocityChange = gv.Linear - gVel.Linear,
                AngularVelocityChange = gv.Angular - gVel.Angular
            });
        }
    }
}
