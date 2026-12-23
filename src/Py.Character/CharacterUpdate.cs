#if NET
using System.Runtime.Intrinsics.X86;
#endif
using System.Runtime.CompilerServices;
namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        public static void UpdateCharacter<R, W>(ref R rules, ref W world, ref CharacterStep s) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            if (s.System->Lods.Length != 0 && !TakeTurn(ref s)) return;
            PrefetchCharacter(ref s);
            if (s.System->Rest.Enabled && s.World != null && TryRest(ref rules, ref world, ref s)) return;
            UpdateAwake(ref rules, ref world, ref s);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void UpdateAwake<R, W>(ref R rules, ref W world, ref CharacterStep s) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            var steps = rules.Steps;
            Initialize(ref rules, ref world, ref s, s.Dt);
            ParentMovement(ref rules, ref world, ref s, s.State->WasGroundedBeforeCharacterUpdate);
            ApplyRotationFromParent(ref s);
            Grounding(ref rules, ref world, ref s);
            rules.ControlVelocity(ref world, ref s);
            ApplyExternalAcceleration(ref s);
            PreventGroundingFromFutureSlopeChange(ref rules, ref world, ref s, steps);
            GroundPushing(ref rules, ref world, ref s, rules.Gravity(ref s), 1f);
            MovementAndDecollisions(ref rules, ref world, ref s);
            MovingPlatformDetection(ref world, ref s);
            ParentMomentum(ref world, ref s);
            ProcessStatefulHits(ref s);
            RecordDeferred(ref s);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool TakeTurn(ref CharacterStep s)
        {
            ref var l = ref s.System->Lods.Ptr[s.Index];
            int ticks = l.Waited + 1;
            if (ticks < l.Target && s.State->Parent < 0)
            {
                l.Waited = (byte)ticks;
                s.Context->Skips++;
                return false;
            }
            l.Waited = 0;
            l.Target = l.Every;
            if (ticks > 1) s.Dt *= ticks;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PrefetchCharacter(ref CharacterStep s)
        {
#if NET
            if (!Sse.IsSupported) return;
            ref var sys = ref *s.System;
            if (sys.StatefulCapacity > 0)
            {
                byte* st = (byte*)(sys.Stateful.Ptr + (long)s.Index * sys.StatefulCapacity);
                Sse.Prefetch0(st);
                Sse.Prefetch0(st + 64);
            }
            int next = s.Index + 1;
            if (next < sys.StaticRegions.Length)
            {
                Sse.Prefetch0(sys.StaticRegions.Ptr + next);
                Sse.Prefetch0(sys.StaticRegionIds.Ptr + next * CharacterSystem.StaticRegionCapacity);
            }
#endif
        }

        public static void ApplyExternalAcceleration(ref CharacterStep s)
        {
            ref var b = ref *s.State;
            if (M.LengthSq(b.ExternalAcceleration) <= 0f) return;
            b.RelativeVelocity += b.ExternalAcceleration * s.Dt;
            b.ExternalAcceleration = default;
        }

        public static void RecordDeferred(ref CharacterStep s)
        {
            ref var ctx = ref *s.Context;
            s.System->DeferredRanges.Ptr[s.Index] = new DeferredRange { Context = ctx.Id, Start = ctx.DeferredStart, Count = ctx.Deferred.Length - ctx.DeferredStart };
        }

        public static void Initialize<R, W>(ref R rules, ref W world, ref CharacterStep s, float dt) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var ctx = ref *s.Context;
            ctx.Hits.Clear();
            ctx.ProjectionHits.Clear();
            ctx.DeferredStart = ctx.Deferred.Length;
            ctx.HasRegion = false;
            ref var b = ref *s.State;
            b.WasGroundedBeforeCharacterUpdate = b.IsGrounded;
            b.PreviousParent = b.Parent;
            b.RotationFromParent = Q.Identity;
            b.IsGrounded = false;
            b.GroundHit = BasicHit.None;
            b.LastDt = dt;
            rules.UpdateGroundingUp(ref s);
        }

        public static void ApplyRotationFromParent(ref CharacterStep s)
        {
            ref var b = ref *s.State;
            if (b.Parent < 0) return;
            b.Pose.rot = M.Normalize(b.Pose.rot * b.RotationFromParent);
        }

        public static void Grounding<R, W>(ref R rules, ref W world, ref CharacterStep s) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            if (!props.EvaluateGrounding) return;
            float probe = props.SnapToGround && b.WasGroundedBeforeCharacterUpdate ? props.GroundSnappingDistance : CharacterConstants.DefaultGroundProbeLength;
            bool grounded = GroundDetection(ref rules, ref world, ref s, probe, out var groundHit, out float distance);

            if (!grounded)
            {
                b.IsGrounded = false;
                b.GroundHit = groundHit;
                return;
            }
            if (props.SnapToGround)
            {
                b.Pose.pos -= b.GroundingUp * distance;
                b.Pose.pos += b.GroundingUp * CharacterConstants.CollisionOffset;
            }
            Land(ref rules, ref s, groundHit);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Land<R>(ref R rules, ref CharacterStep s, in BasicHit groundHit) where R : struct, ICharacterRules
        {
            ref var b = ref *s.State;
            ref var ph = ref Next(ref s.Context->ProjectionHits);
            ph.Hit = groundHit;
            ph.IsGroundedOnHit = true;
            bool tmpGrounded = b.WasGroundedBeforeCharacterUpdate;
            var tmpGroundHit = groundHit;
            var before = b.RelativeVelocity;
            rules.ProjectVelocityOnHits(ref s, ref b.RelativeVelocity, ref tmpGrounded, ref tmpGroundHit, M.NormalizeSafe(before));
            ref var hit = ref Next(ref s.Context->Hits);
            hit.Hit = groundHit;
            hit.WasCharacterGroundedOnHitEnter = b.WasGroundedBeforeCharacterUpdate;
            hit.IsGroundedOnHit = true;
            hit.CharacterVelocityBeforeHit = before;
            hit.CharacterVelocityAfterHit = b.RelativeVelocity;
            b.IsGrounded = true;
            b.GroundHit = tmpGroundHit;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ref T Next<T>(ref Buf<T> buf) where T : unmanaged
        {
            if (buf.Length == buf.Capacity) buf.Reserve(buf.Length + 1);
            return ref buf.Ptr[buf.Length++];
        }

        public static bool GroundDetection<R, W>(ref R rules, ref W world, ref CharacterStep s, float probeLength, out BasicHit groundHit, out float distance) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            groundHit = BasicHit.None;
            distance = 0f;
            ref var b = ref *s.State;
            var castDir = -b.GroundingUp;
            bool planar = s.System->PlanarGround;
            s.Context->PlanarCast = planar;
            CharacterQueries.CastAll(ref world, ref s, b.Pose, castDir, probeLength);
            if (planar) s.Context->PlanarCast = false;
            ref var hits = ref s.Context->CastHits;
            bool ignoreDynamic = s.Props->ShouldIgnoreDynamicBodies;
            int w = 0;
            for (int i = 0; i < hits.Length; i++)
            {
                var h = hits.Ptr[i];
                if (h.Body == s.Self) continue;
                if (M.Dot(h.Normal, castDir) >= -CharacterConstants.DotProductSimilarityEpsilon) continue;
                if (ignoreDynamic && world.IsDynamic(h.Body)) continue;
                if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                hits.Ptr[w++] = h;
            }
            hits.Length = w;
            if (w == 0) return false;
            CharacterQueries.SortCastHits(ref hits);
            var closest = hits.Ptr[0];

            distance = probeLength * closest.Fraction;
            if (s.Props->EnhancedGroundPrecision && closest.Fraction <= 0f)
                distance = RefineGroundDistance(ref world, ref s, closest);

            groundHit = BasicHit.From(closest);
            bool grounded = rules.IsGroundedOnHit(ref world, ref s, groundHit, GroundingEvaluation.GroundProbing);
            if (!grounded && w > 1)
            {
                for (int i = 1; i < hits.Length; i++)
                {
                    var h = hits.Ptr[i];
                    if (h.Body == closest.Body && h.SubKey == closest.SubKey) continue;
                    float hd = probeLength * h.Fraction;
                    float diff = hd - distance;
                    if (diff * diff > CharacterConstants.GroundedHitDistanceToleranceSq) break;
                    var bh = BasicHit.From(h);
                    if (rules.IsGroundedOnHit(ref world, ref s, bh, GroundingEvaluation.GroundProbing))
                    {
                        grounded = true;
                        groundHit = bh;
                        distance = hd;
                        break;
                    }
                }
            }
            return grounded;
        }

        static float RefineGroundDistance<W>(ref W world, ref CharacterStep s, in CastHit hit) where W : struct, ICharacterWorld
        {
            if (!world.BodyDistance(ref s, hit.Body, out float d, out var n))
                return 0f;
            var down = -s.State->GroundingUp;
            if (M.Dot(-n, down) > 0f)
            {
                float angle = CharacterMath.AngleRadians(-n, down);
                float c = M.Sin(M.Pi * 0.5f - angle);
                if (c > CharacterConstants.Epsilon) d /= c;
            }
            return M.Clamp(d, 0f, CharacterConstants.CollisionOffset);
        }

        public static void PreventGroundingFromFutureSlopeChange<R, W>(ref R rules, ref W world, ref CharacterStep s, in StepParams p, float verticalOffset = 0.05f, float downDetectionDepth = 0.05f, float secondaryNoGroundingCheckDistance = 0.25f) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            if (!b.IsGrounded) return;
            if (!(p.PreventGroundingWhenMovingTowardsNoGrounding || p.HasMaxDownwardSlopeChangeAngle)) return;
            ProbeFutureSlope(ref rules, ref world, ref s, p, verticalOffset, downDetectionDepth, secondaryNoGroundingCheckDistance, p.HasMaxDownwardSlopeChangeAngle, out bool towardNoGrounding, out bool found, out float angle);
            if ((p.PreventGroundingWhenMovingTowardsNoGrounding && towardNoGrounding)
                || (p.HasMaxDownwardSlopeChangeAngle && found && angle / M.DegToRad < -p.MaxDownwardSlopeChangeAngle))
                b.IsGrounded = false;
        }

        public static void DetectFutureSlopeChange<R, W>(ref R rules, ref W world, ref CharacterStep s, in StepParams p, float verticalOffset, float downDepth, float secondaryDistance, out bool towardNoGrounding, out bool found, out float angle) where R : struct, ICharacterRules where W : struct, ICharacterWorld =>
            ProbeFutureSlope(ref rules, ref world, ref s, p, verticalOffset, downDepth, secondaryDistance, true, out towardNoGrounding, out found, out angle);

        static void ProbeFutureSlope<R, W>(ref R rules, ref W world, ref CharacterStep s, in StepParams p, float verticalOffset, float downDepth, float secondaryDistance, bool measureAngle, out bool towardNoGrounding, out bool found, out float angle) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            towardNoGrounding = false;
            found = false;
            angle = 0f;
            ref var b = ref *s.State;
            var groundN = b.GroundHit.Normal;
            if (!CharacterDefaults.IsGroundedOnSlopeNormal(ref s, groundN)) return;
            var up = b.GroundingUp;
            float depth = p.StepHandling ? M.Max(p.MaxStepHeight, downDepth) + verticalOffset : downDepth + verticalOffset;
            var move = b.RelativeVelocity * s.Dt;
            float rayLen = M.Length(move);
            if (rayLen <= CharacterConstants.Epsilon) return;
            var velDir = M.NormalizeSafe(move);
            var start = b.GroundHit.Position + up * verticalOffset;

            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, start, velDir, rayLen, out var r, out _))
            {
                found = true;
                if (measureAngle) angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                return;
            }
            var end = start + velDir * rayLen;
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, end, -up, depth, out r, out _))
            {
                found = true;
                if (measureAngle) angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                if (!CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = true;
            }
            else
                towardNoGrounding = true;

            if (!towardNoGrounding) return;
            var s2 = end + velDir * secondaryDistance;
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, s2, -up, depth, out r, out _))
            {
                if (!found)
                {
                    found = true;
                    if (measureAngle) angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                }
                if (CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = false;
            }
            else if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, s2 - up * depth, -velDir, rayLen + secondaryDistance, out r, out _))
            {
                found = true;
                if (measureAngle) angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                if (CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = false;
            }
        }
    }
}
