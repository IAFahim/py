namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        public static void UpdateCharacter<R>(ref R rules, ref CharacterStep s) where R : struct, ICharacterRules
        {
            var steps = rules.Steps;
            Initialize(ref rules, ref s, s.Dt);
            ParentMovement(ref rules, ref s, s.State->WasGroundedBeforeCharacterUpdate);
            ApplyRotationFromParent(ref s);
            Grounding(ref rules, ref s);
            rules.ControlVelocity(ref s);
            ApplyExternalAcceleration(ref s);
            PreventGroundingFromFutureSlopeChange(ref rules, ref s, steps);
            GroundPushing(ref rules, ref s, rules.Gravity(ref s), 1f);
            MovementAndDecollisions(ref rules, ref s);
            MovingPlatformDetection(ref s);
            ParentMomentum(ref s);
            ProcessStatefulHits(ref s);
            RecordDeferred(ref s);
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

        public static void Initialize<R>(ref R rules, ref CharacterStep s, float dt) where R : struct, ICharacterRules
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

        public static void Grounding<R>(ref R rules, ref CharacterStep s) where R : struct, ICharacterRules
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            if (!props.EvaluateGrounding) return;
            float probe = props.SnapToGround && b.WasGroundedBeforeCharacterUpdate ? props.GroundSnappingDistance : CharacterConstants.DefaultGroundProbeLength;
            bool grounded = GroundDetection(ref rules, ref s, probe, out var groundHit, out float distance);

            if (grounded && props.SnapToGround)
            {
                b.Pose.pos -= b.GroundingUp * distance;
                b.Pose.pos += b.GroundingUp * CharacterConstants.CollisionOffset;
            }

            var finalHit = groundHit;
            if (grounded)
            {
                s.Context->ProjectionHits.Add(ProjectionHit.Create(groundHit, true));
                bool tmpGrounded = b.WasGroundedBeforeCharacterUpdate;
                var tmpGroundHit = groundHit;
                var before = b.RelativeVelocity;
                rules.ProjectVelocityOnHits(ref s, ref b.RelativeVelocity, ref tmpGrounded, ref tmpGroundHit, M.NormalizeSafe(before));
                var hit = CharacterHit.Create(groundHit, b.WasGroundedBeforeCharacterUpdate, true, before);
                hit.CharacterVelocityAfterHit = b.RelativeVelocity;
                s.Context->Hits.Add(hit);
                finalHit = tmpGroundHit;
            }
            b.IsGrounded = grounded;
            b.GroundHit = finalHit;
        }

        public static bool GroundDetection<R>(ref R rules, ref CharacterStep s, float probeLength, out BasicHit groundHit, out float distance) where R : struct, ICharacterRules
        {
            groundHit = BasicHit.None;
            distance = 0f;
            ref var b = ref *s.State;
            var castDir = -b.GroundingUp;
            CharacterQueries.CastAll(ref s, b.Pose, castDir, probeLength);
            ref var hits = ref s.Context->CastHits;
            bool ignoreDynamic = s.Props->ShouldIgnoreDynamicBodies;
            int w = 0;
            for (int i = 0; i < hits.Length; i++)
            {
                var h = hits.Ptr[i];
                if (h.Body == s.Self) continue;
                if (M.Dot(h.Normal, castDir) >= -CharacterConstants.DotProductSimilarityEpsilon) continue;
                if (ignoreDynamic && BodyMath.IsDynamic(*s.World, h.Body)) continue;
                if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                hits.Ptr[w++] = h;
            }
            hits.Length = w;
            if (w == 0) return false;
            CharacterQueries.SortCastHits(ref hits);
            var closest = hits.Ptr[0];

            distance = probeLength * closest.Fraction;
            if (s.Props->EnhancedGroundPrecision && closest.Fraction <= 0f)
                distance = RefineGroundDistance(ref s, closest);

            groundHit = BasicHit.From(closest);
            bool grounded = rules.IsGroundedOnHit(ref s, groundHit, GroundingEvaluation.GroundProbing);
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
                    if (rules.IsGroundedOnHit(ref s, bh, GroundingEvaluation.GroundProbing))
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

        static float RefineGroundDistance(ref CharacterStep s, in CastHit hit)
        {
            ref var self = ref s.SelfBody;
            ref var other = ref s.World->Bodies.Ptr[hit.Body];
            if (!Narrow.DistanceShape(s.World->Shapes, self.Shape, s.State->Pose, other.Shape, other.Pose, 1f, out float d, out _, out var n, out _))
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

        public static void PreventGroundingFromFutureSlopeChange<R>(ref R rules, ref CharacterStep s, in StepParams p, float verticalOffset = 0.05f, float downDetectionDepth = 0.05f, float secondaryNoGroundingCheckDistance = 0.25f) where R : struct, ICharacterRules
        {
            ref var b = ref *s.State;
            if (!b.IsGrounded) return;
            if (!(p.PreventGroundingWhenMovingTowardsNoGrounding || p.HasMaxDownwardSlopeChangeAngle)) return;
            DetectFutureSlopeChange(ref rules, ref s, p, verticalOffset, downDetectionDepth, secondaryNoGroundingCheckDistance, out bool towardNoGrounding, out bool found, out float angle);
            if ((p.PreventGroundingWhenMovingTowardsNoGrounding && towardNoGrounding)
                || (p.HasMaxDownwardSlopeChangeAngle && found && angle / M.DegToRad < -p.MaxDownwardSlopeChangeAngle))
                b.IsGrounded = false;
        }

        public static void DetectFutureSlopeChange<R>(ref R rules, ref CharacterStep s, in StepParams p, float verticalOffset, float downDepth, float secondaryDistance, out bool towardNoGrounding, out bool found, out float angle) where R : struct, ICharacterRules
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

            if (CharacterQueries.RaycastClosest(ref rules, ref s, start, velDir, rayLen, out var r, out _))
            {
                found = true;
                angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                return;
            }
            var end = start + velDir * rayLen;
            if (CharacterQueries.RaycastClosest(ref rules, ref s, end, -up, depth, out r, out _))
            {
                found = true;
                angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                if (!CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = true;
            }
            else
                towardNoGrounding = true;

            if (!towardNoGrounding) return;
            var s2 = end + velDir * secondaryDistance;
            if (CharacterQueries.RaycastClosest(ref rules, ref s, s2, -up, depth, out r, out _))
            {
                if (!found)
                {
                    found = true;
                    angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                }
                if (CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = false;
            }
            else if (CharacterQueries.RaycastClosest(ref rules, ref s, s2 - up * depth, -velDir, rayLen + secondaryDistance, out r, out _))
            {
                found = true;
                angle = CharacterMath.CalculateAngleOfHitWithGroundUp(groundN, r.Normal, velDir, up);
                if (CharacterDefaults.IsGroundedOnSlopeNormal(ref s, r.Normal)) towardNoGrounding = false;
            }
        }
    }
}
