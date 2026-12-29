namespace Py.Character
{
    public static unsafe class CharacterDefaults
    {
        public static void UpdateGroundingUp(ref CharacterStep s)
        {
            s.State->GroundingUp = s.State->Pose.rot * V3.Up;
        }

        public static bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit)
        {
            if (hit.Material >= s.MaterialCount) return true;
            return BodyMath.IsCollidable(s.Materials[hit.Material]);
        }

        public static bool IsGroundedOnSlopeNormal(ref CharacterStep s, V3 normal)
        {
            return M.Dot(s.State->GroundingUp, normal) > s.Props->MaxGroundedSlopeDotProduct;
        }

        public static bool ShouldPreventGroundingBasedOnVelocity<W>(ref W world, ref CharacterStep s, in BasicHit hit) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            if (b.WasGroundedBeforeCharacterUpdate) return false;
            var v = b.RelativeVelocity;
            float vn = M.Dot(v, hit.Normal);
            if (vn <= CharacterConstants.DotProductSimilarityEpsilon || M.LengthSq(v) <= CharacterConstants.MinVelocityLengthSqForGroundingIgnoreCheck) return false;
            if (world.BodyComponents(hit.Body, out var xf, out var bv, out var bm))
            {
                var groundVelocity = BodyMath.PointVelocity(bv, bm, xf, hit.Position);
                return vn > M.Dot(groundVelocity, hit.Normal);
            }
            return true;
        }

        public static bool IsGroundedOnHit<R, W>(ref R rules, ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation, in StepParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            if (ShouldPreventGroundingBasedOnVelocity(ref world, ref s, hit)) return false;
            float d = M.Dot(s.State->GroundingUp, hit.Normal);
            if (d > s.Props->MaxGroundedSlopeDotProduct) return true;
            if (p.StepHandling && p.MaxStepHeight > 0f && d > CharacterConstants.DotProductSimilarityEpsilon
                && (evaluation == GroundingEvaluation.GroundProbing || evaluation == GroundingEvaluation.StepUpHit)
                && !world.IsDynamic(hit.Body))
                return IsGroundedOnSteps(ref rules, ref world, ref s, hit, p);
            return false;
        }

        public static bool IsGroundedOnSteps<R, W>(ref R rules, ref W world, ref CharacterStep s, in BasicHit hit, in StepParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            var up = s.State->GroundingUp;
            float maxH = p.MaxStepHeight;
            float extra = p.ExtraStepChecksDistance;
            const float off = CharacterConstants.StepGroundingDetectionHorizontalOffset;
            var back = M.NormalizeSafe(M.ProjectOnPlane(hit.Normal, up));

            bool backGrounded = false;
            float backDist = 0f;
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, hit.Position + back * off, -up, maxH, out var r, out float rd) && rd > 0f)
            {
                backDist = rd;
                backGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
            }
            else if (extra > off && CharacterQueries.RaycastClosest(ref rules, ref world, ref s, hit.Position + back * extra, -up, maxH, out r, out rd) && rd > 0f)
            {
                backDist = rd;
                backGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
            }
            if (!backGrounded) return false;

            bool forwardGrounded = false;
            float forwardHeight = maxH - backDist;
            var fStart = hit.Position + up * forwardHeight;
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, fStart, -back, off, out r, out rd) && rd > 0f)
                forwardGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
            if (!forwardGrounded && CharacterQueries.RaycastClosest(ref rules, ref world, ref s, fStart - back * off, -up, forwardHeight, out r, out _))
                forwardGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
            if (!forwardGrounded && extra > off)
            {
                if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, fStart, -back, extra, out r, out rd) && rd > 0f)
                    forwardGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
                if (!forwardGrounded && CharacterQueries.RaycastClosest(ref rules, ref world, ref s, fStart - back * extra, -up, forwardHeight, out r, out _))
                    forwardGrounded = IsGroundedOnSlopeNormal(ref s, r.Normal);
            }
            return forwardGrounded;
        }

        public static void ProjectVelocityOnHits(ref CharacterStep s, ref V3 v, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection, in StepParams p)
        {
            ref var hits = ref s.Context->ProjectionHits;
            if (M.LengthSq(v) <= 0f || M.LengthSq(originalDirection) <= 0f || hits.Length == 0) return;
            var up = s.State->GroundingUp;
            var first = hits.Ptr[hits.Length - 1];
            var vdir = M.NormalizeSafe(v);
            if (M.Dot(vdir, first.Hit.Normal) >= 0f) return;

            if (grounded)
            {
                if (first.IsGroundedOnHit)
                    v = CharacterMath.ReorientVectorOnPlaneAlongDirection(v, first.Hit.Normal, up);
                else if (p.ConstrainVelocityToGroundPlane)
                    v = CharacterMath.ProjectOnVector(v, M.NormalizeSafe(M.Cross(groundHit.Normal, first.Hit.Normal)));
                else
                    v = M.ProjectOnPlane(v, first.Hit.Normal);
            }
            else
            {
                if (first.IsGroundedOnHit)
                {
                    v = M.ProjectOnPlane(v, up);
                    v = CharacterMath.ReorientVectorOnPlaneAlongDirection(v, first.Hit.Normal, up);
                }
                else
                    v = M.ProjectOnPlane(v, first.Hit.Normal);
            }

            if ((first.IsGroundedOnHit || !p.ConstrainVelocityToGroundPlane) && first.Hit.Body >= 0 && M.Dot(up, first.Hit.Normal) > CharacterConstants.DotProductSimilarityEpsilon)
            {
                grounded = first.IsGroundedOnHit;
                groundHit = first.Hit;
            }

            var virtualNormal = grounded ? M.NormalizeSafe(M.ProjectOnPlane(originalDirection, up)) : originalDirection;
            int count = hits.Length;
            for (int si = -1; si < count - 1; si++)
            {
                if (M.LengthSq(v) <= CharacterConstants.Epsilon) break;
                var secondNormal = si < 0 ? virtualNormal : hits.Ptr[si].Hit.Normal;
                bool secondGrounded = si >= 0 && hits.Ptr[si].IsGroundedOnHit;
                if (M.Dot(first.Hit.Normal, secondNormal) > CharacterConstants.SamePlaneDot) continue;
                vdir = M.NormalizeSafe(v);
                if (M.Dot(vdir, secondNormal) > -CharacterConstants.DotProductSimilarityEpsilon) continue;

                v = M.ProjectOnPlane(v, secondNormal);
                vdir = M.NormalizeSafe(v);
                if (M.Dot(vdir, first.Hit.Normal) > -CharacterConstants.DotProductSimilarityEpsilon) continue;

                if (grounded && !first.IsGroundedOnHit && !secondGrounded)
                {
                    v = default;
                    break;
                }
                var crease = M.NormalizeSafe(M.Cross(first.Hit.Normal, secondNormal));
                if (secondGrounded) v = CharacterMath.ReorientVectorOnPlaneAlongDirection(v, secondNormal, up);
                v = CharacterMath.ProjectOnVector(v, crease);

                vdir = M.NormalizeSafe(v);
                bool stopped = false;
                for (int ti = -1; ti < count - 1; ti++)
                {
                    var thirdNormal = ti < 0 ? virtualNormal : hits.Ptr[ti].Hit.Normal;
                    if (M.Dot(thirdNormal, first.Hit.Normal) > CharacterConstants.SamePlaneDot || M.Dot(thirdNormal, secondNormal) > CharacterConstants.SamePlaneDot) continue;
                    if (M.Dot(vdir, thirdNormal) < -CharacterConstants.DotProductSimilarityEpsilon)
                    {
                        v = default;
                        stopped = true;
                        break;
                    }
                }
                if (stopped) break;
            }
        }

        public static void OnMovementHit<R, W>(ref R rules, ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 direction, ref float remainingDistance, V3 originalDirection, float hitDistance, in StepParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            bool steppedUp = false;
            if (p.StepHandling && !hit.IsGroundedOnHit && M.Dot(M.NormalizeSafe(b.RelativeVelocity), b.GroundingUp) > CharacterConstants.MinVelocityDotRatioWithGroundingUpForSteppingUpHits)
                steppedUp = CheckForSteppingUpHit(ref rules, ref world, ref s, ref hit, ref direction, ref remainingDistance, hitDistance, p);

            s.Context->ProjectionHits.Add(ProjectionHit.Create(hit.Hit, hit.IsGroundedOnHit));

            if (!steppedUp)
            {
                b.Pose.pos += direction * hitDistance;
                remainingDistance -= hitDistance;
                var before = b.RelativeVelocity;
                bool g = b.IsGrounded;
                var gh = b.GroundHit;
                rules.ProjectVelocityOnHits(ref s, ref b.RelativeVelocity, ref g, ref gh, originalDirection);
                b.IsGrounded = g;
                b.GroundHit = gh;
                float beforeLen = M.Length(before);
                remainingDistance = beforeLen <= CharacterConstants.Epsilon ? 0f : remainingDistance * (M.Length(b.RelativeVelocity) / beforeLen);
                direction = M.NormalizeSafe(b.RelativeVelocity);
            }
        }

        public static bool CheckForSteppingUpHit<R, W>(ref R rules, ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 direction, ref float remainingDistance, float hitDistance, in StepParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            if (!(s.Props->EvaluateGrounding && p.StepHandling && !hit.IsGroundedOnHit && p.MaxStepHeight > 0f && !world.IsDynamic(hit.Hit.Body))) return false;
            var up = b.GroundingUp;
            float maxH = p.MaxStepHeight;
            const float off = CharacterConstants.CollisionOffset;

            float upDist = maxH;
            if (CharacterQueries.CastClosestObstruction(ref rules, ref world, ref s, b.Pose, up, maxH, CharacterConstants.None, out _, out float ud))
                upDist = M.Max(0f, ud - off);
            if (upDist <= 0f) return false;
            var startF = b.Pose.pos + up * upDist;

            float distOverStep = M.Length(CharacterMath.ProjectOnVector(direction * (remainingDistance - hitDistance), hit.Hit.Normal));
            var endF = startF + direction * (remainingDistance + off);
            if (distOverStep < CharacterConstants.MinStepForwardProbe) endF += -hit.Hit.Normal * (CharacterConstants.MinStepForwardProbe - distOverStep);
            var fwdVec = endF - startF;
            float fwdLen = M.Length(fwdVec);
            var fwdDir = M.NormalizeSafe(fwdVec);
            float fwdDist = fwdLen;
            if (CharacterQueries.CastClosestObstruction(ref rules, ref world, ref s, new Pose(b.Pose.rot, startF), fwdDir, fwdLen, CharacterConstants.None, out _, out float fd))
                fwdDist = M.Max(0f, fd - off);
            if (fwdDist <= 0f) return false;
            var startD = startF + fwdDir * fwdDist;

            if (!CharacterQueries.CastClosestObstruction(ref rules, ref world, ref s, new Pose(b.Pose.rot, startD), -up, upDist, CharacterConstants.None, out var d, out float dd) || dd <= 0f) return false;
            var stepHit = BasicHit.From(d);
            if (b.IsGrounded && b.GroundHit.IsValid && M.Dot(stepHit.Position - b.GroundHit.Position, up) >= maxH) return false;
            if (!rules.IsGroundedOnHit(ref world, ref s, stepHit, GroundingEvaluation.StepUpHit)) return false;
            float hitHeight = upDist - dd;
            float stepped = M.Max(0f, hitHeight + off);

            if (p.CharacterWidthForStepGroundingCheck > 0f)
            {
                var slopeDir = -M.NormalizeSafe(M.Cross(M.Cross(up, stepHit.Normal), stepHit.Normal));
                if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, stepHit.Position + up * off + slopeDir * off, -up, maxH, out var r, out _))
                    stepped += M.Tan(CharacterMath.AngleRadians(up, r.Normal)) * p.CharacterWidthForStepGroundingCheck * 0.5f;
            }
            if (stepped >= maxH) return false;

            b.Pose.pos += up * hitHeight + fwdDir * fwdDist;
            b.IsGrounded = true;
            b.GroundHit = stepHit;
            var before = b.RelativeVelocity;
            b.RelativeVelocity = M.ProjectOnPlane(b.RelativeVelocity, up);
            direction = M.NormalizeSafe(b.RelativeVelocity);
            remainingDistance -= fwdDist;
            hit = CharacterHit.Create(stepHit, true, true, before);
            hit.CharacterVelocityAfterHit = b.RelativeVelocity;
            return true;
        }
    }
}
