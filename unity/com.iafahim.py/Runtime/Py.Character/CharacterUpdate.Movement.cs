namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        public static void MovementAndDecollisions<R, W>(ref R rules, ref W world, ref CharacterStep s) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            var origDir = M.NormalizeSafe(s.State->RelativeVelocity);
            bool confirmedNoOverlaps = MoveWithCollisions(ref rules, ref world, ref s, origDir);
            if (s.Props->DecollideFromOverlaps && !confirmedNoOverlaps)
                SolveOverlaps(ref rules, ref world, ref s, origDir);
            if (s.Context->Hits.Length > 0)
                ProcessCharacterHitDynamics(ref rules, ref world, ref s, origDir);
        }

        public static bool MoveWithCollisions<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 origDir) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            ref var ctx = ref *s.Context;
            bool confirmedNoOverlaps = false;
            if (!props.DetectMovementCollisions)
            {
                b.Pose.pos += b.RelativeVelocity * s.Dt;
                return false;
            }

            if (b.IsGrounded)
                CharacterMath.ProjectVelocityOnGrounding(ref b.RelativeVelocity, b.GroundHit.Normal, b.GroundingUp);

            float remaining = M.Length(b.RelativeVelocity) * s.Dt;
            var dir = M.NormalizeSafe(b.RelativeVelocity);

            if (props.ProjectVelocityOnInitialOverlaps)
                ProjectOnInitialOverlaps(ref rules, ref world, ref s, ref dir, ref remaining, origDir);

            int iterations = 0;
            while (iterations < props.MaxContinuousCollisionsIterations && remaining > 0f)
            {
                float castLen = remaining + CharacterConstants.CollisionOffset;
                CharacterQueries.CastAll(ref world, ref s, b.Pose, dir, castLen);
                bool found = CharacterQueries.FilterForMove(ref rules, ref world, ref s, dir, CharacterConstants.None, true, out var closest, out bool anyOverlaps);
                confirmedNoOverlaps = !anyOverlaps;
                if (found)
                {
                    float hitDist = M.Max(0f, castLen * closest.Fraction - CharacterConstants.CollisionOffset);
                    var bh = BasicHit.From(closest);
                    bool grounded = props.EvaluateGrounding && rules.IsGroundedOnHit(ref world, ref s, bh, GroundingEvaluation.MovementHit);
                    var ch = CharacterHit.Create(bh, b.IsGrounded, grounded, b.RelativeVelocity);
                    rules.OnMovementHit(ref world, ref s, ref ch, ref dir, ref remaining, origDir, hitDist);
                    ch.CharacterVelocityAfterHit = b.RelativeVelocity;
                    ctx.Hits.Add(ch);
                }
                else
                {
                    b.Pose.pos += dir * remaining;
                    remaining = 0f;
                }
                iterations++;
            }

            if (remaining > 0f)
            {
                if (props.KillVelocityWhenExceedMaxIterations) b.RelativeVelocity = default;
                if (!props.DiscardMovementWhenExceedMaxIterations) b.Pose.pos += dir * remaining;
            }
            return confirmedNoOverlaps;
        }

        static void ProjectOnInitialOverlaps<R, W>(ref R rules, ref W world, ref CharacterStep s, ref V3 dir, ref float remaining, V3 origDir) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var props = ref *s.Props;
            int n = CharacterQueries.DistanceAll(ref world, ref s, b.Pose, 0f);
            SortDistanceHits(ref s.Context->DistanceHits);
            bool ignoreDynamic = props.ShouldIgnoreDynamicBodies;
            for (int i = 0; i < s.Context->DistanceHits.Length; i++)
            {
                var o = s.Context->DistanceHits.Ptr[i];
                if (o.Body == s.Self) continue;
                var bh = BasicHit.From(o);
                if (!rules.CanCollideWithHit(ref s, bh)) continue;
                if (ignoreDynamic && world.IsDynamic(o.Body)) continue;
                if (M.Dot(o.Normal, b.RelativeVelocity) >= CharacterConstants.DotProductSimilarityEpsilon) continue;
                bool grounded = props.EvaluateGrounding && rules.IsGroundedOnHit(ref world, ref s, bh, GroundingEvaluation.InitialOverlaps);
                var ph = ProjectionHit.Create(bh, grounded);
                ref var proj = ref s.Context->ProjectionHits;
                bool duplicate = proj.Length > 0 && proj.Ptr[proj.Length - 1].Hit.Body == bh.Body && proj.Ptr[proj.Length - 1].Hit.SubKey == bh.SubKey;
                if (!duplicate) proj.Add(ph);
                var ch = CharacterHit.Create(bh, b.IsGrounded, grounded, b.RelativeVelocity);
                rules.OnMovementHit(ref world, ref s, ref ch, ref dir, ref remaining, origDir, 0f);
                ch.CharacterVelocityAfterHit = b.RelativeVelocity;
                s.Context->Hits.Add(ch);
            }
        }

        static void SortDistanceHits(ref Buf<DistanceHit> hits)
        {
            for (int i = 1; i < hits.Length; i++)
            {
                var h = hits.Ptr[i];
                int j = i - 1;
                while (j >= 0 && CharacterQueries.Before(h.Distance, h.Body, h.SubKey, hits.Ptr[j].Distance, hits.Ptr[j].Body, hits.Ptr[j].SubKey))
                {
                    hits.Ptr[j + 1] = hits.Ptr[j];
                    j--;
                }
                hits.Ptr[j + 1] = h;
            }
        }

        static bool MorePenetrating(in DistanceHit a, in DistanceHit b) => CharacterQueries.Before(a.Distance, a.Body, a.SubKey, b.Distance, b.Body, b.SubKey);

        public static void SolveOverlaps<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 origVelDir) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var props = ref *s.Props;
            ref var ctx = ref *s.Context;
            ctx.Processed.Clear();
            for (int it = 0; it < props.MaxOverlapDecollisionIterations; it++)
            {
                CharacterQueries.DistanceAll(ref world, ref s, s.State->Pose, 0f);
                ref var all = ref ctx.DistanceHits;
                bool hasPen = false, hasDyn = false, hasNonDyn = false;
                DistanceHit mostPen = default, mostPenNonDyn = default;
                int w = 0;
                for (int i = 0; i < all.Length; i++)
                {
                    var h = all.Ptr[i];
                    if (h.Body == s.Self) continue;
                    if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                    bool dyn = world.IsDynamic(h.Body);
                    if (!hasPen || MorePenetrating(h, mostPen)) { mostPen = h; hasPen = true; }
                    if (dyn)
                    {
                        hasDyn = true;
                        all.Ptr[w++] = h;
                    }
                    else if (!hasNonDyn || MorePenetrating(h, mostPenNonDyn))
                    {
                        mostPenNonDyn = h;
                        hasNonDyn = true;
                    }
                }
                all.Length = w;
                SortDistanceHits(ref all);

                if (props.SimulateDynamicBody)
                {
                    bool has = false;
                    bool decolGrounded = false;
                    DistanceHit decol = default;
                    if (hasNonDyn && mostPenNonDyn.Distance < 0f)
                    {
                        decol = mostPenNonDyn;
                        has = true;
                        decolGrounded = props.EvaluateGrounding && rules.IsGroundedOnHit(ref world, ref s, BasicHit.From(decol), GroundingEvaluation.OverlapDecollision);
                    }
                    for (int i = 0; i < all.Length; i++)
                    {
                        var h = all.Ptr[i];
                        if (h.Body == mostPen.Body && h.SubKey == mostPen.SubKey)
                        {
                            decol = h;
                            has = true;
                            decolGrounded = props.EvaluateGrounding && rules.IsGroundedOnHit(ref world, ref s, BasicHit.From(h), GroundingEvaluation.OverlapDecollision);
                        }
                    }
                    if (!has) break;
                    DecollideFromHit(ref rules, ref world, ref s, BasicHit.From(decol), -decol.Distance, origVelDir, decolGrounded, true, true, world.IsDynamic(decol.Body));
                }
                else
                {
                    bool nonDynPen = hasNonDyn && mostPenNonDyn.Distance < 0f;
                    bool last = !nonDynPen || it == props.MaxOverlapDecollisionIterations - 1;
                    if (last && hasDyn)
                    {
                        for (int i = 0; i < all.Length; i++)
                        {
                            var h = all.Ptr[i];
                            var bh = BasicHit.From(h);
                            var v = s.State->RelativeVelocity;
                            ctx.Hits.Add(CharacterHit.Create(bh, s.State->IsGrounded, false, v));
                            if (!Contains(ref ctx.Processed, h.Body))
                            {
                                ctx.Processed.Add(h.Body);
                                ctx.Deferred.Add(new DeferredImpulse { Body = h.Body, Displacement = h.Normal * h.Distance });
                            }
                        }
                    }
                    if (nonDynPen)
                    {
                        var bh = BasicHit.From(mostPenNonDyn);
                        bool g = props.EvaluateGrounding && rules.IsGroundedOnHit(ref world, ref s, bh, GroundingEvaluation.OverlapDecollision);
                        DecollideFromHit(ref rules, ref world, ref s, bh, -mostPenNonDyn.Distance, origVelDir, g, true, true, false);
                    }
                    else break;
                }
            }
        }

        static bool Contains(ref Buf<int> list, int v)
        {
            for (int i = 0; i < list.Length; i++)
                if (list.Ptr[i] == v) return true;
            return false;
        }

        public static void DecollideFromHit<R, W>(ref R rules, ref W world, ref CharacterStep s, in BasicHit hit, float decolDistance, V3 origVelDir, bool hitGrounded, bool addToHits, bool projectVelocity, bool hitIsDynamic) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var ctx = ref *s.Context;
            var up = b.GroundingUp;
            var n = hit.Normal;
            var dirDecol = n;
            var vecDecol = n * decolDistance;
            float maxLen = CharacterConstants.DefaultReverseProjectionMaxLengthRatio * decolDistance;
            if (hitGrounded && M.Dot(up, n) > CharacterConstants.MinDotRatioForVerticalDecollision)
            {
                dirDecol = up;
                vecDecol = CharacterMath.ReverseProjectOnVector(n * decolDistance, up, maxLen);
            }
            else if (b.IsGrounded && !hitIsDynamic)
            {
                dirDecol = M.NormalizeSafe(M.ProjectOnPlane(n, b.GroundHit.Normal));
                vecDecol = CharacterMath.ReverseProjectOnVector(n * decolDistance, dirDecol, maxLen);
            }

            if (s.Props->SimulateDynamicBody && hitIsDynamic)
            {
                CharacterQueries.CastAll(ref world, ref s, b.Pose, dirDecol, decolDistance);
                bool blocked = false;
                CastHit c = default;
                float cd = 0f;
                ref var hits = ref ctx.CastHits;
                for (int i = 0; i < hits.Length; i++)
                {
                    ref var h = ref hits.Ptr[i];
                    if (h.Body == s.Self || world.IsDynamic(h.Body)) continue;
                    if (M.Dot(h.Normal, dirDecol) >= -CharacterConstants.DotProductSimilarityEpsilon) continue;
                    if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                    if (!blocked || CharacterQueries.Before(h.Fraction, h.Body, h.SubKey, c.Fraction, c.Body, c.SubKey))
                    {
                        c = h;
                        blocked = true;
                    }
                }
                if (blocked) cd = c.Fraction * decolDistance;
                if (blocked && c.Body != hit.Body)
                {
                    b.Pose.pos += dirDecol * cd;
                    if (!Contains(ref ctx.Processed, hit.Body))
                    {
                        ctx.Processed.Add(hit.Body);
                        ctx.Deferred.Add(new DeferredImpulse { Body = hit.Body, Displacement = -n * (decolDistance - cd) });
                    }
                }
                else
                    b.Pose.pos += vecDecol;
            }
            else
                b.Pose.pos += vecDecol;

            if (addToHits || projectVelocity)
            {
                ctx.ProjectionHits.Add(ProjectionHit.Create(hit, hitGrounded));
                var before = b.RelativeVelocity;
                if (projectVelocity && M.Dot(b.RelativeVelocity, n) < 0f)
                {
                    bool g = b.IsGrounded;
                    var gh = b.GroundHit;
                    rules.ProjectVelocityOnHits(ref s, ref b.RelativeVelocity, ref g, ref gh, origVelDir);
                    b.IsGrounded = g;
                    b.GroundHit = gh;
                }
                if (addToHits)
                {
                    var ch = CharacterHit.Create(hit, b.IsGrounded, hitGrounded, before);
                    ch.CharacterVelocityAfterHit = b.RelativeVelocity;
                    ctx.Hits.Add(ch);
                }
            }
        }
    }
}
