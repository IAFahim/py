namespace Py.Character
{
    public static unsafe class CharacterQueries
    {
        public static int CastAll(ref CharacterStep s, Pose from, V3 direction, float length)
        {
            ref var self = ref s.SelfBody;
            var input = new CastInput(self.Shape, from, direction * length, self.Filter, s.Self);
            var c = new AllCollector<CastHit>(1f, s.Context->CastHits);
            s.World->CastShape(input, ref c);
            s.Context->CastHits = c.Hits;
            return c.Hits.Length;
        }

        public static int DistanceAll(ref CharacterStep s, Pose pose, float maxDistance)
        {
            ref var self = ref s.SelfBody;
            var input = new DistanceInput(self.Shape, pose, maxDistance, self.Filter, s.Self);
            var c = new AllCollector<DistanceHit>(maxDistance, s.Context->DistanceHits);
            s.World->Distance(input, ref c);
            s.Context->DistanceHits = c.Hits;
            return c.Hits.Length;
        }

        public static bool RaycastClosest<R>(ref R rules, ref CharacterStep s, V3 start, V3 direction, float length, out RayHit hit, out float distance) where R : struct, ICharacterRules
        {
            hit = default;
            distance = 0f;
            if (length <= 0f) return false;
            ref var self = ref s.SelfBody;
            var input = new RayInput(start, start + direction * length, self.Filter, s.Self);
            var c = new AllCollector<RayHit>(1f, s.Context->RayHits);
            s.World->CastRay(input, ref c);
            s.Context->RayHits = c.Hits;
            bool found = false;
            for (int i = 0; i < c.Hits.Length; i++)
            {
                ref var h = ref c.Hits.Ptr[i];
                if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                if (!found || Before(h.Fraction, h.Body, h.SubKey, hit.Fraction, hit.Body, hit.SubKey))
                {
                    hit = h;
                    found = true;
                }
            }
            if (found) distance = hit.Fraction * length;
            return found;
        }

        public static bool FilterForMove<R>(ref R rules, ref CharacterStep s, V3 castDirection, int ignoredBody, bool checkOverlaps, out CastHit closest, out bool foundAnyOverlaps) where R : struct, ICharacterRules
        {
            closest = default;
            foundAnyOverlaps = false;
            bool found = false;
            float closestDot = 0f;
            bool ignoreDynamic = s.Props->ShouldIgnoreDynamicBodies;
            ref var hits = ref s.Context->CastHits;
            for (int i = hits.Length - 1; i >= 0; i--)
            {
                ref var h = ref hits.Ptr[i];
                if (h.Body == ignoredBody || h.Body == s.Self) continue;
                if (!rules.CanCollideWithHit(ref s, BasicHit.From(h))) continue;
                bool dynamic = BodyMath.IsDynamic(*s.World, h.Body);
                if (checkOverlaps && (h.Fraction <= 0f || (ignoreDynamic && dynamic))) foundAnyOverlaps = true;
                if (ignoreDynamic && dynamic) continue;
                float d = M.Dot(h.Normal, castDirection);
                if (d >= -CharacterConstants.DotProductSimilarityEpsilon) continue;
                if (!found || h.Fraction < closest.Fraction || (h.Fraction == closest.Fraction && (d < closestDot || (d == closestDot && Before(0f, h.Body, h.SubKey, 0f, closest.Body, closest.SubKey)))))
                {
                    closest = h;
                    closestDot = d;
                    found = true;
                }
            }
            return found;
        }

        public static bool CastClosestObstruction<R>(ref R rules, ref CharacterStep s, Pose from, V3 direction, float length, int ignoredBody, out CastHit hit, out float distance) where R : struct, ICharacterRules
        {
            hit = default;
            distance = 0f;
            if (length <= 0f) return false;
            CastAll(ref s, from, direction, length);
            if (!FilterForMove(ref rules, ref s, direction, ignoredBody, false, out hit, out _)) return false;
            distance = hit.Fraction * length;
            return true;
        }

        public static void SortCastHits(ref Buf<CastHit> hits)
        {
            for (int i = 1; i < hits.Length; i++)
            {
                var h = hits.Ptr[i];
                int j = i - 1;
                while (j >= 0 && Before(h.Fraction, h.Body, h.SubKey, hits.Ptr[j].Fraction, hits.Ptr[j].Body, hits.Ptr[j].SubKey))
                {
                    hits.Ptr[j + 1] = hits.Ptr[j];
                    j--;
                }
                hits.Ptr[j + 1] = h;
            }
        }

        internal static bool Before(float fa, int ba, int ka, float fb, int bb, int kb)
        {
            if (fa != fb) return fa < fb;
            if (ba != bb) return ba < bb;
            return ka < kb;
        }
    }
}
