namespace Py.Character
{
    public static unsafe class CharacterQueries
    {
        public static int CastAll<W>(ref W world, ref CharacterStep s, in Pose from, V3 direction, float length) where W : struct, ICharacterWorld
        {
            CastInput input;
            input.Start = from;
            input.Shape = s.SelfShape;
            input.Translation = direction * length;
            input.Filter = s.SelfFilter;
            input.IgnoreBody = s.Self;
            var c = new AllCollector<CastHit>(1f, s.Context->CastHits);
            world.CastAll(ref s, input, ref c);
            s.Context->CastHits = c.Hits;
            return c.Hits.Length;
        }

        public static int DistanceAll<W>(ref W world, ref CharacterStep s, in Pose pose, float maxDistance) where W : struct, ICharacterWorld
        {
            DistanceInput input;
            input.Pose = pose;
            input.Shape = s.SelfShape;
            input.MaxDistance = maxDistance;
            input.Filter = s.SelfFilter;
            input.IgnoreBody = s.Self;
            var c = new AllCollector<DistanceHit>(maxDistance, s.Context->DistanceHits);
            world.DistanceAll(ref s, input, ref c);
            s.Context->DistanceHits = c.Hits;
            return c.Hits.Length;
        }

        public static bool RaycastClosest<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 start, V3 direction, float length, out RayHit hit, out float distance) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            hit = default;
            distance = 0f;
            if (length <= 0f) return false;
            var input = new RayInput(start, start + direction * length, s.SelfFilter, s.Self);
            var c = new AllCollector<RayHit>(1f, s.Context->RayHits);
            world.RayAll(ref s, input, ref c);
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

        public static bool FilterForMove<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 castDirection, int ignoredBody, bool checkOverlaps, out CastHit closest, out bool foundAnyOverlaps) where R : struct, ICharacterRules where W : struct, ICharacterWorld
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
                bool dynamic = world.IsDynamic(h.Body);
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

        public static bool CastClosestObstruction<R, W>(ref R rules, ref W world, ref CharacterStep s, in Pose from, V3 direction, float length, int ignoredBody, out CastHit hit, out float distance) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            hit = default;
            distance = 0f;
            if (length <= 0f) return false;
            CastAll(ref world, ref s, from, direction, length);
            if (!FilterForMove(ref rules, ref world, ref s, direction, ignoredBody, false, out hit, out _)) return false;
            distance = hit.Fraction * length;
            return true;
        }

        static void EnsureRegion(ref CharacterStep s, in Aabb need)
        {
            ref var ctx = ref *s.Context;
            if (ctx.HasRegion && Contains(ctx.Region, need)) return;
            ref var b = ref *s.State;
            var reach = new V3(M.Length(b.RelativeVelocity + b.ParentVelocity) * s.Dt + ctx.QueryMargin);
            var lo = need.min - reach;
            var hi = need.max + reach;
            if (ctx.HasRegion)
            {
                lo = M.Min(lo, ctx.Region.min);
                hi = M.Max(hi, ctx.Region.max);
            }
            ctx.Region.min = lo;
            ctx.Region.max = hi;
            ctx.HasRegion = true;
            ctx.RegionGathers++;
            ref var w = ref *s.World;
            ref var grid = ref s.System->Neighbors;
            ctx.Candidates.Clear();
            if (grid.IsCurrent(w))
            {
                GatherStatic(ref s);
                if (!grid.Gather(w, ctx.Region, s.SelfBody.Filter, ref ctx.Candidates))
                {
                    ctx.Candidates.Clear();
                    WorldGather(ref s);
                }
            }
            else WorldGather(ref s);
            CandidateBlocks.Pack(ref ctx.Candidates, ref ctx.CandidateBounds, s.World->Bounds.Ptr, s.Self);
        }

        const float StaticMargin = 0.75f;

        static void GatherStatic(ref CharacterStep s)
        {
            ref var ctx = ref *s.Context;
            ref var w = ref *s.World;
            ref var sys = ref *s.System;
            Body* bodies = w.Bodies.Ptr;
            Aabb* bounds = w.Bounds.Ptr;
            var region = ctx.Region;
            var filter = s.SelfBody.Filter;
            if (sys.StaticKey != w.StaticTreeStamp || sys.StaticSource != bounds)
            {
                var st = new StaticCollector { Bodies = bodies, Bounds = bounds, Box = region, Filter = filter, Found = &s.Context->Candidates };
                w.StaticTree.OverlapPruned(region, ref st);
                return;
            }
            ref var e = ref sys.StaticRegions.Ptr[s.Index];
            int* ids = sys.StaticRegionIds.Ptr + s.Index * CharacterSystem.StaticRegionCapacity;
            if (e.Epoch != sys.StaticEpoch || !Contains(e.Box, region))
            {
                var fat = new Aabb(region.min - new V3(StaticMargin), region.max + new V3(StaticMargin));
                var near = new NearCollector { Bounds = bounds, Box = fat, Ids = ids, Count = 0 };
                w.StaticTree.OverlapPruned(fat, ref near);
                if (near.Count > CharacterSystem.StaticRegionCapacity)
                {
                    e.Epoch = 0;
                    var st = new StaticCollector { Bodies = bodies, Bounds = bounds, Box = region, Filter = filter, Found = &s.Context->Candidates };
                    w.StaticTree.OverlapPruned(region, ref st);
                    return;
                }
                e.Box = fat;
                e.Count = near.Count;
                e.Epoch = sys.StaticEpoch;
            }
            for (int k = 0, c = e.Count; k < c; k++)
            {
                int id = ids[k];
                if (DynamicGrid.Accept(bodies, bounds, id, region, filter)) ctx.Candidates.Add(id);
            }
        }

        struct NearCollector : IBodyCollector
        {
            public Aabb* Bounds;
            public Aabb Box;
            public int* Ids;
            public int Count;

            public bool Add(int body)
            {
                if (!Bounds[body].Overlaps(Box)) return true;
                if (Count < CharacterSystem.StaticRegionCapacity) Ids[Count] = body;
                Count++;
                return true;
            }
        }

        static void WorldGather(ref CharacterStep s)
        {
            ref var ctx = ref *s.Context;
            ctx.Candidates.Clear();
            var c = new WorldCollector { Found = &s.Context->Candidates };
            s.World->OverlapAabb(ctx.Region, s.SelfBody.Filter, ref c);
        }

        struct WorldCollector : IBodyCollector
        {
            public Buf<int>* Found;

            public bool Add(int body)
            {
                Found->Add(body);
                return true;
            }
        }

        struct StaticCollector : IBodyCollector
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Aabb Box;
            public Filter Filter;
            public Buf<int>* Found;

            public bool Add(int body)
            {
                if (DynamicGrid.Accept(Bodies, Bounds, body, Box, Filter)) Found->Add(body);
                return true;
            }
        }

        static bool Contains(in Aabb outer, in Aabb inner) =>
            inner.min.x >= outer.min.x && inner.min.y >= outer.min.y && inner.min.z >= outer.min.z &&
            inner.max.x <= outer.max.x && inner.max.y <= outer.max.y && inner.max.z <= outer.max.z;

        internal static void CastCandidates(ref CharacterStep s, in CastInput input, ref AllCollector<CastHit> c)
        {
            if (s.Context->PlanarCast) CastCandidates<PlanarCasts>(ref s, input, ref c);
            else CastCandidates<SweptCasts>(ref s, input, ref c);
        }

        static void CastCandidates<T>(ref CharacterStep s, in CastInput input, ref AllCollector<CastHit> c) where T : struct, ICastMode
        {
            ref var w = ref *s.World;
            var bb = Aabb.Transform(input.Start, w.Shapes[input.Shape].LocalBounds);
            var swept = Aabb.Union(bb, new Aabb(bb.min + input.Translation, bb.max + input.Translation));
            EnsureRegion(ref s, swept);
            var inflate = bb.Extents * 0.5f;
            var origin = bb.Center;
            var inv = new V3(1f / input.Translation.x, 1f / input.Translation.y, 1f / input.Translation.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            ref var ctx = ref *s.Context;
            ref var cast = ref w.Shapes.Shapes.Ptr[input.Shape];
            bool round = SweepFilter.IsRound(cast.Type);
            var moving = round ? SweepFilter.From(cast, input.Start) : default;
            bool planar = round && default(T).Planar;
            V3 ma = default, mb = default;
            if (planar)
            {
                ma = input.Start.Apply(cast.A);
                mb = cast.Type == ShapeType.Capsule ? input.Start.Apply(cast.B) : ma;
            }
            int n = ctx.Candidates.Length;
            int* bodies = ctx.Candidates.Ptr;
            float* q = ctx.CandidateBounds.Ptr;
            for (int k = 0; k * CandidateBlocks.Lanes < n; k++, q += CandidateBlocks.Stride)
            {
                int mask = CandidateBlocks.RayMask(q, inflate, above, below, inv, 1f) & CandidateBlocks.TailMask(n, k);
                for (int l = 0; mask != 0; l++, mask >>= 1)
                {
                    if ((mask & 1) == 0) continue;
                    int body = bodies[k * CandidateBlocks.Lanes + l];
                    ref var other = ref w.Bodies.Ptr[body];
                    if (round)
                    {
                        ref var target = ref w.Shapes.Shapes.Ptr[other.Shape];
                        if (SweepFilter.IsRound(target.Type) && !SweepFilter.MayHit(moving, input.Translation, SweepFilter.From(target, other.Pose))) continue;
                        if (planar && target.Type == ShapeType.Box)
                        {
                            int r = PlanarBoxCast.Cast(ma, mb, cast.Type == ShapeType.Capsule, cast.Radius, input.Translation, target, other.Pose, 1f, out float pf, out var pp, out var pn);
                            if (r == 0) continue;
                            if (r > 0)
                            {
                                c.Add(new CastHit { Fraction = pf, Position = pp, Normal = pn, Body = body, SubKey = 0, Material = other.Material });
                                continue;
                            }
                        }
                    }
                    if (!Narrow.CastShape(w.Shapes, input.Shape, input.Start, input.Translation, other.Shape, other.Pose, 1f, out float f, out var p, out var nrm, out int sk)) continue;
                    c.Add(new CastHit { Fraction = f, Position = p, Normal = nrm, Body = body, SubKey = sk, Material = w.Shapes.HitMaterial(other.Shape, sk, other.Material) });
                }
            }
        }

        internal static void RayCandidates(ref CharacterStep s, in RayInput input, ref AllCollector<RayHit> c)
        {
            ref var w = ref *s.World;
            var delta = input.End - input.Start;
            EnsureRegion(ref s, new Aabb(M.Min(input.Start, input.End), M.Max(input.Start, input.End)));
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(input.Start, inv);
            var below = Aabb.RayBelow(input.Start, inv);
            ref var ctx = ref *s.Context;
            int n = ctx.Candidates.Length;
            int* bodies = ctx.Candidates.Ptr;
            float* q = ctx.CandidateBounds.Ptr;
            for (int k = 0; k * CandidateBlocks.Lanes < n; k++, q += CandidateBlocks.Stride)
            {
                int mask = CandidateBlocks.RayMask(q, default, above, below, inv, 1f) & CandidateBlocks.TailMask(n, k);
                for (int l = 0; mask != 0; l++, mask >>= 1)
                {
                    if ((mask & 1) == 0) continue;
                    int body = bodies[k * CandidateBlocks.Lanes + l];
                    ref var other = ref w.Bodies.Ptr[body];
                    if (!Narrow.RayShape(w.Shapes, other.Shape, other.Pose, input.Start, delta, 1f, out float f, out var nrm, out int sk)) continue;
                    c.Add(new RayHit { Fraction = f, Position = input.Start + delta * f, Normal = nrm, Body = body, SubKey = sk, Material = w.Shapes.HitMaterial(other.Shape, sk, other.Material) });
                }
            }
        }

        internal static void DistanceCandidates(ref CharacterStep s, in DistanceInput input, ref AllCollector<DistanceHit> c)
        {
            ref var w = ref *s.World;
            var box = Aabb.Transform(input.Pose, w.Shapes[input.Shape].LocalBounds).Expanded(M.Max(input.MaxDistance, 0f));
            EnsureRegion(ref s, box);
            ref var ctx = ref *s.Context;
            int n = ctx.Candidates.Length;
            int* bodies = ctx.Candidates.Ptr;
            float* q = ctx.CandidateBounds.Ptr;
            for (int k = 0; k * CandidateBlocks.Lanes < n; k++, q += CandidateBlocks.Stride)
            {
                int mask = CandidateBlocks.OverlapMask(q, box) & CandidateBlocks.TailMask(n, k);
                for (int l = 0; mask != 0; l++, mask >>= 1)
                {
                    if ((mask & 1) == 0) continue;
                    int body = bodies[k * CandidateBlocks.Lanes + l];
                    ref var other = ref w.Bodies.Ptr[body];
                    if (!Narrow.DistanceShape(w.Shapes, input.Shape, input.Pose, other.Shape, other.Pose, input.MaxDistance, out float d, out var p, out var nrm, out int sk)) continue;
                    c.Add(new DistanceHit { Distance = d, Position = p, Normal = nrm, Body = body, SubKey = sk, Material = w.Shapes.HitMaterial(other.Shape, sk, other.Material) });
                }
            }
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
