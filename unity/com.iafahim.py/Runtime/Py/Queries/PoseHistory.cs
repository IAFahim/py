using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    [Serializable]
    public struct HitboxPose
    {
        public Pose Pose;
        public Filter Filter;
        public int Body;
        public int Shape;
        public ushort Material;
        public ushort Queryable;
    }

    public static unsafe class Hitboxes
    {
        public const int Lanes = 8;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Stride(int width) => (width + Lanes - 1) & ~(Lanes - 1);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Store(float* bounds, int stride, int i, in Aabb b)
        {
            bounds[i] = b.min.x;
            bounds[stride + i] = b.min.y;
            bounds[2 * stride + i] = b.min.z;
            bounds[3 * stride + i] = b.max.x;
            bounds[4 * stride + i] = b.max.y;
            bounds[5 * stride + i] = b.max.z;
        }

        [SkipLocalsInit]
        public static int Gather(Body* bodies, int bodyCount, Shape* shapes, int* tracked, int trackedCount, float* bounds, int stride, HitboxPose* poses)
            => Gather(bodies, bodyCount, shapes, tracked, trackedCount, bounds, stride, poses, null, null);

        [SkipLocalsInit]
        internal static int Gather(Body* bodies, int bodyCount, Shape* shapes, int* tracked, int trackedCount, float* bounds, int stride, HitboxPose* poses, int* trackedGenerations, int* generations)
        {
            int n = 0;
            for (int i = 0; i < trackedCount; i++)
            {
                int id = tracked[i];
                if ((uint)id >= (uint)bodyCount) continue;
                ref var b = ref bodies[id];
                if (!b.IsAlive) continue;
                if (generations != null) generations[n] = trackedGenerations[i];
                ref var p = ref poses[n];
                p.Pose = b.Pose;
                p.Filter = b.Filter;
                p.Body = id;
                p.Shape = b.Shape;
                p.Material = b.Material;
                p.Queryable = (ushort)((b.Mode & Modes.NoQuery) == 0 ? 1 : 0);
                Store(bounds, stride, n, Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds));
                n++;
            }
            return n;
        }

        [SkipLocalsInit]
        public static int Blend(Shape* shapes, int stride, float* boundsA, HitboxPose* posesA, int countA, HitboxPose* posesB, int countB, float t, float* bounds, HitboxPose* poses)
            => Blend(shapes, stride, boundsA, posesA, countA, posesB, countB, t, bounds, poses, null, null);

        [SkipLocalsInit]
        internal static int Blend(Shape* shapes, int stride, float* boundsA, HitboxPose* posesA, int countA, HitboxPose* posesB, int countB, float t, float* bounds, HitboxPose* poses, int* generationsA, int* generationsB)
        {
            int j = 0;
            for (int i = 0; i < countA; i++)
            {
                ref var a = ref posesA[i];
                while (j < countB && posesB[j].Body < a.Body) j++;
                poses[i] = a;
                if (j < countB && posesB[j].Body == a.Body && (generationsA == null || generationsA[i] == generationsB[j]))
                {
                    var p = PoseInterp.Lerp(a.Pose, posesB[j].Pose, t);
                    poses[i].Pose = p;
                    Store(bounds, stride, i, Aabb.Transform(p, shapes[a.Shape].LocalBounds));
                }
                else
                    for (int k = 0; k < 6; k++) bounds[k * stride + i] = boundsA[k * stride + i];
            }
            return countA;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int Find(HitboxPose* poses, int count, int body)
        {
            int lo = 0, hi = count - 1;
            while (lo <= hi)
            {
                int mid = (lo + hi) >> 1;
                int b = poses[mid].Body;
                if (b == body) return mid;
                if (b < body) lo = mid + 1;
                else hi = mid - 1;
            }
            return -1;
        }

        [SkipLocalsInit]
        public static ulong RayMaskScalar(float* bounds, int stride, int first, int count, V3 inflate, V3 above, V3 below, V3 inv, float max)
        {
            ulong mask = 0;
            int n = count - first < 64 ? count - first : 64;
            for (int k = 0; k < n; k++)
            {
                int i = first + k;
                float t1 = (bounds[i] - inflate.x - above.x) * inv.x, t2 = (bounds[3 * stride + i] + inflate.x - below.x) * inv.x;
                float lo = M.Min(t1, t2), hi = M.Max(t1, t2);
                t1 = (bounds[stride + i] - inflate.y - above.y) * inv.y;
                t2 = (bounds[4 * stride + i] + inflate.y - below.y) * inv.y;
                lo = M.Max(lo, M.Min(t1, t2));
                hi = M.Min(hi, M.Max(t1, t2));
                t1 = (bounds[2 * stride + i] - inflate.z - above.z) * inv.z;
                t2 = (bounds[5 * stride + i] + inflate.z - below.z) * inv.z;
                lo = M.Max(lo, M.Min(t1, t2));
                hi = M.Min(hi, M.Max(t1, t2));
                if (hi >= M.Max(lo, 0f) && lo <= max) mask |= 1ul << k;
            }
            return mask;
        }

        [SkipLocalsInit]
        public static ulong RayMask(float* bounds, int stride, int first, int count, V3 inflate, V3 above, V3 below, V3 inv, float max)
        {
#if NET
            if (Avx.IsSupported)
            {
                ulong mask = 0;
                int n = count - first < 64 ? count - first : 64;
                var ix = Vector256.Create(inflate.x);
                var iy = Vector256.Create(inflate.y);
                var iz = Vector256.Create(inflate.z);
                var ax = Vector256.Create(above.x);
                var ay = Vector256.Create(above.y);
                var az = Vector256.Create(above.z);
                var bx = Vector256.Create(below.x);
                var by = Vector256.Create(below.y);
                var bz = Vector256.Create(below.z);
                var vx = Vector256.Create(inv.x);
                var vy = Vector256.Create(inv.y);
                var vz = Vector256.Create(inv.z);
                var mx = Vector256.Create(max);
                var zero = Vector256<float>.Zero;
                for (int k = 0; k < n; k += Lanes)
                {
                    float* p = bounds + first + k;
                    var t1 = Avx.Multiply(Avx.Subtract(Avx.Subtract(Avx.LoadVector256(p), ix), ax), vx);
                    var t2 = Avx.Multiply(Avx.Subtract(Avx.Add(Avx.LoadVector256(p + 3 * stride), ix), bx), vx);
                    var lo = Avx.Min(t1, t2);
                    var hi = Avx.Max(t1, t2);
                    t1 = Avx.Multiply(Avx.Subtract(Avx.Subtract(Avx.LoadVector256(p + stride), iy), ay), vy);
                    t2 = Avx.Multiply(Avx.Subtract(Avx.Add(Avx.LoadVector256(p + 4 * stride), iy), by), vy);
                    lo = Avx.Max(lo, Avx.Min(t1, t2));
                    hi = Avx.Min(hi, Avx.Max(t1, t2));
                    t1 = Avx.Multiply(Avx.Subtract(Avx.Subtract(Avx.LoadVector256(p + 2 * stride), iz), az), vz);
                    t2 = Avx.Multiply(Avx.Subtract(Avx.Add(Avx.LoadVector256(p + 5 * stride), iz), bz), vz);
                    lo = Avx.Max(lo, Avx.Min(t1, t2));
                    hi = Avx.Min(hi, Avx.Max(t1, t2));
                    var ok = Avx.And(Avx.CompareGreaterThanOrEqual(hi, Avx.Max(lo, zero)), Avx.CompareLessThanOrEqual(lo, mx));
                    mask |= (ulong)(uint)Avx.MoveMask(ok) << k;
                }
                return n < 64 ? mask & ((1ul << n) - 1) : mask;
            }
#endif
            return RayMaskScalar(bounds, stride, first, count, inflate, above, below, inv, max);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Accept(in HitboxPose p, in Filter filter, int ignore) => p.Body != ignore && p.Queryable != 0 && Filter.IsEnabled(filter, p.Filter);

        [SkipLocalsInit]
        public static bool CastRay<C>(in ShapeStore shapes, float* bounds, int stride, HitboxPose* poses, int count, in RayInput input, RayHit* scratch, ref C collector) where C : struct, ICollector<RayHit>
        {
            var start = input.Start;
            var delta = input.End - input.Start;
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(start, inv);
            var below = Aabb.RayBelow(start, inv);
            float max = collector.MaxFraction;
            int n = 0;
            for (int first = 0; first < count; first += 64)
            {
                ulong mask = RayMask(bounds, stride, first, count, default, above, below, inv, max);
                while (mask != 0)
                {
                    int i = first + M.TrailingZeros(mask);
                    mask &= mask - 1;
                    ref var p = ref poses[i];
                    if (!Accept(p, input.Filter, input.IgnoreBody)) continue;
                    if (!Narrow.RayShape(shapes, p.Shape, p.Pose, start, delta, max, out float f, out var nrm, out int sk)) continue;
                    int k = n++;
                    while (k > 0 && scratch[k - 1].Fraction > f)
                    {
                        scratch[k] = scratch[k - 1];
                        k--;
                    }
                    scratch[k] = new RayHit { Fraction = f, Position = start + delta * f, Normal = nrm, Body = p.Body, SubKey = sk, Material = shapes.HitMaterial(p.Shape, sk, p.Material) };
                }
            }
            for (int k = 0; k < n; k++)
                if (collector.Add(scratch[k]) && collector.EarlyOutOnFirstHit) break;
            return collector.Count > 0;
        }

        [SkipLocalsInit]
        public static bool CastShape<C>(in ShapeStore shapes, float* bounds, int stride, HitboxPose* poses, int count, in CastInput input, CastHit* scratch, ref C collector) where C : struct, ICollector<CastHit>
        {
            var bb = Aabb.Transform(input.Start, shapes.Shapes.Ptr[input.Shape].LocalBounds);
            var origin = bb.Center;
            var inflate = bb.Extents * 0.5f;
            var t = input.Translation;
            var inv = new V3(1f / t.x, 1f / t.y, 1f / t.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            float max = collector.MaxFraction;
            int n = 0;
            for (int first = 0; first < count; first += 64)
            {
                ulong mask = RayMask(bounds, stride, first, count, inflate, above, below, inv, max);
                while (mask != 0)
                {
                    int i = first + M.TrailingZeros(mask);
                    mask &= mask - 1;
                    ref var p = ref poses[i];
                    if (!Accept(p, input.Filter, input.IgnoreBody)) continue;
                    if (!Narrow.CastShape(shapes, input.Shape, input.Start, t, p.Shape, p.Pose, max, out float f, out var pos, out var nrm, out int sk)) continue;
                    int k = n++;
                    while (k > 0 && scratch[k - 1].Fraction > f)
                    {
                        scratch[k] = scratch[k - 1];
                        k--;
                    }
                    scratch[k] = new CastHit { Fraction = f, Position = pos, Normal = nrm, Body = p.Body, SubKey = sk, Material = shapes.HitMaterial(p.Shape, sk, p.Material) };
                }
            }
            for (int k = 0; k < n; k++)
                if (collector.Add(scratch[k]) && collector.EarlyOutOnFirstHit) break;
            return collector.Count > 0;
        }

        [SkipLocalsInit]
        public static int CastRays(in ShapeStore shapes, float* bounds, int stride, HitboxPose* poses, int count, RayInput* inputs, RayHit* hits, int rayCount)
        {
            int found = 0;
            for (int r = 0; r < rayCount; r++)
            {
                ref var input = ref inputs[r];
                var start = input.Start;
                var delta = input.End - input.Start;
                var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
                var above = Aabb.RayAbove(start, inv);
                var below = Aabb.RayBelow(start, inv);
                float best = 1f;
                int bi = -1;
                V3 bn = default;
                int bk = 0;
                for (int first = 0; first < count; first += 64)
                {
                    ulong mask = RayMask(bounds, stride, first, count, default, above, below, inv, best);
                    while (mask != 0)
                    {
                        int i = first + M.TrailingZeros(mask);
                        mask &= mask - 1;
                        ref var p = ref poses[i];
                        if (!Accept(p, input.Filter, input.IgnoreBody)) continue;
                        if (!Narrow.RayShape(shapes, p.Shape, p.Pose, start, delta, 1f, out float f, out var nrm, out int sk)) continue;
                        if (bi >= 0 && !(f < best)) continue;
                        best = f;
                        bi = i;
                        bn = nrm;
                        bk = sk;
                    }
                }
                ref var h = ref hits[r];
                if (bi < 0)
                {
                    h = new RayHit { Fraction = 1f, Position = input.End, Body = -1 };
                    continue;
                }
                ref var hp = ref poses[bi];
                h = new RayHit { Fraction = best, Position = start + delta * best, Normal = bn, Body = hp.Body, SubKey = bk, Material = shapes.HitMaterial(hp.Shape, bk, hp.Material) };
                found++;
            }
            return found;
        }
    }

    public unsafe struct PoseHistory : IDisposable
    {
        public Buf<long> Ticks;
        public Buf<int> Counts;
        public Buf<float> Bounds;
        public Buf<HitboxPose> Poses;
        public Buf<int> Tracked;
        public Buf<float> FrameBounds;
        public Buf<HitboxPose> FramePoses;
        public Buf<RayHit> RayScratch;
        public Buf<CastHit> CastScratch;
        public int Capacity;
        public int Width;
        public int Stride;
        public long Newest;
        long frameTick;
        float frameFraction;
        int frameCount;
        int version;
        int frameVersion;
        AlignedBuf<int> generations;

        public static PoseHistory Create(int capacityTicks, int maxTracked) => Create(capacityTicks, maxTracked, false);

        public static PoseHistory Create(int capacityTicks, int maxTracked, bool trackGenerations)
        {
            var h = default(PoseHistory);
            h.Capacity = capacityTicks < 2 ? 2 : capacityTicks;
            h.Width = maxTracked < 1 ? 1 : maxTracked;
            h.Ticks = new Buf<long>(h.Capacity);
            h.Ticks.Resize(h.Capacity);
            h.Counts = new Buf<int>(h.Capacity);
            h.Counts.Resize(h.Capacity);
            h.Stride = Hitboxes.Stride(h.Width);
            h.Bounds = new Buf<float>(h.Capacity * 6 * h.Stride);
            h.Bounds.Resize(h.Capacity * 6 * h.Stride);
            h.Poses = new Buf<HitboxPose>(h.Capacity * h.Width);
            h.Poses.Resize(h.Capacity * h.Width);
            h.Tracked = new Buf<int>(h.Width);
            if (trackGenerations)
            {
                h.generations = AlignedBuf<int>.Exact((h.Capacity + 1) * h.Width);
                h.generations.Resize(h.generations.Capacity);
            }
            h.FrameBounds = new Buf<float>(6 * h.Stride);
            h.FrameBounds.Resize(6 * h.Stride);
            h.FramePoses = new Buf<HitboxPose>(h.Width);
            h.FramePoses.Resize(h.Width);
            h.RayScratch = new Buf<RayHit>(h.Width);
            h.RayScratch.Resize(h.Width);
            h.CastScratch = new Buf<CastHit>(h.Width);
            h.CastScratch.Resize(h.Width);
            h.Clear();
            return h;
        }

        public readonly bool IsCreated => Ticks.IsCreated;

        public readonly int TrackedCount => Tracked.Length;

        public void Clear()
        {
            for (int i = 0; i < Capacity; i++)
            {
                Ticks.Ptr[i] = long.MinValue;
                Counts.Ptr[i] = 0;
            }
            Newest = long.MinValue;
            version++;
            frameVersion = version - 1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int LowerBound(int body)
        {
            int n = Tracked.Length;
            if (n == 0 || Tracked.Ptr[n - 1] < body) return n;
            if (Tracked.Ptr[n - 1] == body) return n - 1;
            int start = 0;
            while (n > 1)
            {
                int half = n >> 1;
                int probe = start + half;
                start = Tracked.Ptr[probe] < body ? probe : start;
                n -= half;
            }
            return Tracked.Ptr[start] < body ? start + 1 : start;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int* GenerationRow(int row) => generations.Ptr == null ? null : generations.Ptr + (long)row * Width;

        public bool SetGeneration(int body, int generation)
        {
            if (generations.Ptr == null) return false;
            int i = LowerBound(body);
            if (i == Tracked.Length || Tracked.Ptr[i] != body) return false;
            GenerationRow(Capacity)[i] = generation;
            return true;
        }

        public readonly bool TryGetCurrentGeneration(long tick, int body, out int generation)
        {
            generation = 0;
            if (generations.Ptr == null || !HasTick(tick)) return false;
            int at = LowerBound(body);
            if (at == Tracked.Length || Tracked.Ptr[at] != body) return false;
            int row = Row(tick);
            int count = Counts.Ptr[row];
            var poses = Poses.Ptr + (long)row * Width;
            int index = at < count && poses[at].Body == body ? at : Hitboxes.Find(poses, count, body);
            if (index < 0) return false;
            int recorded = GenerationRow(row)[index];
            if (recorded != GenerationRow(Capacity)[at]) return false;
            generation = recorded;
            return true;
        }

        public bool Track(int body)
        {
            int n = Tracked.Length;
            if (body < 0 || n >= Width) return false;
            int at = LowerBound(body);
            if (at < n && Tracked.Ptr[at] == body) return false;
            Tracked.Add(body);
            if (generations.Ptr != null)
            {
                int* p = GenerationRow(Capacity) + at;
                new ReadOnlySpan<int>(p, n - at).CopyTo(new Span<int>(p + 1, n - at));
                *p = 0;
            }
            if (at < n)
            {
                var p = Tracked.Ptr + at;
                new ReadOnlySpan<int>(p, n - at).CopyTo(new Span<int>(p + 1, n - at));
                *p = body;
            }
            return true;
        }

        public bool Untrack(int body)
        {
            int n = Tracked.Length;
            int at = LowerBound(body);
            if (at == n || Tracked.Ptr[at] != body) return false;
            int count = n - at - 1;
            if (count > 0)
            {
                var p = Tracked.Ptr + at;
                new ReadOnlySpan<int>(p + 1, count).CopyTo(new Span<int>(p, count));
                if (generations.Ptr != null)
                {
                    p = GenerationRow(Capacity) + at;
                    new ReadOnlySpan<int>(p + 1, count).CopyTo(new Span<int>(p, count));
                }
            }
            Tracked.Length = n - 1;
            return true;
        }

        public readonly bool IsTracked(int body)
        {
            int at = LowerBound(body);
            return at < Tracked.Length && Tracked.Ptr[at] == body;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int Row(long tick)
        {
            long r = tick % Capacity;
            return (int)(r < 0 ? r + Capacity : r);
        }

        public readonly bool HasTick(long tick) => tick != long.MinValue && Ticks.Ptr[Row(tick)] == tick;

        public void Record(in World world)
        {
            long t = world.Tick;
            if (Newest != long.MinValue && t < Newest)
                for (int i = 0; i < Capacity; i++)
                    if (Ticks.Ptr[i] > t) Ticks.Ptr[i] = long.MinValue;
            int r = Row(t);
            Counts.Ptr[r] = Hitboxes.Gather(world.Bodies.Ptr, world.Bodies.Length, world.Shapes.Shapes.Ptr, Tracked.Ptr, Tracked.Length, Bounds.Ptr + (long)r * 6 * Stride, Stride, Poses.Ptr + (long)r * Width, GenerationRow(Capacity), GenerationRow(r));
            Ticks.Ptr[r] = t;
            Newest = t;
            version++;
        }

        public readonly bool TryGetPose(long tick, int body, out Pose pose)
        {
            pose = default;
            if (!HasTick(tick)) return false;
            int r = Row(tick);
            var row = Poses.Ptr + (long)r * Width;
            int i = Hitboxes.Find(row, Counts.Ptr[r], body);
            if (i < 0) return false;
            pose = row[i].Pose;
            return true;
        }

        public readonly bool TryGetPose(long tick, float fraction, int body, out Pose pose)
        {
            if (!(fraction > 0f)) return TryGetPose(tick, body, out pose);
            pose = default;
            if (!HasTick(tick) || !HasTick(tick + 1)) return false;
            int ra = Row(tick), rb = Row(tick + 1);
            var a = Poses.Ptr + (long)ra * Width;
            var b = Poses.Ptr + (long)rb * Width;
            int ia = Hitboxes.Find(a, Counts.Ptr[ra], body);
            if (ia < 0) return false;
            int ib = Hitboxes.Find(b, Counts.Ptr[rb], body);
            pose = ib < 0 || (generations.Ptr != null && GenerationRow(ra)[ia] != GenerationRow(rb)[ib])
                ? a[ia].Pose : PoseInterp.Lerp(a[ia].Pose, b[ib].Pose, fraction);
            return true;
        }

        public readonly bool CanQuery(long tick, float fraction) => HasTick(tick) && (!(fraction > 0f) || HasTick(tick + 1));

        bool Frame(in ShapeStore shapes, long tick, float fraction, out float* bounds, out HitboxPose* poses, out int count)
        {
            bounds = null;
            poses = null;
            count = 0;
            if (!CanQuery(tick, fraction)) return false;
            int ra = Row(tick);
            long oa = (long)ra * Width;
            if (!(fraction > 0f))
            {
                bounds = Bounds.Ptr + (long)ra * 6 * Stride;
                poses = Poses.Ptr + oa;
                count = Counts.Ptr[ra];
                return true;
            }
            bounds = FrameBounds.Ptr;
            poses = FramePoses.Ptr;
            if (frameVersion == version && frameTick == tick && frameFraction == fraction)
            {
                count = frameCount;
                return true;
            }
            int rb = Row(tick + 1);
            count = Hitboxes.Blend(shapes.Shapes.Ptr, Stride, Bounds.Ptr + (long)ra * 6 * Stride, Poses.Ptr + oa, Counts.Ptr[ra], Poses.Ptr + (long)rb * Width, Counts.Ptr[rb], fraction, FrameBounds.Ptr, FramePoses.Ptr, GenerationRow(ra), GenerationRow(rb));
            frameVersion = version;
            frameTick = tick;
            frameFraction = fraction;
            frameCount = count;
            return true;
        }

        public bool CastRay<C>(in World world, long tick, float fraction, in RayInput input, ref C collector) where C : struct, ICollector<RayHit>
        {
            if (!Frame(world.Shapes, tick, fraction, out var bounds, out var poses, out int count)) return false;
            return Hitboxes.CastRay(world.Shapes, bounds, Stride, poses, count, input, RayScratch.Ptr, ref collector);
        }

        public bool CastRay(in World world, long tick, float fraction, in RayInput input, out RayHit hit)
        {
            var c = new ClosestCollector<RayHit>(1f);
            bool r = CastRay(world, tick, fraction, input, ref c);
            hit = c.Hit;
            return r;
        }

        public bool CastShape<C>(in World world, long tick, float fraction, in CastInput input, ref C collector) where C : struct, ICollector<CastHit>
        {
            if (!Frame(world.Shapes, tick, fraction, out var bounds, out var poses, out int count)) return false;
            return Hitboxes.CastShape(world.Shapes, bounds, Stride, poses, count, input, CastScratch.Ptr, ref collector);
        }

        public int CastRays(in World world, long tick, float fraction, RayInput* inputs, RayHit* hits, int count)
        {
            if (!Frame(world.Shapes, tick, fraction, out var bounds, out var poses, out int n))
            {
                for (int i = 0; i < count; i++) hits[i] = new RayHit { Fraction = 1f, Position = inputs[i].End, Body = -1 };
                return 0;
            }
            return Hitboxes.CastRays(world.Shapes, bounds, Stride, poses, n, inputs, hits, count);
        }

        public void Dispose()
        {
            Ticks.Dispose();
            Counts.Dispose();
            Bounds.Dispose();
            Poses.Dispose();
            Tracked.Dispose();
            generations.Dispose();
            FrameBounds.Dispose();
            FramePoses.Dispose();
            RayScratch.Dispose();
            CastScratch.Dispose();
        }
    }
}
