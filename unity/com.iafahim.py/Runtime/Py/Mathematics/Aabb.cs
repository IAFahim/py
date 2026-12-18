using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct Aabb
    {
        public V3 min;
        public V3 max;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Aabb(V3 min, V3 max)
        {
            this.min = min;
            this.max = max;
        }

        public static Aabb Empty => new Aabb(new V3(float.MaxValue), new V3(-float.MaxValue));

        public readonly V3 Center
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => (min + max) * 0.5f;
        }

        public readonly V3 Extents
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => max - min;
        }

        public readonly bool IsValid
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => min.x <= max.x && min.y <= max.y && min.z <= max.z;
        }

        public readonly float SurfaceArea
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                var d = max - min;
                return 2f * (d.x * d.y + d.y * d.z + d.z * d.x);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Aabb Union(Aabb a, Aabb b) => new Aabb(M.Min(a.min, b.min), M.Max(a.max, b.max));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Include(V3 p)
        {
            min = M.Min(min, p);
            max = M.Max(max, p);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly Aabb Expanded(float d) => new Aabb(min - new V3(d), max + new V3(d));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Overlaps(in Aabb o) =>
            min.x <= o.max.x && max.x >= o.min.x &&
            min.y <= o.max.y && max.y >= o.min.y &&
            min.z <= o.max.z && max.z >= o.min.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Contains(V3 p) =>
            p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Aabb Transform(Pose pose, Aabb local)
        {
            var m = M3.FromQ(pose.rot);
            var c = pose.Apply(local.Center);
            var h = local.Extents * 0.5f;
            var e = M.Abs(m.c0) * h.x + M.Abs(m.c1) * h.y + M.Abs(m.c2) * h.z;
            return new Aabb(c - e, c + e);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 RayAbove(V3 origin, V3 invDir) => new V3(M.Above(origin.x, invDir.x), M.Above(origin.y, invDir.y), M.Above(origin.z, invDir.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 RayBelow(V3 origin, V3 invDir) => new V3(M.Below(origin.x, invDir.x), M.Below(origin.y, invDir.y), M.Below(origin.z, invDir.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool RayHit(V3 origin, V3 invDir, float maxFraction, out float tEnter) => RayHit(origin, origin, invDir, maxFraction, out tEnter);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool RayHit(V3 above, V3 below, V3 invDir, float maxFraction, out float tEnter)
        {
            float t1 = (min.x - above.x) * invDir.x, t2 = (max.x - below.x) * invDir.x;
            float lo = M.Min(t1, t2), hi = M.Max(t1, t2);
            t1 = (min.y - above.y) * invDir.y;
            t2 = (max.y - below.y) * invDir.y;
            lo = M.Max(lo, M.Min(t1, t2));
            hi = M.Min(hi, M.Max(t1, t2));
            t1 = (min.z - above.z) * invDir.z;
            t2 = (max.z - below.z) * invDir.z;
            lo = M.Max(lo, M.Min(t1, t2));
            hi = M.Min(hi, M.Max(t1, t2));
            tEnter = lo;
            return hi >= M.Max(lo, 0f) && lo <= maxFraction;
        }
    }
}
