using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py.Character
{
    internal static unsafe class CandidateBlocks
    {
        public const int Lanes = 4;
        public const int Stride = 24;

        public static void Pack(ref Buf<int> bodies, ref Buf<float> bounds, Aabb* worldBounds, int self)
        {
            int n = 0;
            int* ids = bodies.Ptr;
            for (int i = 0; i < bodies.Length; i++)
            {
                int body = ids[i];
                if (body == self) continue;
                int j = n++;
                while (j > 0 && ids[j - 1] > body)
                {
                    ids[j] = ids[j - 1];
                    j--;
                }
                ids[j] = body;
            }
            bodies.Length = n;
            bounds.Resize(((n + Lanes - 1) >> 2) * Stride);
            float* p = bounds.Ptr;
            for (int i = 0; i < n; i++)
            {
                ref var b = ref worldBounds[bodies.Ptr[i]];
                float* q = p + (i >> 2) * Stride + (i & 3);
                q[0] = b.min.x;
                q[4] = b.min.y;
                q[8] = b.min.z;
                q[12] = b.max.x;
                q[16] = b.max.y;
                q[20] = b.max.z;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int TailMask(int count, int block)
        {
            int rem = count - block * Lanes;
            return rem >= Lanes ? 0xF : (1 << rem) - 1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int RayMask(float* q, V3 inflate, V3 origin, V3 inv, float maxFraction)
        {
#if NET
            if (Vector128.IsHardwareAccelerated)
            {
                var fx = Vector128.Create(inflate.x);
                var fy = Vector128.Create(inflate.y);
                var fz = Vector128.Create(inflate.z);
                var ox = Vector128.Create(origin.x);
                var oy = Vector128.Create(origin.y);
                var oz = Vector128.Create(origin.z);
                var ix = Vector128.Create(inv.x);
                var iy = Vector128.Create(inv.y);
                var iz = Vector128.Create(inv.z);
                var t1 = (Vector128.Load(q) - fx - ox) * ix;
                var t2 = (Vector128.Load(q + 12) + fx - ox) * ix;
                var lo = Min(t1, t2);
                var hi = Max(t1, t2);
                t1 = (Vector128.Load(q + 4) - fy - oy) * iy;
                t2 = (Vector128.Load(q + 16) + fy - oy) * iy;
                lo = Max(lo, Min(t1, t2));
                hi = Min(hi, Max(t1, t2));
                t1 = (Vector128.Load(q + 8) - fz - oz) * iz;
                t2 = (Vector128.Load(q + 20) + fz - oz) * iz;
                lo = Max(lo, Min(t1, t2));
                hi = Min(hi, Max(t1, t2));
                var hit = Vector128.GreaterThanOrEqual(hi, Max(lo, Vector128<float>.Zero)) & Vector128.LessThanOrEqual(lo, Vector128.Create(maxFraction));
                return (int)hit.ExtractMostSignificantBits();
            }
#endif
            return RayMaskScalar(q, inflate, origin, inv, maxFraction);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool RayLane(float* q, V3 inflate, V3 origin, V3 inv, float maxFraction)
        {
            float t1 = (q[0] - inflate.x - origin.x) * inv.x, t2 = (q[12] + inflate.x - origin.x) * inv.x;
            float lo = M.Min(t1, t2), hi = M.Max(t1, t2);
            t1 = (q[4] - inflate.y - origin.y) * inv.y;
            t2 = (q[16] + inflate.y - origin.y) * inv.y;
            lo = M.Max(lo, M.Min(t1, t2));
            hi = M.Min(hi, M.Max(t1, t2));
            t1 = (q[8] - inflate.z - origin.z) * inv.z;
            t2 = (q[20] + inflate.z - origin.z) * inv.z;
            lo = M.Max(lo, M.Min(t1, t2));
            hi = M.Min(hi, M.Max(t1, t2));
            return hi >= M.Max(lo, 0f) && lo <= maxFraction;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int OverlapMask(float* q, in Aabb box)
        {
#if NET
            if (Vector128.IsHardwareAccelerated)
            {
                var hit = Vector128.LessThanOrEqual(Vector128.Load(q), Vector128.Create(box.max.x))
                    & Vector128.GreaterThanOrEqual(Vector128.Load(q + 12), Vector128.Create(box.min.x))
                    & Vector128.LessThanOrEqual(Vector128.Load(q + 4), Vector128.Create(box.max.y))
                    & Vector128.GreaterThanOrEqual(Vector128.Load(q + 16), Vector128.Create(box.min.y))
                    & Vector128.LessThanOrEqual(Vector128.Load(q + 8), Vector128.Create(box.max.z))
                    & Vector128.GreaterThanOrEqual(Vector128.Load(q + 20), Vector128.Create(box.min.z));
                return (int)hit.ExtractMostSignificantBits();
            }
#endif
            return OverlapMaskScalar(q, box);
        }

        public static int RayMaskScalar(float* q, V3 inflate, V3 origin, V3 inv, float maxFraction)
        {
            int mask = 0;
            for (int l = 0; l < Lanes; l++)
                if (RayLane(q + l, inflate, origin, inv, maxFraction)) mask |= 1 << l;
            return mask;
        }

        public static int OverlapMaskScalar(float* q, in Aabb box)
        {
            int mask = 0;
            for (int l = 0; l < Lanes; l++)
            {
                float* r = q + l;
                if (r[0] <= box.max.x && r[12] >= box.min.x && r[4] <= box.max.y && r[16] >= box.min.y && r[8] <= box.max.z && r[20] >= box.min.z) mask |= 1 << l;
            }
            return mask;
        }

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Min(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Min(a, b) : Vector128.ConditionalSelect(Vector128.LessThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Max(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Max(a, b) : Vector128.ConditionalSelect(Vector128.GreaterThan(a, b), a, b);
#endif
    }
}
