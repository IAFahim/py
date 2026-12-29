using System;
using System.Runtime.CompilerServices;
#if NET
using System.Numerics;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public static unsafe class WorldKernels
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int TrailingZeros(ulong v)
        {
#if NET
            return BitOperations.TrailingZeroCount(v);
#else
            int n = 0;
            if ((v & 0xFFFFFFFFUL) == 0) { n += 32; v >>= 32; }
            if ((v & 0xFFFFUL) == 0) { n += 16; v >>= 16; }
            if ((v & 0xFFUL) == 0) { n += 8; v >>= 8; }
            if ((v & 0xFUL) == 0) { n += 4; v >>= 4; }
            if ((v & 0x3UL) == 0) { n += 2; v >>= 2; }
            if ((v & 0x1UL) == 0) n += 1;
            return n;
#endif
        }

        [SkipLocalsInit]
        public static void RefreshMasses(ulong* dirty, int words, Body* bodies, Motion* motions, int bodyCount, Shape* shapes)
        {
            for (int w = 0; w < words; w++)
            {
                ulong bits = dirty[w];
                if (bits == 0) continue;
                dirty[w] = 0;
                int baseId = w << 6;
                do
                {
                    int id = baseId + TrailingZeros(bits);
                    bits &= bits - 1;
                    if (id >= bodyCount) break;
                    ref var b = ref bodies[id];
                    if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                    ref var m = ref motions[id];
                    float im = m.InvMass;
                    if (im > 0f)
                    {
                        float mass = 1f / im;
                        var it = shapes[b.Shape].Mass.InertiaTensor * mass;
                        m.InvInertia = new V3(it.x > 0f ? 1f / it.x : 0f, it.y > 0f ? 1f / it.y : 0f, it.z > 0f ? 1f / it.z : 0f);
                    }
                    else
                    {
                        m.InvInertia = default;
                    }
                } while (bits != 0);
            }
        }

        const BodyFlags TempSyntheticZone = (BodyFlags)512;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool HasSyntheticZone(uint oldMode, uint baseMode) =>
            (oldMode & (Modes.ZoneGravity | Modes.NoGravity)) == (Modes.ZoneGravity | Modes.NoGravity) &&
            (baseMode & Modes.ZoneGravity) == 0;

        [SkipLocalsInit]
        public static void ApplySpans(Body* bodies, int n, ModeSpan* spans, int sn, long tick, out long prevBoundary, out long nextBoundary)
        {
            if (sn == 0)
            {
                for (int i = 0; i < n; i++)
                {
                    ref var b = ref bodies[i];
                    uint baseMode = b.BaseMode;
                    uint oldMode = b.Mode;
                    b.Filter = b.BaseFilter;
                    b.Mode = HasSyntheticZone(oldMode, baseMode) && (baseMode & Modes.NoGravity) == 0
                        ? baseMode | Modes.ZoneGravity | Modes.NoGravity
                        : baseMode;
                }
                prevBoundary = long.MinValue;
                nextBoundary = long.MaxValue;
                return;
            }
            bool anySynthetic = false;
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bodies[i];
                uint baseMode = b.BaseMode;
                uint oldMode = b.Mode;
                b.Filter = b.BaseFilter;
                b.Mode = baseMode;
                if (HasSyntheticZone(oldMode, baseMode))
                {
                    b.Flags |= TempSyntheticZone;
                    anySynthetic = true;
                }
            }
            long prev = long.MinValue, next = long.MaxValue;
            for (int i = 0; i < sn; i++)
            {
                ref var s = ref spans[i];
                long a = s.StartTick, e = s.EndTick;
                if (a > tick) { if (a < next) next = a; }
                else if (a > prev) prev = a;
                if (e > tick) { if (e < next) next = e; }
                else if (e > prev) prev = e;
                if (tick < a || tick >= e || (uint)s.Body >= (uint)n) continue;
                ref var b = ref bodies[s.Body];
                if (s.ReplaceFilter != 0) b.Filter = s.Filter;
                b.Mode = (b.Mode | s.SetMode) & ~s.ClearMode;
            }
            if (anySynthetic)
            {
                for (int i = 0; i < n; i++)
                {
                    ref var b = ref bodies[i];
                    if ((b.Flags & TempSyntheticZone) == 0) continue;
                    b.Flags &= ~TempSyntheticZone;
                    if ((b.Mode & (Modes.NoGravity | Modes.ZoneGravity)) == 0)
                        b.Mode |= Modes.ZoneGravity | Modes.NoGravity;
                }
            }
            prevBoundary = prev;
            nextBoundary = next;
        }

        const BodyFlags ForceMask = BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic;
        const BodyFlags ForceTaken = BodyFlags.Alive | BodyFlags.Dynamic;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool TakesForce(in Body b) => (b.Flags & ForceMask) == ForceTaken && (b.Mode & Modes.Frozen) == 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ForceOne(ref Body b, ref Motion m, uint anyF, uint anyT, float fx, float fy, float fz, float tx, float ty, float tz, float dt)
        {
            if (anyF != 0)
            {
                float im = m.InvMass;
                m.Linear = new V3(m.Linear.x + fx * im * dt, m.Linear.y + fy * im * dt, m.Linear.z + fz * im * dt);
            }
            if (anyT != 0)
            {
                var inertia = b.Pose.rot * m.CenterOfMass.rot;
                var local = M.Conjugate(inertia) * new V3(tx * dt, ty * dt, tz * dt);
                m.Angular += m.InvInertia * local;
            }
        }

        [SkipLocalsInit]
        public static void ApplyForcesScalar(Body* bodies, Motion* motions, float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int start, int count, float dt)
        {
            int end = start + count;
            for (int i = start; i < end; i++)
            {
                uint anyF = Bits(fx[i]) | Bits(fy[i]) | Bits(fz[i]);
                uint anyT = Bits(tx[i]) | Bits(ty[i]) | Bits(tz[i]);
                if ((anyF | anyT) == 0) continue;
                if (TakesForce(bodies[i])) ForceOne(ref bodies[i], ref motions[i], anyF, anyT, fx[i], fy[i], fz[i], tx[i], ty[i], tz[i], dt);
                fx[i] = 0f;
                fy[i] = 0f;
                fz[i] = 0f;
                tx[i] = 0f;
                ty[i] = 0f;
                tz[i] = 0f;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint Bits(float f) => *(uint*)&f;

        internal static int NextForced(float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int i, int n)
        {
#if NET
            if (Vector256.IsHardwareAccelerated)
            {
                var keep = Vector256.Create(0x7fffffffu);
                for (; i + 8 <= n; i += 8)
                {
                    var v = (Vector256.Load((uint*)(fx + i)) | Vector256.Load((uint*)(fy + i)) | Vector256.Load((uint*)(fz + i)) | Vector256.Load((uint*)(tx + i)) | Vector256.Load((uint*)(ty + i)) | Vector256.Load((uint*)(tz + i))) & keep;
                    uint m = ~Vector256.Equals(v, Vector256<uint>.Zero).ExtractMostSignificantBits() & 0xffu;
                    if (m != 0u) return i + BitOperations.TrailingZeroCount(m);
                }
            }
            else if (Vector128.IsHardwareAccelerated)
            {
                var keep = Vector128.Create(0x7fffffffu);
                for (; i + 4 <= n; i += 4)
                {
                    var v = (Vector128.Load((uint*)(fx + i)) | Vector128.Load((uint*)(fy + i)) | Vector128.Load((uint*)(fz + i)) | Vector128.Load((uint*)(tx + i)) | Vector128.Load((uint*)(ty + i)) | Vector128.Load((uint*)(tz + i))) & keep;
                    uint m = ~Vector128.Equals(v, Vector128<uint>.Zero).ExtractMostSignificantBits() & 0xfu;
                    if (m != 0u) return i + BitOperations.TrailingZeroCount(m);
                }
            }
#endif
            for (; i < n; i++)
                if (((Bits(fx[i]) | Bits(fy[i]) | Bits(fz[i]) | Bits(tx[i]) | Bits(ty[i]) | Bits(tz[i])) & 0x7fffffffu) != 0u) return i;
            return n;
        }

        public static void ApplyForces(Body* bodies, Motion* motions, float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int start, int count, float dt)
        {
#if NET
            if (Vector256.IsHardwareAccelerated)
            {
                ApplyForcesVector<Lanes256, Vector256<float>>(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);
                return;
            }
            if (Vector128.IsHardwareAccelerated)
            {
                ApplyForcesVector<Lanes128, Vector128<float>>(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);
                return;
            }
#endif
            ApplyForcesScalar(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);
        }

#if NET
        internal static bool VectorAvailable => Vector128.IsHardwareAccelerated;

        internal static void ApplyForcesVector(Body* bodies, Motion* motions, float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int start, int count, float dt)
        {
            if (Vector256.IsHardwareAccelerated) ApplyForcesVector<Lanes256, Vector256<float>>(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);
            else ApplyForcesVector<Lanes128, Vector128<float>>(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);
        }

        internal static void ApplyForces128(Body* bodies, Motion* motions, float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int start, int count, float dt) =>
            ApplyForcesVector<Lanes128, Vector128<float>>(bodies, motions, fx, fy, fz, tx, ty, tz, start, count, dt);

        interface ILanes<TV> where TV : struct
        {
            int Count { get; }
            TV Load(float* p);
            void Store(float* p, TV v);
            TV Gather(float* p, int strideBytes);
            TV Splat(float f);
            TV Add(TV a, TV b);
            TV Sub(TV a, TV b);
            TV Mul(TV a, TV b);
            TV Neg(TV a);
            uint NonZero(TV a, TV b, TV c, TV d, TV e, TV f);
        }

        struct Lanes256 : ILanes<Vector256<float>>
        {
            public int Count => 8;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Load(float* p) => Vector256.Load(p);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Store(float* p, Vector256<float> v) => v.Store(p);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Gather(float* p, int strideBytes)
            {
                if (Avx2.IsSupported)
                    return Avx2.GatherVector256(p, Vector256.Create(0, 1, 2, 3, 4, 5, 6, 7) * strideBytes, 1);
                byte* q = (byte*)p;
                return Vector256.Create(*(float*)q, *(float*)(q + strideBytes), *(float*)(q + 2 * strideBytes), *(float*)(q + 3 * strideBytes),
                    *(float*)(q + 4 * strideBytes), *(float*)(q + 5 * strideBytes), *(float*)(q + 6 * strideBytes), *(float*)(q + 7 * strideBytes));
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Splat(float f) => Vector256.Create(f);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Add(Vector256<float> a, Vector256<float> b) => a + b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Sub(Vector256<float> a, Vector256<float> b) => a - b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Mul(Vector256<float> a, Vector256<float> b) => a * b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector256<float> Neg(Vector256<float> a) => -a;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public uint NonZero(Vector256<float> a, Vector256<float> b, Vector256<float> c, Vector256<float> d, Vector256<float> e, Vector256<float> f)
            {
                var o = (a.AsUInt32() | b.AsUInt32()) | (c.AsUInt32() | d.AsUInt32()) | (e.AsUInt32() | f.AsUInt32());
                return ~Vector256.Equals(o, Vector256<uint>.Zero).ExtractMostSignificantBits() & 0xFFu;
            }
        }

        struct Lanes128 : ILanes<Vector128<float>>
        {
            public int Count => 4;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Load(float* p) => Vector128.Load(p);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Store(float* p, Vector128<float> v) => v.Store(p);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Gather(float* p, int strideBytes)
            {
                byte* q = (byte*)p;
                return Vector128.Create(*(float*)q, *(float*)(q + strideBytes), *(float*)(q + 2 * strideBytes), *(float*)(q + 3 * strideBytes));
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Splat(float f) => Vector128.Create(f);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Add(Vector128<float> a, Vector128<float> b) => a + b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Sub(Vector128<float> a, Vector128<float> b) => a - b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Mul(Vector128<float> a, Vector128<float> b) => a * b;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector128<float> Neg(Vector128<float> a) => -a;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public uint NonZero(Vector128<float> a, Vector128<float> b, Vector128<float> c, Vector128<float> d, Vector128<float> e, Vector128<float> f)
            {
                var o = (a.AsUInt32() | b.AsUInt32()) | (c.AsUInt32() | d.AsUInt32()) | (e.AsUInt32() | f.AsUInt32());
                return ~Vector128.Equals(o, Vector128<uint>.Zero).ExtractMostSignificantBits() & 0xFu;
            }
        }

        [SkipLocalsInit]
        static void ApplyForcesVector<L, TV>(Body* bodies, Motion* motions, float* fx, float* fy, float* fz, float* tx, float* ty, float* tz, int start, int count, float dt)
            where L : struct, ILanes<TV> where TV : unmanaged
        {
            var l = default(L);
            int lanes = l.Count;
            int end = start + count;
            int i = start;
            int sb = sizeof(Body);
            int sm = sizeof(Motion);
            var vdt = l.Splat(dt);
            var zero = l.Splat(0f);
            float* outv = stackalloc float[6 * 8];
            for (; i + lanes <= end; i += lanes)
            {
                var Fx = l.Load(fx + i);
                var Fy = l.Load(fy + i);
                var Fz = l.Load(fz + i);
                var Tx = l.Load(tx + i);
                var Ty = l.Load(ty + i);
                var Tz = l.Load(tz + i);
                uint nf = l.NonZero(Fx, Fy, Fz, Fx, Fy, Fz);
                uint nt = l.NonZero(Tx, Ty, Tz, Tx, Ty, Tz);
                uint nz = nf | nt;
                if (nz == 0) continue;
                l.Store(fx + i, zero);
                l.Store(fy + i, zero);
                l.Store(fz + i, zero);
                l.Store(tx + i, zero);
                l.Store(ty + i, zero);
                l.Store(tz + i, zero);
                uint active = 0;
                for (uint bits = nz; bits != 0; bits &= bits - 1)
                {
                    int k = BitOperations.TrailingZeroCount(bits);
                    if (TakesForce(bodies[i + k])) active |= 1u << k;
                }
                if (active == 0) continue;
                var mp = (float*)(motions + i);
                uint af = active & nf, at = active & nt;
                if (af != 0)
                {
                    var im = l.Gather(mp + 16, sm);
                    l.Store(outv, l.Add(l.Gather(mp + 0, sm), l.Mul(l.Mul(Fx, im), vdt)));
                    l.Store(outv + 8, l.Add(l.Gather(mp + 1, sm), l.Mul(l.Mul(Fy, im), vdt)));
                    l.Store(outv + 16, l.Add(l.Gather(mp + 2, sm), l.Mul(l.Mul(Fz, im), vdt)));
                    for (; af != 0; af &= af - 1)
                    {
                        int k = BitOperations.TrailingZeroCount(af);
                        motions[i + k].Linear = new V3(outv[k], outv[8 + k], outv[16 + k]);
                    }
                }
                if (at == 0) continue;
                var bp = (float*)(bodies + i);
                var ax = l.Gather(bp + 0, sb);
                var ay = l.Gather(bp + 1, sb);
                var az = l.Gather(bp + 2, sb);
                var aw = l.Gather(bp + 3, sb);
                var bx = l.Gather(mp + 6, sm);
                var by = l.Gather(mp + 7, sm);
                var bz = l.Gather(mp + 8, sm);
                var bw = l.Gather(mp + 9, sm);
                var qx = l.Sub(l.Add(l.Add(l.Mul(aw, bx), l.Mul(ax, bw)), l.Mul(ay, bz)), l.Mul(az, by));
                var qy = l.Add(l.Add(l.Sub(l.Mul(aw, by), l.Mul(ax, bz)), l.Mul(ay, bw)), l.Mul(az, bx));
                var qz = l.Add(l.Sub(l.Add(l.Mul(aw, bz), l.Mul(ax, by)), l.Mul(ay, bx)), l.Mul(az, bw));
                var qw = l.Sub(l.Sub(l.Sub(l.Mul(aw, bw), l.Mul(ax, bx)), l.Mul(ay, by)), l.Mul(az, bz));
                var ux = l.Neg(qx);
                var uy = l.Neg(qy);
                var uz = l.Neg(qz);
                var vx = l.Mul(Tx, vdt);
                var vy = l.Mul(Ty, vdt);
                var vz = l.Mul(Tz, vdt);
                var two = l.Splat(2f);
                var cx = l.Mul(l.Sub(l.Mul(uy, vz), l.Mul(uz, vy)), two);
                var cy = l.Mul(l.Sub(l.Mul(uz, vx), l.Mul(ux, vz)), two);
                var cz = l.Mul(l.Sub(l.Mul(ux, vy), l.Mul(uy, vx)), two);
                var rx = l.Add(l.Add(vx, l.Mul(cx, qw)), l.Sub(l.Mul(uy, cz), l.Mul(uz, cy)));
                var ry = l.Add(l.Add(vy, l.Mul(cy, qw)), l.Sub(l.Mul(uz, cx), l.Mul(ux, cz)));
                var rz = l.Add(l.Add(vz, l.Mul(cz, qw)), l.Sub(l.Mul(ux, cy), l.Mul(uy, cx)));
                l.Store(outv + 24, l.Add(l.Gather(mp + 3, sm), l.Mul(l.Gather(mp + 13, sm), rx)));
                l.Store(outv + 32, l.Add(l.Gather(mp + 4, sm), l.Mul(l.Gather(mp + 14, sm), ry)));
                l.Store(outv + 40, l.Add(l.Gather(mp + 5, sm), l.Mul(l.Gather(mp + 15, sm), rz)));
                for (; at != 0; at &= at - 1)
                {
                    int k = BitOperations.TrailingZeroCount(at);
                    motions[i + k].Angular = new V3(outv[24 + k], outv[32 + k], outv[40 + k]);
                }
            }
            if (i < end) ApplyForcesScalar(bodies, motions, fx, fy, fz, tx, ty, tz, i, end - i, dt);
        }
#endif
    }
}
