using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    [Serializable]
    public struct PoseOffset
    {
        public V3 Position;
        public V3 Rotation;

        public readonly bool IsZero
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Position.x == 0f && Position.y == 0f && Position.z == 0f && Rotation.x == 0f && Rotation.y == 0f && Rotation.z == 0f;
        }

        public readonly Q Quaternion
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => new Q(Rotation.x, Rotation.y, Rotation.z, MathF.Sqrt(M.Max(1f - M.LengthSq(Rotation), 0f)));
        }
    }

    public static unsafe class PoseInterp
    {
        const float PositionSnap = 1e-12f;
        const float RotationSnap = 1e-14f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q Nlerp(Q a, Q b, float t)
        {
            if (M.Dot(a, b) < 0f) b = new Q(-b.x, -b.y, -b.z, -b.w);
            return M.Normalize(new Q(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose Lerp(in Pose a, in Pose b, float t)
        {
            if (!(t > 0f)) return a;
            if (t >= 1f) return b;
            return new Pose(Nlerp(a.rot, b.rot, t), a.pos + (b.pos - a.pos) * t);
        }

        public static Pose Slerp(in Pose a, in Pose b, float t)
        {
            if (!(t > 0f)) return a;
            if (t >= 1f) return b;
            return new Pose(M.Slerp(a.rot, b.rot, t), a.pos + (b.pos - a.pos) * t);
        }

        [SkipLocalsInit]
        public static void LerpAll(Pose* a, Pose* b, float t, Pose* dst, int count)
        {
            int i = 0;
#if NET
            if (Avx.IsSupported && t > 0f && t < 1f) i = LerpWide(a, b, t, dst, count);
#endif
            LerpAllScalar(a, b, t, dst, i, count);
        }

        internal static void LerpAllScalar(Pose* a, Pose* b, float t, Pose* dst, int start, int count)
        {
            for (int i = start; i < count; i++) dst[i] = Lerp(a[i], b[i], t);
        }

        public static PoseOffset Correct(in Pose previousRendered, in Pose corrected)
        {
            var d = previousRendered.rot * M.Conjugate(corrected.rot);
            if (d.w < 0f) d = new Q(-d.x, -d.y, -d.z, -d.w);
            float l2 = M.Dot(d, d);
            float s = l2 > 1e-30f ? 1f / MathF.Sqrt(l2) : 0f;
            var o = new PoseOffset
            {
                Position = previousRendered.pos - corrected.pos,
                Rotation = new V3(d.x * s, d.y * s, d.z * s)
            };
            Snap(ref o);
            return o;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Snap(ref PoseOffset o)
        {
            if (M.LengthSq(o.Position) < PositionSnap) o.Position = default;
            if (M.LengthSq(o.Rotation) < RotationSnap) o.Rotation = default;
        }

        [SkipLocalsInit]
        public static void Decay(PoseOffset* offsets, int count, float ratePerTick)
        {
            float keep = 1f - M.Saturate(ratePerTick);
            int i = 0;
#if NET
            if (Avx.IsSupported) i = DecayWide(offsets, count, keep);
#endif
            DecayScalar(offsets, i, count, keep);
        }

        internal static void DecayScalar(PoseOffset* offsets, int start, int count, float keep)
        {
            for (int i = start; i < count; i++)
            {
                ref var o = ref offsets[i];
                o.Position = o.Position * keep;
                o.Rotation = o.Rotation * keep;
                Snap(ref o);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose Apply(in Pose pose, in PoseOffset offset)
        {
            var r = offset.Rotation;
            var rot = r.x == 0f && r.y == 0f && r.z == 0f ? pose.rot : M.Normalize(offset.Quaternion * pose.rot);
            var o = offset.Position;
            return new Pose(rot, o.x == 0f && o.y == 0f && o.z == 0f ? pose.pos : pose.pos + o);
        }

        [SkipLocalsInit]
        public static void ApplyAll(Pose* poses, PoseOffset* offsets, Pose* dst, int count)
        {
            int i = 0;
#if NET
            if (Avx.IsSupported) i = ApplyWide(poses, offsets, dst, count);
#endif
            ApplyAllScalar(poses, offsets, dst, i, count);
        }

        internal static void ApplyAllScalar(Pose* poses, PoseOffset* offsets, Pose* dst, int start, int count)
        {
            for (int i = start; i < count; i++) dst[i] = Apply(poses[i], offsets[i]);
        }
#if NET

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Not(Vector256<float> v) => Vector256.Xor(v, Vector256<float>.AllBitsSet);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Pair(float* lo, float* hi) => Vector256.Create(Vector128.Load(lo), Vector128.Load(hi));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Split(Vector256<float> v, float* lo, float* hi)
        {
            v.GetLower().Store(lo);
            v.GetUpper().Store(hi);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Transpose(ref Vector256<float> a, ref Vector256<float> b, ref Vector256<float> c, ref Vector256<float> d)
        {
            var t0 = Avx.UnpackLow(a, b);
            var t1 = Avx.UnpackLow(c, d);
            var t2 = Avx.UnpackHigh(a, b);
            var t3 = Avx.UnpackHigh(c, d);
            a = Avx.Shuffle(t0, t1, 0x44);
            b = Avx.Shuffle(t0, t1, 0xEE);
            c = Avx.Shuffle(t2, t3, 0x44);
            d = Avx.Shuffle(t2, t3, 0xEE);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Gather(float* f, int at, int stride, out Vector256<float> a, out Vector256<float> b, out Vector256<float> c, out Vector256<float> d)
        {
            a = Pair(f + at, f + at + 4 * stride);
            b = Pair(f + at + stride, f + at + 5 * stride);
            c = Pair(f + at + 2 * stride, f + at + 6 * stride);
            d = Pair(f + at + 3 * stride, f + at + 7 * stride);
            Transpose(ref a, ref b, ref c, ref d);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Scatter(float* f, int at, int stride, Vector256<float> a, Vector256<float> b, Vector256<float> c, Vector256<float> d)
        {
            Transpose(ref a, ref b, ref c, ref d);
            Split(a, f + at, f + at + 4 * stride);
            Split(b, f + at + stride, f + at + 5 * stride);
            Split(c, f + at + 2 * stride, f + at + 6 * stride);
            Split(d, f + at + 3 * stride, f + at + 7 * stride);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Unit(ref Vector256<float> x, ref Vector256<float> y, ref Vector256<float> z, ref Vector256<float> w)
        {
            var l2 = x * x + y * y + z * z + w * w;
            var s = Vector256.Create(1f) / Vector256.Sqrt(l2);
            var tiny = Vector256.LessThanOrEqual(l2, Vector256.Create(1e-30f));
            x = Vector256.ConditionalSelect(tiny, Vector256<float>.Zero, x * s);
            y = Vector256.ConditionalSelect(tiny, Vector256<float>.Zero, y * s);
            z = Vector256.ConditionalSelect(tiny, Vector256<float>.Zero, z * s);
            w = Vector256.ConditionalSelect(tiny, Vector256.Create(1f), w * s);
        }

        [SkipLocalsInit]
        static int LerpWide(Pose* a, Pose* b, float t, Pose* dst, int count)
        {
            var vt = Vector256.Create(t);
            var sign = Vector256.Create(-0f);
            int i = 0;
            for (; i + 8 <= count; i += 8)
            {
                float* fa = (float*)(a + i), fb = (float*)(b + i), fd = (float*)(dst + i);
                Gather(fa, 0, 7, out var ax, out var ay, out var az, out var aw);
                Gather(fa, 3, 7, out _, out var apx, out var apy, out var apz);
                Gather(fb, 0, 7, out var bx, out var by, out var bz, out var bw);
                Gather(fb, 3, 7, out _, out var bpx, out var bpy, out var bpz);
                var flip = Vector256.LessThan(ax * bx + ay * by + az * bz + aw * bw, Vector256<float>.Zero) & sign;
                bx ^= flip;
                by ^= flip;
                bz ^= flip;
                bw ^= flip;
                var x = ax + (bx - ax) * vt;
                var y = ay + (by - ay) * vt;
                var z = az + (bz - az) * vt;
                var w = aw + (bw - aw) * vt;
                Unit(ref x, ref y, ref z, ref w);
                var px = apx + (bpx - apx) * vt;
                var py = apy + (bpy - apy) * vt;
                var pz = apz + (bpz - apz) * vt;
                Scatter(fd, 0, 7, x, y, z, w);
                Scatter(fd, 3, 7, w, px, py, pz);
            }
            return i;
        }

        [SkipLocalsInit]
        static int DecayWide(PoseOffset* offsets, int count, float keep)
        {
            var k = Vector256.Create(keep);
            var zero = Vector256<float>.Zero;
            var snapP = Vector256.Create(PositionSnap);
            var snapR = Vector256.Create(RotationSnap);
            int i = 0;
            for (; i + 8 <= count; i += 8)
            {
                float* f = (float*)(offsets + i);
                Gather(f, 0, 6, out var px, out var py, out var pz, out _);
                Gather(f, 2, 6, out _, out var rx, out var ry, out var rz);
                px *= k;
                py *= k;
                pz *= k;
                rx *= k;
                ry *= k;
                rz *= k;
                var p0 = Vector256.LessThan(px * px + py * py + pz * pz, snapP);
                var r0 = Vector256.LessThan(rx * rx + ry * ry + rz * rz, snapR);
                px = Vector256.ConditionalSelect(p0, zero, px);
                py = Vector256.ConditionalSelect(p0, zero, py);
                pz = Vector256.ConditionalSelect(p0, zero, pz);
                rx = Vector256.ConditionalSelect(r0, zero, rx);
                ry = Vector256.ConditionalSelect(r0, zero, ry);
                rz = Vector256.ConditionalSelect(r0, zero, rz);
                Scatter(f, 0, 6, px, py, pz, rx);
                Scatter(f, 2, 6, pz, rx, ry, rz);
            }
            return i;
        }

        [SkipLocalsInit]
        static int ApplyWide(Pose* poses, PoseOffset* offsets, Pose* dst, int count)
        {
            var zero = Vector256<float>.Zero;
            var one = Vector256.Create(1f);
            int i = 0;
            for (; i + 8 <= count; i += 8)
            {
                float* fp = (float*)(poses + i), fo = (float*)(offsets + i), fd = (float*)(dst + i);
                Gather(fp, 0, 7, out var bx, out var by, out var bz, out var bw);
                Gather(fp, 3, 7, out _, out var px, out var py, out var pz);
                Gather(fo, 0, 6, out var ox, out var oy, out var oz, out _);
                Gather(fo, 2, 6, out _, out var rx, out var ry, out var rz);
                var still = Vector256.Equals(rx, zero) & Vector256.Equals(ry, zero) & Vector256.Equals(rz, zero);
                var rest = one - (rx * rx + ry * ry + rz * rz);
                var aw = Vector256.Sqrt(Vector256.ConditionalSelect(Vector256.GreaterThan(rest, zero), rest, zero));
                var x = aw * bx + rx * bw + ry * bz - rz * by;
                var y = aw * by - rx * bz + ry * bw + rz * bx;
                var z = aw * bz + rx * by - ry * bx + rz * bw;
                var w = aw * bw - rx * bx - ry * by - rz * bz;
                Unit(ref x, ref y, ref z, ref w);
                x = Vector256.ConditionalSelect(still, bx, x);
                y = Vector256.ConditionalSelect(still, by, y);
                z = Vector256.ConditionalSelect(still, bz, z);
                w = Vector256.ConditionalSelect(still, bw, w);
                var moved = Not(Vector256.Equals(ox, zero) & Vector256.Equals(oy, zero) & Vector256.Equals(oz, zero));
                px = Vector256.ConditionalSelect(moved, px + ox, px);
                py = Vector256.ConditionalSelect(moved, py + oy, py);
                pz = Vector256.ConditionalSelect(moved, pz + oz, pz);
                Scatter(fd, 0, 7, x, y, z, w);
                Scatter(fd, 3, 7, w, px, py, pz);
            }
            return i;
        }
#endif
    }
}
