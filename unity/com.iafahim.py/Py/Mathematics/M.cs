using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public static class M
    {
        public const float Pi = 3.14159265358979f;
        public const float HalfPi = 1.57079632679490f;
        public const float TwoPi = 6.28318530717959f;
        public const float Epsilon = 1.1920929e-7f;
        public const float DegToRad = 0.0174532925199433f;
        public const float RadToDeg = 57.2957795130823f;

        const float PioTwoHi = 1.5707963705062866f;
        const float PioTwoLo = -4.371139000186241e-8f;
        const float TwoOverPi = 0.636619772367581f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Dot(V3 a, V3 b) => a.x * b.x + a.y * b.y + a.z * b.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Cross(V3 a, V3 b) => new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float LengthSq(V3 a) => a.x * a.x + a.y * a.y + a.z * a.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Length(V3 a) => MathF.Sqrt(LengthSq(a));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float DistanceSq(V3 a, V3 b) => LengthSq(a - b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Distance(V3 a, V3 b) => MathF.Sqrt(LengthSq(a - b));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Normalize(V3 a) => a * (1f / MathF.Sqrt(LengthSq(a)));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 NormalizeSafe(V3 a, V3 fallback = default)
        {
            float l2 = LengthSq(a);
            return l2 > 1e-24f ? a * (1f / MathF.Sqrt(l2)) : fallback;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Min(V3 a, V3 b) => new V3(Min(a.x, b.x), Min(a.y, b.y), Min(a.z, b.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Max(V3 a, V3 b) => new V3(Max(a.x, b.x), Max(a.y, b.y), Max(a.z, b.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Abs(V3 a) => new V3(MathF.Abs(a.x), MathF.Abs(a.y), MathF.Abs(a.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Min(float a, float b)
        {
#if NET
            if (Sse.IsSupported) return Sse.MinScalar(Vector128.CreateScalarUnsafe(a), Vector128.CreateScalarUnsafe(b)).ToScalar();
#endif
            return a < b ? a : b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static float Above(float o, float inv) => MathF.Abs(inv) < float.PositiveInfinity ? o : o + Max(MathF.Abs(o) * 1.1920929E-7f, 1.17549435E-38f);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static float Below(float o, float inv) => MathF.Abs(inv) < float.PositiveInfinity ? o : o - Max(MathF.Abs(o) * 1.1920929E-7f, 1.17549435E-38f);

        public static int TrailingZeros(ulong v)
        {
#if NET
            return System.Numerics.BitOperations.TrailingZeroCount(v);
#else
            if (v == 0) return 64;
            return DeBruijn64[(int)(((v & (~v + 1)) * 0x03f79d71b4cb0a89ul) >> 58)];
#endif
        }

#if !NET
        static readonly byte[] DeBruijn64 =
        {
            0, 1, 48, 2, 57, 49, 28, 3, 61, 58, 50, 42, 38, 29, 17, 4,
            62, 55, 59, 36, 53, 51, 43, 22, 45, 39, 33, 30, 24, 18, 12, 5,
            63, 47, 56, 27, 60, 41, 37, 16, 54, 35, 52, 21, 44, 32, 23, 11,
            46, 26, 40, 15, 34, 20, 31, 10, 25, 14, 19, 9, 13, 8, 7, 6
        };
#endif

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Max(float a, float b)
        {
#if NET
            if (Sse.IsSupported) return Sse.MaxScalar(Vector128.CreateScalarUnsafe(a), Vector128.CreateScalarUnsafe(b)).ToScalar();
#endif
            return a > b ? a : b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Min(int a, int b) => a < b ? a : b;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Max(int a, int b) => a > b ? a : b;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Clamp(float v, float lo, float hi) => v < lo ? lo : v > hi ? hi : v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Saturate(float v) => v < 0f ? 0f : v > 1f ? 1f : v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Lerp(float a, float b, float t) => a + (b - a) * t;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Lerp(V3 a, V3 b, float t) => a + (b - a) * t;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Sign(float v) => v > 0f ? 1f : v < 0f ? -1f : 0f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float CMax(V3 a) => Max(Max(a.x, a.y), a.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float CMin(V3 a) => Min(Min(a.x, a.y), a.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 ProjectOnPlane(V3 v, V3 n) => v - n * Dot(v, n);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Project(V3 v, V3 onNormal) => onNormal * Dot(v, onNormal);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 ClampLength(V3 v, float max)
        {
            float l2 = LengthSq(v);
            return l2 > max * max ? v * (max / MathF.Sqrt(l2)) : v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q Conjugate(Q q) => new Q(-q.x, -q.y, -q.z, q.w);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Dot(Q a, Q b) => a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q Normalize(Q q)
        {
            float l2 = Dot(q, q);
            if (l2 <= 1e-30f) return Q.Identity;
            float s = 1f / MathF.Sqrt(l2);
            return new Q(q.x * s, q.y * s, q.z * s, q.w * s);
        }

        public static Q AxisAngle(V3 unitAxis, float angle)
        {
            SinCos(angle * 0.5f, out float s, out float c);
            return new Q(unitAxis.x * s, unitAxis.y * s, unitAxis.z * s, c);
        }

        public static Q FromTo(V3 fromUnit, V3 toUnit)
        {
            float d = Dot(fromUnit, toUnit);
            if (d < -0.999999f)
            {
                var axis = Cross(V3.Right, fromUnit);
                if (LengthSq(axis) < 1e-6f) axis = Cross(V3.Up, fromUnit);
                return AxisAngle(Normalize(axis), Pi);
            }
            var c = Cross(fromUnit, toUnit);
            return Normalize(new Q(c.x, c.y, c.z, 1f + d));
        }

        public static Q LookRotation(V3 forward, V3 up)
        {
            var f = Normalize(forward);
            var r = NormalizeSafe(Cross(up, f), V3.Right);
            var u = Cross(f, r);
            return FromBasis(r, u, f);
        }

        public static Q FromBasis(V3 c0, V3 c1, V3 c2)
        {
            float trace = c0.x + c1.y + c2.z;
            Q q;
            if (trace > 0f)
            {
                float s = MathF.Sqrt(trace + 1f) * 2f;
                q = new Q((c1.z - c2.y) / s, (c2.x - c0.z) / s, (c0.y - c1.x) / s, 0.25f * s);
            }
            else if (c0.x > c1.y && c0.x > c2.z)
            {
                float s = MathF.Sqrt(1f + c0.x - c1.y - c2.z) * 2f;
                q = new Q(0.25f * s, (c1.x + c0.y) / s, (c2.x + c0.z) / s, (c1.z - c2.y) / s);
            }
            else if (c1.y > c2.z)
            {
                float s = MathF.Sqrt(1f + c1.y - c0.x - c2.z) * 2f;
                q = new Q((c1.x + c0.y) / s, 0.25f * s, (c2.y + c1.z) / s, (c2.x - c0.z) / s);
            }
            else
            {
                float s = MathF.Sqrt(1f + c2.z - c0.x - c1.y) * 2f;
                q = new Q((c2.x + c0.z) / s, (c2.y + c1.z) / s, 0.25f * s, (c0.y - c1.x) / s);
            }
            return Normalize(q);
        }

        public static Q Integrate(Q q, V3 angularVelocity, float dt)
        {
            var h = angularVelocity * (dt * 0.5f);
            var dq = new Q(h.x, h.y, h.z, 0f) * q;
            return Normalize(new Q(q.x + dq.x, q.y + dq.y, q.z + dq.z, q.w + dq.w));
        }

        public static Q Slerp(Q a, Q b, float t)
        {
            float d = Dot(a, b);
            if (d < 0f)
            {
                b = new Q(-b.x, -b.y, -b.z, -b.w);
                d = -d;
            }
            if (d > 0.9995f)
                return Normalize(new Q(Lerp(a.x, b.x, t), Lerp(a.y, b.y, t), Lerp(a.z, b.z, t), Lerp(a.w, b.w, t)));
            float th = Acos(d);
            float s = Sin(th);
            float wa = Sin((1f - t) * th) / s;
            float wb = Sin(t * th) / s;
            return new Q(a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb);
        }

        public static V3 AngularDelta(Q from, Q to)
        {
            var d = to * Conjugate(from);
            if (d.w < 0f) d = new Q(-d.x, -d.y, -d.z, -d.w);
            var v = new V3(d.x, d.y, d.z);
            float s = Length(v);
            if (s < 1e-9f) return v * 2f;
            float angle = 2f * Atan2(s, d.w);
            return v * (angle / s);
        }

        public static float AngleBetween(V3 a, V3 b)
        {
            return Atan2(Length(Cross(a, b)), Dot(a, b));
        }

        public static void SinCos(float x, out float s, out float c)
        {
            float k = MathF.Floor(x * TwoOverPi + 0.5f);
            float r = x - k * PioTwoHi;
            r -= k * PioTwoLo;
            float r2 = r * r;
            float sp = r + r * r2 * (-0.166666597127914f + r2 * (0.00833307858556509f + r2 * -0.000195169282960705f));
            float cp = 1f + r2 * (-0.5f + r2 * (0.0416666232049465f + r2 * (-0.00138873036485165f + r2 * 0.0000243904487962774f)));
            int q = (int)(k - 4f * MathF.Floor(k * 0.25f)) & 3;
            switch (q)
            {
                case 0:
                    s = sp;
                    c = cp;
                    break;
                case 1:
                    s = cp;
                    c = -sp;
                    break;
                case 2:
                    s = -sp;
                    c = -cp;
                    break;
                default:
                    s = -cp;
                    c = sp;
                    break;
            }
        }

        public static float Sin(float x)
        {
            SinCos(x, out float s, out _);
            return s;
        }

        public static float Cos(float x)
        {
            SinCos(x, out _, out float c);
            return c;
        }

        public static float Tan(float x)
        {
            SinCos(x, out float s, out float c);
            return s / c;
        }

        public static float Atan(float x)
        {
            float a = MathF.Abs(x);
            float y0 = 0f;
            if (a > 2.414213562373095f)
            {
                y0 = HalfPi;
                a = -1f / a;
            }
            else if (a > 0.4142135623730950f)
            {
                y0 = 0.785398163397448f;
                a = (a - 1f) / (a + 1f);
            }
            float z = a * a;
            float r = y0 + ((((0.0805374449538f * z - 0.138776856032f) * z + 0.199777106478f) * z - 0.333329491539f) * z * a + a);
            return x < 0f ? -r : r;
        }

        public static float Atan2(float y, float x)
        {
            if (x > 0f) return Atan(y / x);
            if (x < 0f) return y >= 0f ? Atan(y / x) + Pi : Atan(y / x) - Pi;
            if (y > 0f) return HalfPi;
            if (y < 0f) return -HalfPi;
            return 0f;
        }

        public static float Acos(float x)
        {
            x = Clamp(x, -1f, 1f);
            return Atan2(MathF.Sqrt((1f - x) * (1f + x)), x);
        }

        public static float Asin(float x)
        {
            x = Clamp(x, -1f, 1f);
            return Atan2(x, MathF.Sqrt((1f - x) * (1f + x)));
        }

        public static void OrthonormalBasis(V3 n, out V3 t1, out V3 t2)
        {
            if (MathF.Abs(n.x) > 0.57735f)
                t1 = Normalize(new V3(n.y, -n.x, 0f));
            else
                t1 = Normalize(new V3(0f, n.z, -n.y));
            t2 = Cross(n, t1);
        }

        public static Q EulerXyz(V3 radians)
        {
            SinCos(radians.x * 0.5f, out float sx, out float cx);
            SinCos(radians.y * 0.5f, out float sy, out float cy);
            SinCos(radians.z * 0.5f, out float sz, out float cz);
            var qx = new Q(sx, 0f, 0f, cx);
            var qy = new Q(0f, sy, 0f, cy);
            var qz = new Q(0f, 0f, sz, cz);
            return qz * qy * qx;
        }
    }
}
