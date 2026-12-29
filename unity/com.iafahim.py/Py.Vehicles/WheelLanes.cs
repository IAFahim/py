using System;
using System.Runtime.CompilerServices;
#if NET8_0_OR_GREATER
using System.Runtime.Intrinsics;
using F4 = System.Runtime.Intrinsics.Vector128<float>;
using M4 = System.Runtime.Intrinsics.Vector128<float>;
#else
using F4 = Py.Vehicles.Scalar4;
using M4 = Py.Vehicles.Mask4;
#endif

namespace Py.Vehicles
{
#if NET8_0_OR_GREATER
    internal static class Wide
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Splat(float value) => Vector128.Create(value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Of(float a, float b, float c, float d) => Vector128.Create(a, b, c, d);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Get(F4 v, int lane) => v.GetElement(lane);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Abs(F4 v) => Vector128.Abs(v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Lt(F4 a, F4 b) => Vector128.LessThan(a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Le(F4 a, F4 b) => Vector128.LessThanOrEqual(a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Gt(F4 a, F4 b) => Vector128.GreaterThan(a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Ge(F4 a, F4 b) => Vector128.GreaterThanOrEqual(a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Not(M4 mask) => mask ^ M4.AllBitsSet;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Select(M4 mask, F4 yes, F4 no) => Vector128.ConditionalSelect(mask, yes, no);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Mask(bool a, bool b, bool c, bool d) =>
            Vector128.Create(a ? -1 : 0, b ? -1 : 0, c ? -1 : 0, d ? -1 : 0).AsSingle();

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Any(M4 mask) => Vector128.ExtractMostSignificantBits(mask) != 0u;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Bit(M4 mask, int lane) => ((Vector128.ExtractMostSignificantBits(mask) >> lane) & 1u) != 0u;
    }
#else
    internal readonly struct Mask4
    {
        public readonly bool A;
        public readonly bool B;
        public readonly bool C;
        public readonly bool D;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Mask4(bool a, bool b, bool c, bool d)
        {
            A = a;
            B = b;
            C = c;
            D = d;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Mask4 operator &(Mask4 x, Mask4 y) => new Mask4(x.A & y.A, x.B & y.B, x.C & y.C, x.D & y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Mask4 operator |(Mask4 x, Mask4 y) => new Mask4(x.A | y.A, x.B | y.B, x.C | y.C, x.D | y.D);
    }

    internal readonly struct Scalar4
    {
        public readonly float A;
        public readonly float B;
        public readonly float C;
        public readonly float D;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Scalar4(float a, float b, float c, float d)
        {
            A = a;
            B = b;
            C = c;
            D = d;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Scalar4 operator +(Scalar4 x, Scalar4 y) => new Scalar4(x.A + y.A, x.B + y.B, x.C + y.C, x.D + y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Scalar4 operator -(Scalar4 x, Scalar4 y) => new Scalar4(x.A - y.A, x.B - y.B, x.C - y.C, x.D - y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Scalar4 operator *(Scalar4 x, Scalar4 y) => new Scalar4(x.A * y.A, x.B * y.B, x.C * y.C, x.D * y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Scalar4 operator /(Scalar4 x, Scalar4 y) => new Scalar4(x.A / y.A, x.B / y.B, x.C / y.C, x.D / y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Scalar4 operator -(Scalar4 x) => new Scalar4(-x.A, -x.B, -x.C, -x.D);
    }

    internal static class Wide
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Splat(float value) => new F4(value, value, value, value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Of(float a, float b, float c, float d) => new F4(a, b, c, d);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float Get(F4 v, int lane) => lane == 0 ? v.A : lane == 1 ? v.B : lane == 2 ? v.C : v.D;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Abs(F4 v) => new F4(MathF.Abs(v.A), MathF.Abs(v.B), MathF.Abs(v.C), MathF.Abs(v.D));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Lt(F4 x, F4 y) => new M4(x.A < y.A, x.B < y.B, x.C < y.C, x.D < y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Le(F4 x, F4 y) => new M4(x.A <= y.A, x.B <= y.B, x.C <= y.C, x.D <= y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Gt(F4 x, F4 y) => new M4(x.A > y.A, x.B > y.B, x.C > y.C, x.D > y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Ge(F4 x, F4 y) => new M4(x.A >= y.A, x.B >= y.B, x.C >= y.C, x.D >= y.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Not(M4 mask) => new M4(!mask.A, !mask.B, !mask.C, !mask.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Select(M4 mask, F4 yes, F4 no) =>
            new F4(mask.A ? yes.A : no.A, mask.B ? yes.B : no.B, mask.C ? yes.C : no.C, mask.D ? yes.D : no.D);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M4 Mask(bool a, bool b, bool c, bool d) => new M4(a, b, c, d);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Any(M4 mask) => mask.A | mask.B | mask.C | mask.D;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Bit(M4 mask, int lane) => lane == 0 ? mask.A : lane == 1 ? mask.B : lane == 2 ? mask.C : mask.D;
    }
#endif

    internal struct L3
    {
        public F4 X;
        public F4 Y;
        public F4 Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public L3(F4 x, F4 y, F4 z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 Splat(V3 v) => new L3(Wide.Splat(v.x), Wide.Splat(v.y), Wide.Splat(v.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 Of(V3 a, V3 b, V3 c, V3 d) =>
            new L3(Wide.Of(a.x, b.x, c.x, d.x), Wide.Of(a.y, b.y, c.y, d.y), Wide.Of(a.z, b.z, c.z, d.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 Lane(int i) => new V3(Wide.Get(X, i), Wide.Get(Y, i), Wide.Get(Z, i));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 operator +(L3 a, L3 b) => new L3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 operator -(L3 a, L3 b) => new L3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 operator *(L3 a, F4 s) => new L3(a.X * s, a.Y * s, a.Z * s);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Dot(L3 a, L3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 Cross(L3 a, L3 b) => new L3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 ProjectOnPlane(L3 v, L3 n)
        {
            F4 d = v.X * n.X + v.Y * n.Y + v.Z * n.Z;
            return new L3(v.X - n.X * d, v.Y - n.Y * d, v.Z - n.Z * d);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static L3 Select(M4 mask, L3 yes, L3 no) =>
            new L3(Wide.Select(mask, yes.X, no.X), Wide.Select(mask, yes.Y, no.Y), Wide.Select(mask, yes.Z, no.Z));
    }

    internal static class Lanes
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Clamp(F4 v, F4 lo, F4 hi) => Wide.Select(Wide.Lt(v, lo), lo, Wide.Select(Wide.Gt(v, hi), hi, v));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Atan(F4 x)
        {
            F4 zero = Wide.Splat(0f);
            F4 one = Wide.Splat(1f);
            F4 a = Wide.Abs(x);
            M4 big = Wide.Gt(a, Wide.Splat(2.414213562373095f));
            M4 mid = Wide.Not(big) & Wide.Gt(a, Wide.Splat(0.4142135623730950f));
            F4 y0 = Wide.Select(big, Wide.Splat(M.HalfPi), Wide.Select(mid, Wide.Splat(0.785398163397448f), zero));
            a = Wide.Select(big, Wide.Splat(-1f) / a, Wide.Select(mid, (a - one) / (a + one), a));
            F4 z = a * a;
            F4 r = y0 + ((((Wide.Splat(0.0805374449538f) * z - Wide.Splat(0.138776856032f)) * z + Wide.Splat(0.199777106478f)) * z - Wide.Splat(0.333329491539f)) * z * a + a);
            return Wide.Select(Wide.Lt(x, zero), -r, r);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static F4 Atan2(F4 y, F4 x)
        {
            F4 zero = Wide.Splat(0f);
            F4 at = Atan(y / x);
            F4 negative = Wide.Select(Wide.Ge(y, zero), at + Wide.Splat(M.Pi), at - Wide.Splat(M.Pi));
            F4 axis = Wide.Select(Wide.Gt(y, zero), Wide.Splat(M.HalfPi), Wide.Select(Wide.Lt(y, zero), Wide.Splat(-M.HalfPi), zero));
            return Wide.Select(Wide.Gt(x, zero), at, Wide.Select(Wide.Lt(x, zero), negative, axis));
        }
    }
}
