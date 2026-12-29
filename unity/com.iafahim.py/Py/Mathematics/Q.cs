using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct Q : IEquatable<Q>
    {
        public float x;
        public float y;
        public float z;
        public float w;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Q(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public static Q Identity => new Q(0f, 0f, 0f, 1f);

        public readonly V3 Xyz
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => new V3(x, y, z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q operator *(Q a, Q b) => new Q(
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator *(Q q, V3 v)
        {
            var u = new V3(q.x, q.y, q.z);
            var t = M.Cross(u, v) * 2f;
            return v + t * q.w + M.Cross(u, t);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Equals(Q other) => x == other.x && y == other.y && z == other.z && w == other.w;

        public override readonly bool Equals(object? obj) => obj is Q other && Equals(other);

        public override readonly int GetHashCode() => HashCode.Combine(x, y, z, w);

        public override readonly string ToString() => FormattableString.Invariant($"({x}, {y}, {z}, {w})");
    }

    [Serializable]
    public struct Pose : IEquatable<Pose>
    {
        public Q rot;
        public V3 pos;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Pose(Q rot, V3 pos)
        {
            this.rot = rot;
            this.pos = pos;
        }

        public static Pose Identity => new Pose(Q.Identity, default);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 Apply(V3 p) => rot * p + pos;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 Rotate(V3 d) => rot * d;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 InverseApply(V3 p) => M.Conjugate(rot) * (p - pos);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 InverseRotate(V3 d) => M.Conjugate(rot) * d;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly Pose Inverse()
        {
            var inv = M.Conjugate(rot);
            return new Pose(inv, -(inv * pos));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose operator *(Pose a, Pose b) => new Pose(a.rot * b.rot, a.rot * b.pos + a.pos);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Equals(Pose other) => rot.Equals(other.rot) && pos.Equals(other.pos);

        public override readonly bool Equals(object? obj) => obj is Pose other && Equals(other);

        public override readonly int GetHashCode() => HashCode.Combine(rot, pos);
    }

    [Serializable]
    public struct M3
    {
        public V3 c0;
        public V3 c1;
        public V3 c2;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public M3(V3 c0, V3 c1, V3 c2)
        {
            this.c0 = c0;
            this.c1 = c1;
            this.c2 = c2;
        }

        public static M3 Identity => new M3(V3.Right, V3.Up, V3.Forward);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M3 FromQ(Q q)
        {
            float x2 = q.x + q.x, y2 = q.y + q.y, z2 = q.z + q.z;
            float xx = q.x * x2, yy = q.y * y2, zz = q.z * z2;
            float xy = q.x * y2, xz = q.x * z2, yz = q.y * z2;
            float wx = q.w * x2, wy = q.w * y2, wz = q.w * z2;
            return new M3(
                new V3(1f - (yy + zz), xy + wz, xz - wy),
                new V3(xy - wz, 1f - (xx + zz), yz + wx),
                new V3(xz + wy, yz - wx, 1f - (xx + yy)));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator *(M3 m, V3 v) => m.c0 * v.x + m.c1 * v.y + m.c2 * v.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M3 operator *(M3 a, M3 b) => new M3(a * b.c0, a * b.c1, a * b.c2);

        public readonly M3 Transpose() => new M3(
            new V3(c0.x, c1.x, c2.x),
            new V3(c0.y, c1.y, c2.y),
            new V3(c0.z, c1.z, c2.z));
    }
}
