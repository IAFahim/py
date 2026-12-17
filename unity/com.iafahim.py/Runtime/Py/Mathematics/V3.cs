using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct V3 : IEquatable<V3>
    {
        public float x;
        public float y;
        public float z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public V3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public V3(float s)
        {
            x = s;
            y = s;
            z = s;
        }

        public static V3 Zero => default;
        public static V3 One => new V3(1f, 1f, 1f);
        public static V3 Up => new V3(0f, 1f, 0f);
        public static V3 Down => new V3(0f, -1f, 0f);
        public static V3 Right => new V3(1f, 0f, 0f);
        public static V3 Left => new V3(-1f, 0f, 0f);
        public static V3 Forward => new V3(0f, 0f, 1f);
        public static V3 Back => new V3(0f, 0f, -1f);

        public float this[int i]
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            readonly get => i == 0 ? x : i == 1 ? y : z;
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set
            {
                if (i == 0) x = value;
                else if (i == 1) y = value;
                else z = value;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator +(V3 a, V3 b) => new V3(a.x + b.x, a.y + b.y, a.z + b.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator -(V3 a, V3 b) => new V3(a.x - b.x, a.y - b.y, a.z - b.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator -(V3 a) => new V3(-a.x, -a.y, -a.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator *(V3 a, float s) => new V3(a.x * s, a.y * s, a.z * s);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator *(float s, V3 a) => new V3(a.x * s, a.y * s, a.z * s);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator *(V3 a, V3 b) => new V3(a.x * b.x, a.y * b.y, a.z * b.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator /(V3 a, float s) => new V3(a.x / s, a.y / s, a.z / s);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 operator /(V3 a, V3 b) => new V3(a.x / b.x, a.y / b.y, a.z / b.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Equals(V3 other) => x == other.x && y == other.y && z == other.z;

        public override readonly bool Equals(object? obj) => obj is V3 other && Equals(other);

        public override readonly int GetHashCode() => HashCode.Combine(x, y, z);

        public override readonly string ToString() => FormattableString.Invariant($"({x}, {y}, {z})");
    }
}
