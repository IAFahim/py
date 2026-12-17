using System;

namespace Unity.Mathematics
{
    public struct float3 : IEquatable<float3>
    {
        public float x;
        public float y;
        public float z;

        public float3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static readonly float3 zero = default;

        public static float3 operator +(float3 a, float3 b) => new float3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static float3 operator -(float3 a, float3 b) => new float3(a.x - b.x, a.y - b.y, a.z - b.z);
        public static float3 operator *(float3 a, float b) => new float3(a.x * b, a.y * b, a.z * b);
        public bool Equals(float3 o) => x == o.x && y == o.y && z == o.z;
        public override bool Equals(object? o) => o is float3 f && Equals(f);
        public override int GetHashCode() => HashCode.Combine(x, y, z);
    }

    public struct float4 : IEquatable<float4>
    {
        public float x;
        public float y;
        public float z;
        public float w;

        public float4(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public bool Equals(float4 o) => x == o.x && y == o.y && z == o.z && w == o.w;
        public override bool Equals(object? o) => o is float4 f && Equals(f);
        public override int GetHashCode() => HashCode.Combine(x, y, z, w);
    }

    public struct quaternion : IEquatable<quaternion>
    {
        public float4 value;

        public quaternion(float x, float y, float z, float w) => value = new float4(x, y, z, w);

        public static readonly quaternion identity = new quaternion(0f, 0f, 0f, 1f);

        public static quaternion RotateY(float angle) => new quaternion(0f, MathF.Sin(angle * 0.5f), 0f, MathF.Cos(angle * 0.5f));

        public bool Equals(quaternion o) => value.Equals(o.value);
        public override bool Equals(object? o) => o is quaternion q && Equals(q);
        public override int GetHashCode() => value.GetHashCode();
    }

    public struct RigidTransform
    {
        public quaternion rot;
        public float3 pos;

        public RigidTransform(quaternion rotation, float3 translation)
        {
            rot = rotation;
            pos = translation;
        }

        public static readonly RigidTransform identity = new RigidTransform(quaternion.identity, float3.zero);
    }
}
