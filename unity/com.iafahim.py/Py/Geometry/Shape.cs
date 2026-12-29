using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public enum ShapeType : byte
    {
        Sphere,
        Capsule,
        Box,
        Cylinder,
        ConvexHull,
        Triangle,
        Quad,
        Mesh,
        Heightfield,
        Compound
    }

    [Serializable]
    public struct MassProperties
    {
        public Pose InertiaFrame;
        public V3 InertiaTensor;
        public float Volume;
        public float AngularExpansion;

        public static MassProperties UnitSphere => new MassProperties
        {
            InertiaFrame = Pose.Identity,
            InertiaTensor = new V3(0.4f),
            Volume = 4f / 3f * M.Pi,
            AngularExpansion = 0f
        };
    }

    [Serializable]
    public struct Shape
    {
        public ShapeType Type;
        public float Radius;
        public V3 A;
        public V3 B;
        public V3 C;
        public V3 D;
        public Q Orientation;
        public int Data;
        public int Count;
        public int Data2;
        public int Count2;
        public Aabb LocalBounds;
        public MassProperties Mass;

        public readonly bool IsConvex
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Type <= ShapeType.Quad;
        }

        public readonly V3 BoxCenter => A;
        public readonly V3 BoxHalfExtents => B;
        public readonly V3 SphereCenter => A;
        public readonly V3 CapsuleV0 => A;
        public readonly V3 CapsuleV1 => B;
    }

    [Serializable]
    public struct HullFace
    {
        public V3 Normal;
        public float Distance;
        public int FirstIndex;
        public int Count;
    }

    [Serializable]
    public struct Tri
    {
        public int I0;
        public int I1;
        public int I2;
        public ushort Material;
        public ushort Flags;
    }

    [Serializable]
    public struct ChildShape
    {
        public Pose Local;
        public int Shape;
    }

    [Serializable]
    public struct TreeNode
    {
        public Aabb Bounds;
        public int Left;
        public int Right;
        public int First;
        public int Count;

        public readonly bool IsLeaf
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Count > 0;
        }
    }
}
