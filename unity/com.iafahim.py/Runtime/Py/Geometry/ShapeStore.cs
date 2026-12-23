using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct ShapeStore : IDisposable
    {
        public Buf<Shape> Shapes;
        public Buf<V3> Vertices;
        public Buf<HullFace> Faces;
        public Buf<int> FaceIndices;
        public Buf<Tri> Triangles;
        public AlignedBuf<WideNode> Nodes;
        public Buf<int> NodeItems;
        public Buf<float> Heights;
        public Buf<ChildShape> Children;
        internal Buf<ushort> CellMaterials;
        internal Buf<ushort> ChildMaterials;
        internal int MaterialTriangles;

        internal readonly bool HasSurfaceMaterials => MaterialTriangles != 0 || CellMaterials.Length != 0 || ChildMaterials.Length != 0;

        public static ShapeStore Create()
        {
            var s = default(ShapeStore);
            s.Shapes = new Buf<Shape>(16);
            return s;
        }

        public readonly ref Shape this[int id] => ref Shapes.Ptr[id];

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly ushort HitMaterial(int shape, int key, ushort fallback)
        {
            if (!HasSurfaceMaterials) return fallback;
            ref var s = ref Shapes.Ptr[shape];
            if (s.Type != ShapeType.Mesh)
                return s.Type < ShapeType.Heightfield ? fallback : ContainerHitMaterial(s, key, fallback);
            if ((uint)key >= (uint)s.Count2) return fallback;
            ushort material = Triangles.Ptr[s.Data2 + key].Material;
            return material == 0 ? fallback : material;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        readonly ushort ContainerHitMaterial(in Shape shape, int key, ushort fallback) =>
            Surface(shape, null, CellMaterials.Ptr, ChildMaterials).Resolve(key, fallback);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static SurfaceMaterialLookup Surface(in Shape shape, Tri* triangles, ushort* cells, in Buf<ushort> children)
        {
            if (shape.Type == ShapeType.Mesh)
                return new SurfaceMaterialLookup { Triangles = triangles + shape.Data2, Count = shape.Count2 };
            if (shape.Type == ShapeType.Heightfield && shape.Data2 != 0)
                return new SurfaceMaterialLookup { Materials = cells + shape.Data2 - 1, Count = (shape.Count - 1) * (shape.Count2 - 1), KeyShift = 1 };
            if (shape.Type == ShapeType.Compound && shape.Data2 < children.Length)
                return new SurfaceMaterialLookup { Materials = children.Ptr + shape.Data2, Count = shape.Count2 };
            return default;
        }

        public int AddSphere(V3 center, float radius)
        {
            var s = default(Shape);
            s.Type = ShapeType.Sphere;
            s.A = center;
            s.Radius = radius;
            s.Orientation = Q.Identity;
            s.LocalBounds = new Aabb(center - new V3(radius), center + new V3(radius));
            float r2 = radius * radius;
            s.Mass = new MassProperties
            {
                InertiaFrame = new Pose(Q.Identity, center),
                InertiaTensor = new V3(0.4f * r2),
                Volume = 4f / 3f * M.Pi * r2 * radius,
                AngularExpansion = 0f
            };
            return Shapes.Add(s);
        }

        public int AddCapsule(V3 v0, V3 v1, float radius)
        {
            var s = default(Shape);
            s.Type = ShapeType.Capsule;
            s.A = v0;
            s.B = v1;
            s.Radius = radius;
            s.Orientation = Q.Identity;
            s.LocalBounds = new Aabb(M.Min(v0, v1) - new V3(radius), M.Max(v0, v1) + new V3(radius));
            s.Mass = CapsuleMass(v0, v1, radius);
            return Shapes.Add(s);
        }

        public int AddBox(V3 center, V3 halfExtents, Q orientation, float bevelRadius = 0f)
        {
            var s = default(Shape);
            s.Type = ShapeType.Box;
            s.A = center;
            s.B = halfExtents;
            s.Orientation = orientation;
            s.Radius = M.Min(bevelRadius, M.CMin(halfExtents));
            s.LocalBounds = Aabb.Transform(new Pose(orientation, center), new Aabb(-halfExtents, halfExtents));
            var size = halfExtents * 2f;
            float x2 = size.x * size.x, y2 = size.y * size.y, z2 = size.z * size.z;
            s.Mass = new MassProperties
            {
                InertiaFrame = new Pose(orientation, center),
                InertiaTensor = new V3((y2 + z2) / 12f, (x2 + z2) / 12f, (x2 + y2) / 12f),
                Volume = size.x * size.y * size.z,
                AngularExpansion = M.Length(halfExtents)
            };
            return Shapes.Add(s);
        }

        public int AddCylinder(V3 center, Q orientation, float radius, float halfHeight, int sideCount = 20, float bevelRadius = 0f)
        {
            var s = default(Shape);
            s.Type = ShapeType.Cylinder;
            s.A = center;
            s.Orientation = orientation;
            s.C = new V3(radius, halfHeight, sideCount < 3 ? 3 : sideCount);
            s.Radius = M.Min(bevelRadius, M.Min(radius, halfHeight));
            s.LocalBounds = Aabb.Transform(new Pose(orientation, center), new Aabb(new V3(-radius, -halfHeight, -radius), new V3(radius, halfHeight, radius)));
            float h = halfHeight * 2f, r2 = radius * radius;
            s.Mass = new MassProperties
            {
                InertiaFrame = new Pose(orientation, center),
                InertiaTensor = new V3((3f * r2 + h * h) / 12f, 0.5f * r2, (3f * r2 + h * h) / 12f),
                Volume = M.Pi * r2 * h,
                AngularExpansion = MathF.Sqrt(r2 + halfHeight * halfHeight)
            };
            return Shapes.Add(s);
        }

        public int AddTriangle(V3 a, V3 b, V3 c, float radius = 0f)
        {
            var s = default(Shape);
            s.Type = ShapeType.Triangle;
            s.A = a;
            s.B = b;
            s.C = c;
            s.Radius = radius;
            s.Orientation = Q.Identity;
            var bb = new Aabb(M.Min(M.Min(a, b), c), M.Max(M.Max(a, b), c));
            s.LocalBounds = bb.Expanded(radius);
            s.Mass = new MassProperties { InertiaFrame = new Pose(Q.Identity, (a + b + c) / 3f), InertiaTensor = new V3(1f), Volume = 0f };
            return Shapes.Add(s);
        }

        public static MassProperties CapsuleMass(V3 v0, V3 v1, float radius)
        {
            var axis = v1 - v0;
            float h = M.Length(axis);
            float r2 = radius * radius;
            float cyl = M.Pi * r2 * h;
            float hemi = 2f / 3f * M.Pi * r2 * radius;
            float vol = cyl + 2f * hemi;
            float iAxis = (cyl * r2 * 0.5f + 2f * hemi * r2 * 0.4f) / vol;
            float iPerp = (cyl * (r2 * 0.25f + h * h / 12f) + 2f * hemi * (r2 * 0.4f + h * h * 0.25f + 3f * h * radius / 8f)) / vol;
            var rot = h > 1e-6f ? M.FromTo(V3.Up, axis / h) : Q.Identity;
            return new MassProperties
            {
                InertiaFrame = new Pose(rot, (v0 + v1) * 0.5f),
                InertiaTensor = new V3(iPerp, iAxis, iPerp),
                Volume = vol,
                AngularExpansion = h * 0.5f
            };
        }

        public void Dispose()
        {
            Shapes.Dispose();
            Vertices.Dispose();
            Faces.Dispose();
            FaceIndices.Dispose();
            Triangles.Dispose();
            Nodes.Dispose();
            NodeItems.Dispose();
            Heights.Dispose();
            Children.Dispose();
            CellMaterials.Dispose();
            ChildMaterials.Dispose();
        }
    }

    internal unsafe struct SurfaceMaterialLookup
    {
        public Tri* Triangles;
        public ushort* Materials;
        public int Count;
        public int KeyShift;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly ushort Read(int key)
        {
            int index = key >> KeyShift;
            if ((uint)index >= (uint)Count) return 0;
            return Triangles != null ? Triangles[index].Material : Materials[index];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly ushort Resolve(int key, ushort fallback)
        {
            ushort material = Read(key);
            return material == 0 ? fallback : material;
        }
    }
}
