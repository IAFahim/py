using System;

namespace Py
{
    public unsafe partial struct ShapeStore
    {
        public int AddClosedMesh(ReadOnlySpan<V3> vertices, ReadOnlySpan<int> indices, float radius = 0f) =>
            AddClosedMesh(vertices, indices, default, radius);

        public int AddClosedMesh(ReadOnlySpan<V3> vertices, ReadOnlySpan<int> indices, ReadOnlySpan<ushort> triangleMaterials, float radius = 0f)
        {
            int vbase = Vertices.Length;
            int id = AddMesh(vertices, indices, triangleMaterials, radius);
            ref var s = ref Shapes.Ptr[id];
            s.Mass = ClosedMeshMass(Vertices.Ptr + vbase, vertices.Length, Triangles.Ptr + s.Data2, s.Count2, vbase, s.LocalBounds, out bool inward);
            if (inward)
            {
                var t = Triangles.Ptr + s.Data2;
                for (int i = 0; i < s.Count2; i++) (t[i].I1, t[i].I2) = (t[i].I2, t[i].I1);
            }
            return id;
        }

        public readonly MassProperties MeshMass(int shape)
        {
            ref var s = ref Shapes.Ptr[shape];
            if (s.Type != ShapeType.Mesh || s.Count2 == 0) return s.Mass;
            var t = Triangles.Ptr + s.Data2;
            int lo = int.MaxValue, hi = -1;
            for (int i = 0; i < s.Count2; i++)
            {
                lo = Math.Min(lo, Math.Min(t[i].I0, Math.Min(t[i].I1, t[i].I2)));
                hi = Math.Max(hi, Math.Max(t[i].I0, Math.Max(t[i].I1, t[i].I2)));
            }
            return ClosedMeshMass(Vertices.Ptr + lo, hi - lo + 1, t, s.Count2, lo, s.LocalBounds, out _);
        }

        public static MassProperties ClosedMeshMass(V3* vertices, int vertexCount, Tri* triangles, int triangleCount, int indexBase, Aabb bounds, out bool inward)
        {
            var refPoint = default(V3);
            for (int i = 0; i < vertexCount; i++) refPoint += vertices[i];
            if (vertexCount > 0) refPoint /= vertexCount;
            var sums = default(MassSums);
            for (int i = 0; i < triangleCount; i++)
            {
                ref var t = ref triangles[i];
                sums.Add(vertices[t.I0 - indexBase] - refPoint, vertices[t.I1 - indexBase] - refPoint, vertices[t.I2 - indexBase] - refPoint);
            }
            inward = sums.Vol < 0.0;
            if (inward) sums.Negate();
            return FinishMass(ref sums, refPoint, vertices, vertexCount, bounds);
        }
    }
}
