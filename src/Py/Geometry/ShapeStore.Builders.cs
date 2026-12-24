using System;

namespace Py
{
    public unsafe partial struct ShapeStore
    {
        public int AddMesh(ReadOnlySpan<V3> vertices, ReadOnlySpan<int> indices, float radius = 0f) =>
            AddMesh(vertices, indices, default, radius);

        public int AddMesh(ReadOnlySpan<V3> vertices, ReadOnlySpan<int> indices, ReadOnlySpan<ushort> triangleMaterials, float radius = 0f)
        {
            int tc = indices.Length / 3;
            if (!triangleMaterials.IsEmpty && triangleMaterials.Length != tc)
                throw new ArgumentException("Supply one material per triangle.", nameof(triangleMaterials));
            int vbase = Vertices.Length;
            for (int i = 0; i < vertices.Length; i++) Vertices.Add(vertices[i]);
            int tbase = Triangles.Length;
            var bounds = new Buf<Aabb>(tc);
            var ids = new Buf<int>(tc);
            var bb = Aabb.Empty;
            for (int t = 0; t < tc; t++)
            {
                var tri = new Tri { I0 = vbase + indices[t * 3], I1 = vbase + indices[t * 3 + 1], I2 = vbase + indices[t * 3 + 2], Material = triangleMaterials.IsEmpty ? (ushort)0 : triangleMaterials[t] };
                Triangles.Add(tri);
                if (tri.Material != 0) MaterialTriangles++;
                var a = Vertices.Ptr[tri.I0];
                var b = Vertices.Ptr[tri.I1];
                var c = Vertices.Ptr[tri.I2];
                var tb = new Aabb(M.Min(M.Min(a, b), c), M.Max(M.Max(a, b), c)).Expanded(radius);
                bounds.Add(tb);
                ids.Add(t);
                bb = Aabb.Union(bb, tb);
            }
            int nodeFirst = AppendTree(bounds.Ptr, ids.Ptr, tc, out int nodeCount);
            bounds.Dispose();
            ids.Dispose();
            var s = default(Shape);
            s.Type = ShapeType.Mesh;
            s.Data = nodeFirst;
            s.Count = nodeCount;
            s.Data2 = tbase;
            s.Count2 = tc;
            s.Radius = radius;
            s.Orientation = Q.Identity;
            s.LocalBounds = bb;
            s.Mass = new MassProperties { InertiaFrame = new Pose(Q.Identity, bb.Center), InertiaTensor = new V3(1f), Volume = 0f };
            return Shapes.Add(s);
        }

        public int AddHeightfield(ReadOnlySpan<float> heights, int sizeX, int sizeZ, V3 scale, float radius = 0f) =>
            AddHeightfield(heights, sizeX, sizeZ, scale, default, radius);

        public int AddHeightfield(ReadOnlySpan<float> heights, int sizeX, int sizeZ, V3 scale, ReadOnlySpan<ushort> cellMaterials, float radius = 0f)
        {
            if (sizeX < 2 || sizeZ < 2 || heights.Length < (long)sizeX * sizeZ) throw new ArgumentException("Heightfield needs at least 2 x 2 samples and sizeX * sizeZ heights.");
            int cellCount = (sizeX - 1) * (sizeZ - 1);
            if (!cellMaterials.IsEmpty && cellMaterials.Length != cellCount)
                throw new ArgumentException("Supply one material per heightfield cell.", nameof(cellMaterials));
            int first = Heights.Length;
            float lo = float.MaxValue, hi = -float.MaxValue;
            for (int i = 0; i < sizeX * sizeZ; i++)
            {
                Heights.Add(heights[i]);
                lo = M.Min(lo, heights[i]);
                hi = M.Max(hi, heights[i]);
            }
            var s = default(Shape);
            s.Type = ShapeType.Heightfield;
            s.Data = first;
            if (HasOverrides(cellMaterials))
            {
                int materialStart = CellMaterials.Length;
                CellMaterials.Resize(materialStart + cellCount);
                cellMaterials.CopyTo(new Span<ushort>(CellMaterials.Ptr + materialStart, cellCount));
                s.Data2 = materialStart + 1;
            }
            s.Count = sizeX;
            s.Count2 = sizeZ;
            s.A = scale;
            s.Radius = radius;
            s.Orientation = Q.Identity;
            s.LocalBounds = new Aabb(new V3(0f, lo * scale.y, 0f), new V3((sizeX - 1) * scale.x, hi * scale.y, (sizeZ - 1) * scale.z)).Expanded(radius);
            s.Mass = new MassProperties { InertiaFrame = Pose.Identity, InertiaTensor = new V3(1f), Volume = 0f };
            return Shapes.Add(s);
        }

        public int AddCompound(ReadOnlySpan<ChildShape> children) => AddCompound(children, default);

        public int AddCompound(ReadOnlySpan<ChildShape> children, ReadOnlySpan<ushort> childMaterials)
        {
            if (!childMaterials.IsEmpty && childMaterials.Length != children.Length)
                throw new ArgumentException("Supply one material per compound child.", nameof(childMaterials));
            int cbase = Children.Length;
            var bounds = new Buf<Aabb>(children.Length);
            var ids = new Buf<int>(children.Length);
            var bb = Aabb.Empty;
            float vol = 0f;
            var com = default(V3);
            for (int i = 0; i < children.Length; i++)
            {
                Children.Add(children[i]);
                ref var cs = ref Shapes.Ptr[children[i].Shape];
                var cb = Aabb.Transform(children[i].Local, cs.LocalBounds);
                bounds.Add(cb);
                ids.Add(i);
                bb = Aabb.Union(bb, cb);
                vol += cs.Mass.Volume;
                com += children[i].Local.Apply(cs.Mass.InertiaFrame.pos) * cs.Mass.Volume;
            }
            int nodeFirst = AppendTree(bounds.Ptr, ids.Ptr, children.Length, out int nodeCount);
            bounds.Dispose();
            ids.Dispose();
            var s = default(Shape);
            s.Type = ShapeType.Compound;
            s.Data = nodeFirst;
            s.Count = nodeCount;
            s.Data2 = cbase;
            s.Count2 = children.Length;
            s.Orientation = Q.Identity;
            s.LocalBounds = bb;
            var c = vol > 0f ? com / vol : bb.Center;
            var e = bb.Extents;
            s.Mass = new MassProperties
            {
                InertiaFrame = new Pose(Q.Identity, c),
                InertiaTensor = new V3((e.y * e.y + e.z * e.z) / 12f, (e.x * e.x + e.z * e.z) / 12f, (e.x * e.x + e.y * e.y) / 12f),
                Volume = vol,
                AngularExpansion = M.Length(e) * 0.5f
            };
            if (HasOverrides(childMaterials))
            {
                ChildMaterials.Resize(cbase + children.Length);
                childMaterials.CopyTo(new Span<ushort>(ChildMaterials.Ptr + cbase, children.Length));
            }
            return Shapes.Add(s);
        }

        static bool HasOverrides(ReadOnlySpan<ushort> materials)
        {
            for (int i = 0; i < materials.Length; i++)
                if (materials[i] != 0) return true;
            return false;
        }

        int AppendTree(Aabb* bounds, int* ids, int count, out int nodeCount)
        {
            var tree = Bvh.Create(count);
            tree.Build(bounds, ids, count);
            int nodeFirst = Nodes.Length;
            int itemFirst = NodeItems.Length;
            for (int i = 0; i < tree.Items.Length; i++) NodeItems.Add(tree.Items.Ptr[i]);
            var source = new Buf<int>(4);
            nodeCount = Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref Nodes, ref source, itemFirst);
            source.Dispose();
            tree.Dispose();
            return nodeFirst;
        }
    }
}
