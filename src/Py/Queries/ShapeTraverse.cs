using System;

namespace Py
{
    public interface ILeafVisitor
    {
        bool Visit(in Convex leaf, int subKey, ref float maxFraction);
        bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction);
    }

    public static unsafe class ShapeTraverse
    {
        public static void Sweep<V>(in ShapeStore store, in Shape s, V3 origin, V3 delta, V3 inflate, float maxFraction, ref V visitor) where V : struct, ILeafVisitor
        {
            float max = maxFraction;
            switch (s.Type)
            {
                case ShapeType.Mesh:
                    SweepTree(store, s, origin, delta, inflate, ref max, ref visitor, true);
                    break;
                case ShapeType.Compound:
                    SweepTree(store, s, origin, delta, inflate, ref max, ref visitor, false);
                    break;
                case ShapeType.Heightfield:
                {
                    var a = origin - inflate;
                    var b = origin + inflate;
                    var end = origin + delta * maxFraction;
                    var box = new Aabb(M.Min(a, end - inflate), M.Max(b, end + inflate));
                    HeightfieldRange(store, s, box, ref max, ref visitor);
                    break;
                }
            }
        }

        public static void Overlap<V>(in ShapeStore store, in Shape s, in Aabb box, ref V visitor) where V : struct, ILeafVisitor
        {
            float max = float.MaxValue;
            switch (s.Type)
            {
                case ShapeType.Mesh:
                    OverlapTree(store, s, box, ref max, ref visitor, true);
                    break;
                case ShapeType.Compound:
                    OverlapTree(store, s, box, ref max, ref visitor, false);
                    break;
                case ShapeType.Heightfield:
                    HeightfieldRange(store, s, box, ref max, ref visitor);
                    break;
            }
        }

        static void SweepTree<V>(in ShapeStore store, in Shape s, V3 origin, V3 delta, V3 inflate, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            int* st = stackalloc int[64];
            int sp = 0;
            st[sp++] = 0;
            while (sp > 0)
            {
                ref var n = ref nodes[st[--sp]];
                var b = new Aabb(n.Bounds.min - inflate, n.Bounds.max + inflate);
                if (!b.RayHit(origin, inv, max, out _)) continue;
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                        if (!VisitItem(store, s, items[n.First + i], mesh, ref max, ref visitor)) return;
                }
                else
                {
                    st[sp++] = n.Right;
                    st[sp++] = n.Left;
                }
            }
        }

        static void OverlapTree<V>(in ShapeStore store, in Shape s, in Aabb box, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            int* st = stackalloc int[64];
            int sp = 0;
            st[sp++] = 0;
            while (sp > 0)
            {
                ref var n = ref nodes[st[--sp]];
                if (!n.Bounds.Overlaps(box)) continue;
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                        if (!VisitItem(store, s, items[n.First + i], mesh, ref max, ref visitor)) return;
                }
                else
                {
                    st[sp++] = n.Right;
                    st[sp++] = n.Left;
                }
            }
        }

        static bool VisitItem<V>(in ShapeStore store, in Shape s, int item, bool mesh, ref float max, ref V visitor) where V : struct, ILeafVisitor
        {
            if (mesh)
            {
                ref var t = ref store.Triangles.Ptr[s.Data2 + item];
                var v = store.Vertices.Ptr;
                var c = Convex.Triangle(v[t.I0], v[t.I1], v[t.I2], s.Radius);
                return visitor.Visit(c, item, ref max);
            }
            ref var ch = ref store.Children.Ptr[s.Data2 + item];
            return visitor.VisitChild(ch.Shape, ch.Local, item, ref max);
        }

        static void HeightfieldRange<V>(in ShapeStore store, in Shape s, in Aabb box, ref float max, ref V visitor) where V : struct, ILeafVisitor
        {
            int sx = s.Count, sz = s.Count2;
            var scale = s.A;
            var h = store.Heights.Ptr + s.Data;
            int x0 = (int)MathF.Floor(box.min.x / scale.x);
            int x1 = (int)MathF.Floor(box.max.x / scale.x);
            int z0 = (int)MathF.Floor(box.min.z / scale.z);
            int z1 = (int)MathF.Floor(box.max.z / scale.z);
            if (x0 < 0) x0 = 0;
            if (z0 < 0) z0 = 0;
            if (x1 > sx - 2) x1 = sx - 2;
            if (z1 > sz - 2) z1 = sz - 2;
            for (int z = z0; z <= z1; z++)
            {
                for (int x = x0; x <= x1; x++)
                {
                    float h00 = h[z * sx + x], h10 = h[z * sx + x + 1], h01 = h[(z + 1) * sx + x], h11 = h[(z + 1) * sx + x + 1];
                    float lo = M.Min(M.Min(h00, h10), M.Min(h01, h11)) * scale.y - s.Radius;
                    float hi = M.Max(M.Max(h00, h10), M.Max(h01, h11)) * scale.y + s.Radius;
                    if (hi < box.min.y || lo > box.max.y) continue;
                    var p00 = new V3(x * scale.x, h00 * scale.y, z * scale.z);
                    var p10 = new V3((x + 1) * scale.x, h10 * scale.y, z * scale.z);
                    var p01 = new V3(x * scale.x, h01 * scale.y, (z + 1) * scale.z);
                    var p11 = new V3((x + 1) * scale.x, h11 * scale.y, (z + 1) * scale.z);
                    int key = (z * (sx - 1) + x) * 2;
                    if (!visitor.Visit(Convex.Triangle(p00, p01, p11, s.Radius), key, ref max)) return;
                    if (!visitor.Visit(Convex.Triangle(p00, p11, p10, s.Radius), key + 1, ref max)) return;
                }
            }
        }
    }
}
