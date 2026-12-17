using System;
using System.Runtime.CompilerServices;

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
                    HeightfieldSweep(store, s, origin, delta, inflate, ref max, ref visitor);
                    break;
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
            float* sd = stackalloc float[64];
            if (!Inflated(nodes[0].Bounds, inflate).RayHit(origin, inv, max, out float t0)) return;
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = t0;
            while (sp > 0)
            {
                --sp;
                if (sd[sp] > max) continue;
                ref var n = ref nodes[st[sp]];
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                        if (!VisitItem(store, s, items[n.First + i], mesh, ref max, ref visitor)) return;
                    continue;
                }
                bool hl = Inflated(nodes[n.Left].Bounds, inflate).RayHit(origin, inv, max, out float tl);
                bool hr = Inflated(nodes[n.Right].Bounds, inflate).RayHit(origin, inv, max, out float tr);
                if (hl && hr)
                {
                    if (tl <= tr)
                    {
                        st[sp] = n.Right;
                        sd[sp++] = tr;
                        st[sp] = n.Left;
                        sd[sp++] = tl;
                    }
                    else
                    {
                        st[sp] = n.Left;
                        sd[sp++] = tl;
                        st[sp] = n.Right;
                        sd[sp++] = tr;
                    }
                }
                else if (hl)
                {
                    st[sp] = n.Left;
                    sd[sp++] = tl;
                }
                else if (hr)
                {
                    st[sp] = n.Right;
                    sd[sp++] = tr;
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Aabb Inflated(in Aabb b, V3 inflate) => new Aabb(b.min - inflate, b.max + inflate);

        public static void Nearest<V>(in ShapeStore store, in Shape s, in Aabb query, float maxDistance, ref V visitor) where V : struct, ILeafVisitor
        {
            float max = maxDistance;
            switch (s.Type)
            {
                case ShapeType.Mesh:
                    NearestTree(store, s, query, ref max, ref visitor, true);
                    break;
                case ShapeType.Compound:
                    NearestTree(store, s, query, ref max, ref visitor, false);
                    break;
                case ShapeType.Heightfield:
                    HeightfieldRange(store, s, query.Expanded(M.Max(maxDistance, 0f)), ref max, ref visitor);
                    break;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float GapSq(in Aabb a, in Aabb b)
        {
            float gx = M.Max(M.Max(a.min.x - b.max.x, b.min.x - a.max.x), 0f);
            float gy = M.Max(M.Max(a.min.y - b.max.y, b.min.y - a.max.y), 0f);
            float gz = M.Max(M.Max(a.min.z - b.max.z, b.min.z - a.max.z), 0f);
            return gx * gx + gy * gy + gz * gz;
        }

        static void NearestTree<V>(in ShapeStore store, in Shape s, in Aabb query, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            int* st = stackalloc int[64];
            float* sd = stackalloc float[64];
            float g0 = GapSq(nodes[0].Bounds, query);
            float lim = M.Max(max, 0f);
            if (g0 > lim * lim) return;
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = g0;
            while (sp > 0)
            {
                --sp;
                lim = M.Max(max, 0f);
                float lim2 = lim * lim;
                if (sd[sp] > lim2) continue;
                ref var n = ref nodes[st[sp]];
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                        if (!VisitItem(store, s, items[n.First + i], mesh, ref max, ref visitor)) return;
                    continue;
                }
                float gl = GapSq(nodes[n.Left].Bounds, query);
                float gr = GapSq(nodes[n.Right].Bounds, query);
                bool hl = gl <= lim2, hr = gr <= lim2;
                if (hl && hr)
                {
                    if (gl <= gr)
                    {
                        st[sp] = n.Right;
                        sd[sp++] = gr;
                        st[sp] = n.Left;
                        sd[sp++] = gl;
                    }
                    else
                    {
                        st[sp] = n.Left;
                        sd[sp++] = gl;
                        st[sp] = n.Right;
                        sd[sp++] = gr;
                    }
                }
                else if (hl)
                {
                    st[sp] = n.Left;
                    sd[sp++] = gl;
                }
                else if (hr)
                {
                    st[sp] = n.Right;
                    sd[sp++] = gr;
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
            if (!CellSpan(box.min.x - s.Radius, box.max.x + s.Radius, scale.x, sx - 1, out int x0, out int x1)) return;
            if (!CellSpan(box.min.z - s.Radius, box.max.z + s.Radius, scale.z, sz - 1, out int z0, out int z1)) return;
            for (int z = z0; z <= z1; z++)
                for (int x = x0; x <= x1; x++)
                    if (!HeightfieldCell(store, s, x, z, box.min.y, box.max.y, ref max, ref visitor)) return;
        }

        static void HeightfieldSweep<V>(in ShapeStore store, in Shape s, V3 origin, V3 delta, V3 inflate, ref float max, ref V visitor) where V : struct, ILeafVisitor
        {
            var scale = s.A;
            var inf = inflate + new V3(s.Radius, 0f, s.Radius);
            int nx = s.Count - 1, nz = s.Count2 - 1;
            bool alongX = MathF.Abs(delta.x) * scale.z >= MathF.Abs(delta.z) * scale.x;
            float ou = alongX ? origin.x : origin.z, du = alongX ? delta.x : delta.z, iu = alongX ? inf.x : inf.z, cu = alongX ? scale.x : scale.z;
            float ov = alongX ? origin.z : origin.x, dv = alongX ? delta.z : delta.x, iv = alongX ? inf.z : inf.x, cv = alongX ? scale.z : scale.x;
            int nu = alongX ? nx : nz, nv = alongX ? nz : nx;
            float endU = ou + du * max;
            if (!CellSpan(M.Min(ou, endU) - iu, M.Max(ou, endU) + iu, cu, nu, out int c0, out int c1)) return;
            bool flatU = MathF.Abs(du) <= 1e-30f;
            bool flatV = MathF.Abs(dv) <= 1e-30f;
            int stepU = du >= 0f ? 1 : -1;
            int stepV = dv >= 0f ? 1 : -1;
            float invDu = flatU ? 0f : 1f / du;
            float invDv = flatV ? 0f : 1f / dv;
            float vNear = stepV > 0 ? -iv - ov : cv + iv - ov;
            int count = c1 - c0 + 1;
            for (int k = 0; k < count; k++)
            {
                int col = stepU > 0 ? c0 + k : c1 - k;
                float lo = col * cu - iu, hi = (col + 1) * cu + iu;
                float ta, tb;
                if (flatU)
                {
                    if (ou < lo || ou > hi) continue;
                    ta = 0f;
                    tb = max;
                }
                else
                {
                    ta = (lo - ou) * invDu;
                    tb = (hi - ou) * invDu;
                    if (ta > tb) (ta, tb) = (tb, ta);
                    if (ta < 0f) ta = 0f;
                    if (ta > max) return;
                    if (tb > max) tb = max;
                    if (ta > tb) continue;
                }
                float va = ov + dv * ta, vb = ov + dv * tb;
                float ya = origin.y + delta.y * ta, yb = origin.y + delta.y * tb;
                float ylo = M.Min(ya, yb) - inflate.y, yhi = M.Max(ya, yb) + inflate.y;
                if (!CellSpan(M.Min(va, vb) - iv, M.Max(va, vb) + iv, cv, nv, out int r0, out int r1)) continue;
                int rows = r1 - r0 + 1;
                for (int j = 0; j < rows; j++)
                {
                    int row = stepV > 0 ? r0 + j : r1 - j;
                    if (!flatV)
                    {
                        float enter = (row * cv + vNear) * invDv;
                        if (enter > max) break;
                    }
                    int x = alongX ? col : row;
                    int z = alongX ? row : col;
                    if (!HeightfieldCell(store, s, x, z, ylo, yhi, ref max, ref visitor)) return;
                }
            }
        }

        static bool CellSpan(float lo, float hi, float cell, int cells, out int c0, out int c1)
        {
            float f0 = MathF.Floor(lo / cell);
            float f1 = MathF.Floor(hi / cell);
            c0 = 0;
            c1 = -1;
            if (!(f1 >= 0f) || !(f0 <= cells - 1)) return false;
            c0 = f0 < 0f ? 0 : (int)f0;
            c1 = f1 > cells - 1 ? cells - 1 : (int)f1;
            return c0 <= c1;
        }

        static bool HeightfieldCell<V>(in ShapeStore store, in Shape s, int x, int z, float ylo, float yhi, ref float max, ref V visitor) where V : struct, ILeafVisitor
        {
            int sx = s.Count;
            var scale = s.A;
            var h = store.Heights.Ptr + s.Data;
            float h00 = h[z * sx + x], h10 = h[z * sx + x + 1], h01 = h[(z + 1) * sx + x], h11 = h[(z + 1) * sx + x + 1];
            float lo = M.Min(M.Min(h00, h10), M.Min(h01, h11)) * scale.y - s.Radius;
            float hi = M.Max(M.Max(h00, h10), M.Max(h01, h11)) * scale.y + s.Radius;
            if (hi < ylo || lo > yhi) return true;
            var p00 = new V3(x * scale.x, h00 * scale.y, z * scale.z);
            var p10 = new V3((x + 1) * scale.x, h10 * scale.y, z * scale.z);
            var p01 = new V3(x * scale.x, h01 * scale.y, (z + 1) * scale.z);
            var p11 = new V3((x + 1) * scale.x, h11 * scale.y, (z + 1) * scale.z);
            int key = (z * (sx - 1) + x) * 2;
            if (!visitor.Visit(Convex.Triangle(p00, p01, p11, s.Radius), key, ref max)) return false;
            return visitor.Visit(Convex.Triangle(p00, p11, p10, s.Radius), key + 1, ref max);
        }
    }
}
