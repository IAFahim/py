using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public interface ILeafVisitor
    {
        bool Visit(in Convex leaf, int subKey, ref float maxFraction);
        bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction);
    }

    internal interface ITriangleSink
    {
        bool Triangle(V3 a, V3 b, V3 c, int key, ref float maxFraction);
    }

    struct LeafTriangles<V> : ITriangleSink where V : struct, ILeafVisitor
    {
        public V Visitor;
        public float Radius;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Triangle(V3 a, V3 b, V3 c, int key, ref float maxFraction) => Visitor.Visit(Convex.Triangle(a, b, c, Radius), key, ref maxFraction);
    }

    [SkipLocalsInit]
    public static unsafe class ShapeTraverse
    {
        internal const int MaxExactFloatCells = 16_777_216;

        public static void Sweep<V>(in ShapeStore store, in Shape s, in V3 origin, in V3 delta, in V3 inflate, float maxFraction, ref V visitor) where V : struct, ILeafVisitor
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
                    var lt = new LeafTriangles<V> { Visitor = visitor, Radius = s.Radius };
                    HeightfieldSweep(store, s, origin, delta, inflate, ref max, ref lt);
                    visitor = lt.Visitor;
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
                    var lt = new LeafTriangles<V> { Visitor = visitor, Radius = s.Radius };
                    HeightfieldRange(store, s, box, ref max, ref lt);
                    visitor = lt.Visitor;
                    break;
            }
        }

        [SkipLocalsInit]
        static void SweepTree<V>(in ShapeStore store, in Shape s, in V3 origin, in V3 delta, in V3 inflate, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            int* st = stackalloc int[Wide.StackSize];
            float* sd = stackalloc float[Wide.StackSize];
            float* enter = stackalloc float[4];
            int* order = stackalloc int[4];
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = float.NegativeInfinity;
            while (sp > 0)
            {
                --sp;
                if (sd[sp] > max) continue;
                int code = st[sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                        if (!VisitItem(store, s, items[i], mesh, ref max, ref visitor)) return;
                    continue;
                }
                var n = nodes + code;
                int mask = Wide.RayMask(n, above, below, inv, inflate, max, enter);
                sp = Wide.PushNear(n, mask, enter, order, st, sd, sp);
            }
        }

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
                    var lt = new LeafTriangles<V> { Visitor = visitor, Radius = s.Radius };
                    HeightfieldRange(store, s, query.Expanded(M.Max(maxDistance, 0f)), ref max, ref lt);
                    visitor = lt.Visitor;
                    break;
            }
        }

        [SkipLocalsInit]
        static void NearestTree<V>(in ShapeStore store, in Shape s, in Aabb query, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            int* st = stackalloc int[Wide.StackSize];
            float* sd = stackalloc float[Wide.StackSize];
            float* gap = stackalloc float[4];
            int* order = stackalloc int[4];
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = 0f;
            while (sp > 0)
            {
                --sp;
                float lim = M.Max(max, 0f);
                float lim2 = lim * lim;
                if (sd[sp] > lim2) continue;
                int code = st[sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                        if (!VisitItem(store, s, items[i], mesh, ref max, ref visitor)) return;
                    continue;
                }
                var n = nodes + code;
                int mask = Wide.GapMask(n, query, lim2, gap);
                sp = Wide.PushNear(n, mask, gap, order, st, sd, sp);
            }
        }

        [SkipLocalsInit]
        static void OverlapTree<V>(in ShapeStore store, in Shape s, in Aabb box, ref float max, ref V visitor, bool mesh) where V : struct, ILeafVisitor
        {
            if (s.Count == 0) return;
            var nodes = store.Nodes.Ptr + s.Data;
            var items = store.NodeItems.Ptr;
            int* st = stackalloc int[Wide.StackSize];
            int sp = 0;
            st[sp++] = 0;
            while (sp > 0)
            {
                int code = st[--sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                        if (!VisitItem(store, s, items[i], mesh, ref max, ref visitor)) return;
                    continue;
                }
                var n = nodes + code;
                int mask = Wide.OverlapMask(n, box);
                for (int k = 3; k >= 0; k--)
                    if ((mask & (1 << k)) != 0) st[sp++] = Wide.Code(n, k);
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

        static void HeightfieldRange<T>(in ShapeStore store, in Shape s, in Aabb box, ref float max, ref T visitor) where T : struct, ITriangleSink
        {
            int sx = s.Count, sz = s.Count2;
            var scale = s.A;
            if (!CellSpan(box.min.x - s.Radius, box.max.x + s.Radius, scale.x, sx - 1, out int x0, out int x1)) return;
            if (!CellSpan(box.min.z - s.Radius, box.max.z + s.Radius, scale.z, sz - 1, out int z0, out int z1)) return;
            for (int z = z0; z <= z1; z++)
                for (int x = x0; x <= x1; x++)
                    if (!HeightfieldCell(store, s, x, z, box.min.y, box.max.y, ref max, ref visitor)) return;
        }

        internal static void HeightfieldSweep<T>(in ShapeStore store, in Shape s, in V3 origin, in V3 delta, in V3 inflate, ref float max, ref T visitor) where T : struct, ITriangleSink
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

        internal static void HeightfieldDown<T>(in ShapeStore store, in Shape s, in V3 origin, in V3 delta, in V3 inflate, ref float max, ref T visitor) where T : struct, ITriangleSink
        {
            var scale = s.A;
            if (delta.x != 0f || delta.z != 0f || !(MathF.Abs(delta.x) * scale.z >= MathF.Abs(delta.z) * scale.x))
            {
                HeightfieldSweep(store, s, origin, delta, inflate, ref max, ref visitor);
                return;
            }
            var inf = inflate + new V3(s.Radius, 0f, s.Radius);
            float endU = origin.x + delta.x * max;
            if (!CellSpan(M.Min(origin.x, endU) - inf.x, M.Max(origin.x, endU) + inf.x, scale.x, s.Count - 1, out int c0, out int c1)) return;
            for (int col = c0; col <= c1; col++)
            {
                if (origin.x < col * scale.x - inf.x || origin.x > (col + 1) * scale.x + inf.x) continue;
                float tb = max;
                float va = origin.z + delta.z * 0f, vb = origin.z + delta.z * tb;
                float ya = origin.y + delta.y * 0f, yb = origin.y + delta.y * tb;
                float ylo = M.Min(ya, yb) - inflate.y, yhi = M.Max(ya, yb) + inflate.y;
                if (!CellSpan(M.Min(va, vb) - inf.z, M.Max(va, vb) + inf.z, scale.z, s.Count2 - 1, out int r0, out int r1)) continue;
                for (int row = r0; row <= r1; row++)
                    if (!HeightfieldCell(store, s, col, row, ylo, yhi, ref max, ref visitor)) return;
            }
        }

        internal static bool HeightfieldClear(in ShapeStore store, in Shape s, in Shape cast, in Pose start, in V3 translation, in Pose pose, float maxFraction)
        {
            var scale = s.A;
            if (!(maxFraction >= 0f && maxFraction <= 1e30f) || !(scale.x > 0f) || !(scale.z > 0f)) return false;
            var tr = pose.rot;
            var sr = start.rot;
            if (tr.x != 0f || tr.y != 0f || tr.z != 0f || tr.w != 1f || sr.x != 0f || sr.y != 0f || sr.z != 0f || sr.w != 1f) return false;
            var lb = cast.LocalBounds;
            var h = lb.Extents * 0.5f;
            var lc = lb.Center;
            var c = start.pos + lc - pose.pos;
            var d = translation * maxFraction;
            float pad = (M.CMax(M.Abs(start.pos)) + M.CMax(M.Abs(lc)) + M.CMax(M.Abs(pose.pos)) + M.CMax(M.Abs(h)) + M.CMax(M.Abs(d)) + 1f) * (1f / 65536f);
            if (!(pad < 1e30f)) return false;
            var e = c + d;
            float r = s.Radius;
            float xlo = M.Min(c.x, e.x) - h.x - r - pad, xhi = M.Max(c.x, e.x) + h.x + r + pad;
            float zlo = M.Min(c.z, e.z) - h.z - r - pad, zhi = M.Max(c.z, e.z) + h.z + r + pad;
            float ylo = M.Min(c.y, e.y) - h.y - pad, yhi = M.Max(c.y, e.y) + h.y + pad;
            int sx = s.Count;
            if (!CellSpan(xlo, xhi, scale.x, sx - 1, out int x0, out int x1)) return true;
            if (!CellSpan(zlo, zhi, scale.z, s.Count2 - 1, out int z0, out int z1)) return true;
            if ((x1 - x0 + 1) * (z1 - z0 + 1) > 32) return false;
            var hp = store.Heights.Ptr + s.Data;
            for (int z = z0; z <= z1; z++)
            {
                var row = hp + z * sx;
                for (int x = x0; x <= x1; x++)
                {
                    float h00 = row[x], h10 = row[x + 1], h01 = row[sx + x], h11 = row[sx + x + 1];
                    float lo = M.Min(M.Min(h00, h10), M.Min(h01, h11)) * scale.y - r;
                    float hi = M.Max(M.Max(h00, h10), M.Max(h01, h11)) * scale.y + r;
                    if (!(hi < ylo || lo > yhi)) return false;
                }
            }
            return true;
        }

        static bool CellSpan(float lo, float hi, float cell, int cells, out int c0, out int c1)
        {
            if (cells > MaxExactFloatCells) return LargeCellSpan(lo, hi, cell, cells, out c0, out c1);
            float f0 = MathF.Floor(lo / cell);
            float f1 = MathF.Floor(hi / cell);
            c0 = 0;
            c1 = -1;
            if (!(f1 >= 0f) || !(f0 <= cells - 1)) return false;
            c0 = f0 < 0f ? 0 : (int)f0;
            c1 = f1 > cells - 1 ? cells - 1 : (int)f1;
            return c0 <= c1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool HeightfieldCell<T>(in ShapeStore store, in Shape s, int x, int z, float ylo, float yhi, ref float max, ref T visitor) where T : struct, ITriangleSink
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
            if (!visitor.Triangle(p00, p01, p11, key, ref max)) return false;
            return visitor.Triangle(p00, p11, p10, key + 1, ref max);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool LargeCellSpan(float lo, float hi, float cell, int cells, out int c0, out int c1)
        {
            c0 = 0;
            c1 = -1;
            float extent = cells * cell;
            if (!(cell > 0f) || !float.IsFinite(extent) || !(lo <= hi && lo <= extent && hi >= 0f)) return false;

            // Integer vertex indices are exact; their physical coordinates use
            // the same rounded float multiplication as HeightfieldCell.
            int last = cells - 1;
            int low = 0, high = last;
            while (low < high)
            {
                int mid = low + (high - low) / 2;
                if ((mid + 1) * cell < lo) low = mid + 1;
                else high = mid;
            }
            c0 = low;

            low = 0;
            high = last;
            while (low < high)
            {
                int mid = low + (high - low + 1) / 2;
                if (mid * cell <= hi) low = mid;
                else high = mid - 1;
            }
            c1 = low;
            return c0 <= c1;
        }
    }
}
