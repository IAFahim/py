using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct ContactPoint
    {
        public V3 Position;
        public float Distance;
        public int Feature;
    }

    [Serializable]
    public struct Manifold
    {
        public int BodyA;
        public int BodyB;
        public int KeyA;
        public int KeyB;
        public V3 Normal;
        public int Count;
        public ContactPoint P0;
        public ContactPoint P1;
        public ContactPoint P2;
        public ContactPoint P3;
    }

    public static unsafe partial class Contacts
    {
        public const int MaxPolygon = 64;
        const float FaceAlignment = 0.9f;
        const int SinglePointFeature = 0x3fffffff;

        public static ContactPoint Get(in Manifold m, int i) => i == 0 ? m.P0 : i == 1 ? m.P1 : i == 2 ? m.P2 : m.P3;

        public static void Set(ref Manifold m, int i, in ContactPoint p)
        {
            switch (i)
            {
                case 0: m.P0 = p; break;
                case 1: m.P1 = p; break;
                case 2: m.P2 = p; break;
                default: m.P3 = p; break;
            }
        }

        public static bool ConvexPair(in ShapeStore store, in Shape sa, in Pose pa, in Shape sb, in Pose pb, float margin, out Manifold m)
        {
            var ca = Convex.FromShape(store, sa, pa);
            var cb = Convex.FromShape(store, sb, pb);
            return ConvexPair(store, sa, ca, sb, cb, margin, out m);
        }

        public static bool ConvexPair(in ShapeStore store, in Shape sa, in Convex ca, in Shape sb, in Convex cb, float margin, out Manifold m)
        {
            if (sa.Type == ShapeType.Box && sb.Type == ShapeType.Box) return BoxPair(ca, cb, margin, out m);
            m = default;
            Gjk.Distance(ca, cb, out var d);
            if (!(d.Distance <= margin)) return false;
            if (d.Distance < 1e-3f && Polyhedral(sa.Type) && Polyhedral(sb.Type)) SatRefine(store, sa, ca, sb, cb, ref d);
            var n = d.Normal;
            m.Normal = n;
            if (sa.Type == ShapeType.Sphere || sb.Type == ShapeType.Sphere)
            {
                Single(ref m, d);
                return true;
            }
            int capA = Capacity(store, sa), capB = Capacity(store, sb);
            var va = stackalloc V3[capA];
            var vb = stackalloc V3[capB];
            int na = Face(store, sa, ca, -n, va, out var fa, out int ida);
            int nb = Face(store, sb, cb, n, vb, out var fb, out int idb);
            float ra = ca.Radius, rb = cb.Radius;
            if (na == 2 && nb == 2)
            {
                if (!SegmentPair(va, vb, n, ra, rb, margin, ref m)) Single(ref m, d);
                return true;
            }
            float alignA = na >= 3 ? -M.Dot(fa, n) : -2f;
            float alignB = nb >= 3 ? M.Dot(fb, n) : -2f;
            if (M.Max(alignA, alignB) < FaceAlignment)
            {
                Single(ref m, d);
                return true;
            }
            bool refB = alignB >= alignA * 0.98f;
            var inc = stackalloc V3[capA > capB ? capA : capB];
            int ni;
            int incId;
            if (refB)
            {
                ni = Face(store, sa, ca, -fb, inc, out _, out incId);
                m.Normal = fb;
                Clip(vb, nb, fb, idb, inc, ni, incId, ra, rb, margin, false, ref m);
            }
            else
            {
                ni = Face(store, sb, cb, -fa, inc, out _, out incId);
                m.Normal = -fa;
                Clip(va, na, fa, ida, inc, ni, incId, ra, rb, margin, true, ref m);
            }
            if (m.Count == 0)
            {
                m.Normal = n;
                Single(ref m, d);
            }
            return true;
        }

        static bool Polyhedral(ShapeType t) => t == ShapeType.Box || t == ShapeType.ConvexHull || t == ShapeType.Triangle || t == ShapeType.Quad;

        static int Axes(in ShapeStore store, in Shape s, in Convex c, V3* faces, V3* edges, out int edgeCount)
        {
            edgeCount = 0;
            switch (s.Type)
            {
                case ShapeType.Box:
                    faces[0] = c.Rot * new V3(1f, 0f, 0f);
                    faces[1] = c.Rot * new V3(0f, 1f, 0f);
                    faces[2] = c.Rot * new V3(0f, 0f, 1f);
                    edges[0] = faces[0];
                    edges[1] = faces[1];
                    edges[2] = faces[2];
                    edgeCount = 3;
                    return 3;
                case ShapeType.Triangle:
                    faces[0] = M.NormalizeSafe(M.Cross(c.P1 - c.P0, c.P2 - c.P0), V3.Up);
                    edges[0] = M.NormalizeSafe(c.P1 - c.P0, V3.Right);
                    edges[1] = M.NormalizeSafe(c.P2 - c.P1, V3.Right);
                    edges[2] = M.NormalizeSafe(c.P0 - c.P2, V3.Right);
                    edgeCount = 3;
                    return 1;
                case ShapeType.Quad:
                    faces[0] = M.NormalizeSafe(M.Cross(c.P1 - c.P0, c.P2 - c.P0), V3.Up);
                    edges[0] = M.NormalizeSafe(c.P1 - c.P0, V3.Right);
                    edges[1] = M.NormalizeSafe(c.P2 - c.P1, V3.Right);
                    edges[2] = M.NormalizeSafe(c.P3 - c.P2, V3.Right);
                    edges[3] = M.NormalizeSafe(c.P0 - c.P3, V3.Right);
                    edgeCount = 4;
                    return 1;
                default:
                {
                    int n = s.Count2 < MaxPolygon ? s.Count2 : MaxPolygon;
                    var f = store.Faces.Ptr + s.Data2;
                    for (int i = 0; i < n; i++) faces[i] = c.Rot * f[i].Normal;
                    return n;
                }
            }
        }

        static void SatRefine(in ShapeStore store, in Shape sa, in Convex ca, in Shape sb, in Convex cb, ref ConvexDistance d)
        {
            var fa = stackalloc V3[MaxPolygon];
            var fb = stackalloc V3[MaxPolygon];
            var ea = stackalloc V3[4];
            var eb = stackalloc V3[4];
            int nfa = Axes(store, sa, ca, fa, ea, out int nea);
            int nfb = Axes(store, sb, cb, fb, eb, out int neb);
            float rr = ca.Radius + cb.Radius;
            float best = -float.MaxValue;
            var bestAxis = d.Normal;
            for (int i = 0; i < nfa + nfb + nea * neb; i++)
            {
                V3 axis;
                if (i < nfa) axis = fa[i];
                else if (i < nfa + nfb) axis = fb[i - nfa];
                else
                {
                    int k = i - nfa - nfb;
                    var cr = M.Cross(ea[k / neb], eb[k % neb]);
                    float l2 = M.LengthSq(cr);
                    if (l2 < 1e-8f) continue;
                    axis = cr * (1f / MathF.Sqrt(l2));
                }
                for (int sg = 0; sg < 2; sg++)
                {
                    var n = sg == 0 ? axis : -axis;
                    float sep = M.Dot(ca.Support(-n), n) - M.Dot(cb.Support(n), n) - rr;
                    if (sep > best)
                    {
                        best = sep;
                        bestAxis = n;
                    }
                }
            }
            bool complete = sa.Type != ShapeType.ConvexHull && sb.Type != ShapeType.ConvexHull;
            bool use = complete ? best < 0f || d.Distance < 0f : d.Distance <= 0f && best > d.Distance + 1e-6f;
            if (!use) return;
            d.Normal = bestAxis;
            d.Distance = best;
            d.PointB = cb.Support(bestAxis) + bestAxis * cb.Radius;
            d.PointA = d.PointB + bestAxis * best;
        }

        static void Single(ref Manifold m, in ConvexDistance d)
        {
            m.Normal = d.Normal;
            m.Count = 1;
            m.P0 = new ContactPoint { Position = d.PointB, Distance = d.Distance, Feature = SinglePointFeature };
        }

        static int Capacity(in ShapeStore store, in Shape s)
        {
            switch (s.Type)
            {
                case ShapeType.Cylinder:
                {
                    int sides = (int)s.C.z;
                    return sides < 3 ? 3 : sides > MaxPolygon ? MaxPolygon : sides;
                }
                case ShapeType.ConvexHull:
                {
                    int most = 1;
                    var f = store.Faces.Ptr + s.Data2;
                    for (int i = 0; i < s.Count2; i++)
                        if (f[i].Count > most) most = f[i].Count;
                    return most > MaxPolygon ? MaxPolygon : most;
                }
                default:
                    return 4;
            }
        }

        static bool SegmentPair(V3* a, V3* b, in V3 n, float ra, float rb, float margin, ref Manifold m)
        {
            var da = a[1] - a[0];
            var db = b[1] - b[0];
            float la2 = M.LengthSq(da), lb2 = M.LengthSq(db);
            if (la2 < 1e-12f || lb2 < 1e-12f) return false;
            float la = MathF.Sqrt(la2), lb = MathF.Sqrt(lb2);
            var ua = da / la;
            var ub = db / lb;
            if (MathF.Abs(M.Dot(ua, ub)) < 0.98f || MathF.Abs(M.Dot(ua, n)) > 0.1f || MathF.Abs(M.Dot(ub, n)) > 0.1f) return false;
            float t0 = M.Dot(b[0] - a[0], ua), t1 = M.Dot(b[1] - a[0], ua);
            float lo = M.Max(M.Min(t0, t1), 0f), hi = M.Min(M.Max(t0, t1), la);
            if (lo > hi) return false;
            int c = 0;
            for (int k = 0; k < 2; k++)
            {
                float t = k == 0 ? lo : hi;
                var pa = a[0] + ua * t;
                var pb = Gjk.ClosestOnSegment(pa, b[0], b[1]);
                float dist = M.Dot(pa - pb, n) - ra - rb;
                if (dist > margin) continue;
                Set(ref m, c++, new ContactPoint { Position = pb + n * rb, Distance = dist, Feature = 0x20000000 | k });
            }
            m.Count = c;
            return c > 0;
        }

        [SkipLocalsInit]
        static void Clip(V3* refV, int nr, in V3 refN, int refId, V3* inc, int ni, int incId, float ra, float rb, float margin, bool refIsA, ref Manifold m)
        {
            int cap = nr + ni + 2;
            var buf0 = stackalloc V3[cap];
            var buf1 = stackalloc V3[cap];
            var tag0 = stackalloc int[cap];
            var tag1 = stackalloc int[cap];
            var centroid = default(V3);
            for (int i = 0; i < nr; i++) centroid += refV[i];
            centroid = centroid * (1f / nr);
            int count = ni;
            for (int i = 0; i < ni; i++)
            {
                buf0[i] = inc[i];
                tag0[i] = i;
            }
            var cur = buf0;
            var nxt = buf1;
            var ct = tag0;
            var nt = tag1;
            var sides = stackalloc V3[nr];
            var offs = stackalloc float[nr];
            var skip = stackalloc bool[nr];
            for (int e = 0; e < nr; e++)
            {
                var v0 = refV[e];
                var v1 = refV[e + 1 == nr ? 0 : e + 1];
                var side = M.Cross(v1 - v0, refN);
                if (M.Dot(side, centroid - v0) > 0f) side = -side;
                float sl = M.Length(side);
                skip[e] = sl < 1e-12f;
                if (skip[e]) continue;
                side = side * (1f / sl);
                sides[e] = side;
                offs[e] = M.Dot(side, v0);
            }
            for (int e = 0; e < nr && count > 0; e++)
            {
                if (skip[e]) continue;
                float off = offs[e];
                var side = sides[e];
                int outCount = 0;
                if (count == 1)
                {
                    if (M.Dot(side, cur[0]) - off <= 1e-6f)
                    {
                        nxt[0] = cur[0];
                        nt[0] = ct[0];
                        outCount = 1;
                    }
                }
                else if (count == 2)
                {
                    float d0 = M.Dot(side, cur[0]) - off, d1 = M.Dot(side, cur[1]) - off;
                    if (d0 <= 0f && d1 <= 0f)
                    {
                        nxt[0] = cur[0];
                        nxt[1] = cur[1];
                        nt[0] = ct[0];
                        nt[1] = ct[1];
                        outCount = 2;
                    }
                    else if (d0 <= 0f || d1 <= 0f)
                    {
                        var hit = cur[0] + (cur[1] - cur[0]) * (d0 / (d0 - d1));
                        if (d0 <= 0f)
                        {
                            nxt[0] = cur[0];
                            nt[0] = ct[0];
                            nxt[1] = hit;
                            nt[1] = 64 + e * 2;
                        }
                        else
                        {
                            nxt[0] = hit;
                            nt[0] = 64 + e * 2;
                            nxt[1] = cur[1];
                            nt[1] = ct[1];
                        }
                        outCount = 2;
                    }
                }
                else
                {
                    for (int i = 0; i < count; i++)
                    {
                        var p = cur[i];
                        var q = cur[i + 1 == count ? 0 : i + 1];
                        float dp = M.Dot(side, p) - off, dq = M.Dot(side, q) - off;
                        if (dp <= 0f)
                        {
                            nxt[outCount] = p;
                            nt[outCount++] = ct[i];
                        }
                        if ((dp <= 0f) != (dq <= 0f) && outCount < cap)
                        {
                            nxt[outCount] = p + (q - p) * (dp / (dp - dq));
                            nt[outCount++] = 64 + e * 2 + (dp <= 0f ? 0 : 1);
                        }
                        if (outCount >= cap) break;
                    }
                }
                count = outCount;
                var tv = cur;
                cur = nxt;
                nxt = tv;
                var tt = ct;
                ct = nt;
                nt = tt;
            }
            if (count == 0) return;
            var keepPos = stackalloc V3[count];
            var keepDist = stackalloc float[count];
            var keepTag = stackalloc int[count];
            int kept = 0;
            float refOff = M.Dot(refN, refV[0]);
            var n = refIsA ? -refN : refN;
            int baseId = (refIsA ? 1 << 28 : 0) | ((refId & 255) << 18) | ((incId & 255) << 10);
            for (int i = 0; i < count; i++)
            {
                var p = cur[i];
                float s = M.Dot(refN, p) - refOff;
                float dist = s - ra - rb;
                if (dist > margin) continue;
                keepPos[kept] = refIsA ? p + n * rb : p - refN * s + refN * rb;
                keepDist[kept] = dist;
                keepTag[kept] = baseId | (ct[i] & 1023);
                kept++;
            }
            Reduce(keepPos, keepDist, keepTag, kept, n, ref m);
        }

        static void Reduce(V3* pos, float* dist, int* tag, int count, in V3 n, ref Manifold m)
        {
            if (count <= 4)
            {
                for (int i = 0; i < count; i++) Set(ref m, i, new ContactPoint { Position = pos[i], Distance = dist[i], Feature = tag[i] });
                m.Count = count;
                return;
            }
            int i0 = 0;
            for (int i = 1; i < count; i++)
                if (dist[i] < dist[i0]) i0 = i;
            int i1 = -1;
            float best = -1f;
            for (int i = 0; i < count; i++)
            {
                float d2 = M.DistanceSq(pos[i], pos[i0]);
                if (d2 > best)
                {
                    best = d2;
                    i1 = i;
                }
            }
            int i2 = -1, i3 = -1;
            float hi = 0f, lo = 0f;
            var e = pos[i1] - pos[i0];
            for (int i = 0; i < count; i++)
            {
                if (i == i0 || i == i1) continue;
                float a = M.Dot(M.Cross(e, pos[i] - pos[i0]), n);
                if (i2 < 0 || a > hi)
                {
                    hi = a;
                    i2 = i;
                }
                if (i3 < 0 || a < lo)
                {
                    lo = a;
                    i3 = i;
                }
            }
            if (i3 == i2 || lo >= 0f || hi <= 0f)
            {
                int pick = hi > 0f ? i2 : i3;
                var p2 = pos[pick];
                i2 = pick;
                i3 = -1;
                float bestArea = 0f;
                for (int i = 0; i < count; i++)
                {
                    if (i == i0 || i == i1 || i == i2) continue;
                    float a0 = MathF.Abs(M.Dot(M.Cross(p2 - pos[i0], pos[i] - pos[i0]), n));
                    float a1 = MathF.Abs(M.Dot(M.Cross(p2 - pos[i1], pos[i] - pos[i1]), n));
                    float a = M.Max(a0, a1);
                    if (a > bestArea)
                    {
                        bestArea = a;
                        i3 = i;
                    }
                }
            }
            int c = 0;
            Set(ref m, c++, new ContactPoint { Position = pos[i0], Distance = dist[i0], Feature = tag[i0] });
            Set(ref m, c++, new ContactPoint { Position = pos[i1], Distance = dist[i1], Feature = tag[i1] });
            if (i2 >= 0) Set(ref m, c++, new ContactPoint { Position = pos[i2], Distance = dist[i2], Feature = tag[i2] });
            if (i3 >= 0) Set(ref m, c++, new ContactPoint { Position = pos[i3], Distance = dist[i3], Feature = tag[i3] });
            m.Count = c;
        }

        public static int Face(in ShapeStore store, in Shape s, in Convex c, in V3 dir, V3* verts, out V3 normal, out int id)
        {
            id = 0;
            switch (s.Type)
            {
                case ShapeType.Sphere:
                    verts[0] = c.P0;
                    normal = dir;
                    return 1;
                case ShapeType.Capsule:
                    verts[0] = c.P0;
                    verts[1] = c.P1;
                    normal = dir;
                    return 2;
                case ShapeType.Triangle:
                {
                    var tn = M.NormalizeSafe(M.Cross(c.P1 - c.P0, c.P2 - c.P0), V3.Up);
                    if (M.Dot(tn, dir) < 0f)
                    {
                        tn = -tn;
                        id = 1;
                    }
                    verts[0] = c.P0;
                    verts[1] = c.P1;
                    verts[2] = c.P2;
                    normal = tn;
                    return 3;
                }
                case ShapeType.Quad:
                {
                    var tn = M.NormalizeSafe(M.Cross(c.P1 - c.P0, c.P2 - c.P0), V3.Up);
                    if (M.Dot(tn, dir) < 0f)
                    {
                        tn = -tn;
                        id = 1;
                    }
                    verts[0] = c.P0;
                    verts[1] = c.P1;
                    verts[2] = c.P2;
                    verts[3] = c.P3;
                    normal = tn;
                    return 4;
                }
                case ShapeType.Box:
                    return BoxFace(c, dir, verts, out normal, out id);
                case ShapeType.Cylinder:
                    return CylinderFace(s, c, dir, verts, out normal, out id);
                case ShapeType.ConvexHull:
                    return HullFace(store, s, c, dir, verts, out normal, out id);
            }
            verts[0] = c.Support(dir);
            normal = dir;
            return 1;
        }

        static int BoxFace(in Convex c, in V3 dir, V3* verts, out V3 normal, out int id)
        {
            var l = c.InvRot * dir;
            var al = M.Abs(l);
            int axis = al.x >= al.y && al.x >= al.z ? 0 : al.y >= al.z ? 1 : 2;
            float sign = l[axis] >= 0f ? 1f : -1f;
            id = axis * 2 + (sign > 0f ? 0 : 1);
            int u = axis == 2 ? 0 : axis + 1;
            int v = axis == 0 ? 2 : axis == 1 ? 0 : 1;
            var h = c.Half;
            var ln = default(V3);
            ln[axis] = sign;
            normal = c.Rot * ln;
            float hu = h[u], hv = h[v];
            for (int k = 0; k < 4; k++)
            {
                int kk = sign > 0f ? k : 3 - k;
                float su = kk == 1 || kk == 2 ? hu : -hu;
                float sv = kk >= 2 ? hv : -hv;
                var p = default(V3);
                p[axis] = sign * h[axis];
                p[u] = su;
                p[v] = sv;
                verts[k] = c.P0 + c.Rot * p;
            }
            return 4;
        }

        static int CylinderFace(in Shape s, in Convex c, in V3 dir, V3* verts, out V3 normal, out int id)
        {
            var l = c.InvRot * dir;
            float rl = MathF.Sqrt(l.x * l.x + l.z * l.z);
            float r = c.Half.x, h = c.Half.y;
            float len = MathF.Sqrt(rl * rl + l.y * l.y);
            if (MathF.Abs(l.y) >= 0.7f * len || rl < 1e-12f)
            {
                float sy = l.y >= 0f ? 1f : -1f;
                int sides = (int)s.C.z;
                if (sides < 3) sides = 3;
                if (sides > MaxPolygon) sides = MaxPolygon;
                float step = M.TwoPi / sides;
                for (int k = 0; k < sides; k++)
                {
                    M.SinCos(step * k, out float sn, out float cs);
                    verts[k] = c.P0 + c.Rot * new V3(cs * r, sy * h, sn * r);
                }
                normal = c.Rot * new V3(0f, sy, 0f);
                id = sy > 0f ? 0 : 1;
                return sides;
            }
            var radial = new V3(l.x / rl, 0f, l.z / rl);
            normal = c.Rot * radial;
            verts[0] = c.P0 + c.Rot * new V3(radial.x * r, -h, radial.z * r);
            verts[1] = c.P0 + c.Rot * new V3(radial.x * r, h, radial.z * r);
            id = 2;
            return 2;
        }

        static int HullFace(in ShapeStore store, in Shape s, in Convex c, in V3 dir, V3* verts, out V3 normal, out int id)
        {
            id = 0;
            if (s.Count2 <= 0)
            {
                verts[0] = c.Support(dir);
                normal = dir;
                return 1;
            }
            var l = c.InvRot * dir;
            var faces = store.Faces.Ptr + s.Data2;
            int best = 0;
            float bv = M.Dot(faces[0].Normal, l);
            for (int f = 1; f < s.Count2; f++)
            {
                float v = M.Dot(faces[f].Normal, l);
                if (v > bv)
                {
                    bv = v;
                    best = f;
                }
            }
            ref var face = ref faces[best];
            var idx = store.FaceIndices.Ptr + face.FirstIndex;
            int n = face.Count < MaxPolygon ? face.Count : MaxPolygon;
            for (int k = 0; k < n; k++) verts[k] = c.P0 + c.Rot * c.Verts[idx[k]];
            normal = c.Rot * face.Normal;
            id = best;
            return n;
        }
    }
}
