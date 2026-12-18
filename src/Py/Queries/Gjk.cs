using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public struct ConvexDistance
    {
        public float Distance;
        public V3 Normal;
        public V3 PointA;
        public V3 PointB;
        public float Lower;
        public V3 Axis;
        public int Iterations;
    }

    public static unsafe partial class Gjk
    {
        const int MaxIterations = 48;
        const int MaxEpaIterations = 48;
        const int MaxFaces = 128;

        struct Vert
        {
            public V3 W;
            public V3 A;
            public V3 B;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ConvexDistance Distance(in Convex a, in Convex b)
        {
            Distance(a, b, out var d);
            return d;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Distance(in Convex a, in Convex b, out ConvexDistance d)
        {
            if (a.Type == ShapeType.Sphere && b.Type == ShapeType.Sphere) d = SphereSphere(a.P0, a.Radius, b.P0, b.Radius);
            else if (!ClosedForm(a, b, out d)) GjkDistance(a, b, out d);
        }

        public static ConvexDistance GjkDistance(in Convex a, in Convex b)
        {
            GjkDistance(a, b, out var r);
            return r;
        }

        internal static void GjkDistance(in Convex a, in Convex b, out ConvexDistance r)
        {
            CoreDistance(a, b, out r);
            float rr = a.Radius + b.Radius;
            r.Distance -= rr;
            r.Lower -= rr;
            r.PointA -= r.Normal * a.Radius;
            r.PointB += r.Normal * b.Radius;
        }

        public static ConvexDistance CoreDistance(in Convex a, in Convex b)
        {
            CoreDistance(a, b, out var r);
            return r;
        }

        internal static void CoreDistance(in Convex a, in Convex b, out ConvexDistance r)
        {
            if (a.Type == ShapeType.Box && b.Type != ShapeType.Box) CoreDistanceRaw(ClipBox(a, b), b, out r);
            else if (b.Type == ShapeType.Box && a.Type != ShapeType.Box) CoreDistanceRaw(a, ClipBox(b, a), out r);
            else if (a.Type == ShapeType.Box && b.Type == ShapeType.Box)
            {
                var ca = ClipBox(a, b);
                CoreDistanceRaw(ca, ClipBox(b, ca), out r);
            }
            else CoreDistanceRaw(a, b, out r);
        }

        static Convex ClipBox(in Convex box, in Convex other)
        {
            var c = other.Center;
            var local = box.InvRot * (c - box.P0);
            var h = box.Half;
            var clamped = new V3(M.Clamp(local.x, -h.x, h.x), M.Clamp(local.y, -h.y, h.y), M.Clamp(local.z, -h.z, h.z));
            var ax = box.Rot * new V3(1f, 0f, 0f);
            var ay = box.Rot * new V3(0f, 1f, 0f);
            var az = box.Rot * new V3(0f, 0f, 1f);
            var lo = new V3(M.Dot(other.Support(-ax) - box.P0, ax), M.Dot(other.Support(-ay) - box.P0, ay), M.Dot(other.Support(-az) - box.P0, az));
            var hi = new V3(M.Dot(other.Support(ax) - box.P0, ax), M.Dot(other.Support(ay) - box.P0, ay), M.Dot(other.Support(az) - box.P0, az));
            var size = hi - lo;
            float reach = M.Max(M.Length(local - clamped), M.Max(size.x, M.Max(size.y, size.z))) * 1.001f + 1e-4f;
            lo -= new V3(reach);
            hi += new V3(reach);
            lo = M.Max(lo, -h);
            hi = M.Min(hi, h);
            if (lo.x > hi.x || lo.y > hi.y || lo.z > hi.z) return box;
            var r = box;
            r.Half = (hi - lo) * 0.5f;
            r.P0 = box.P0 + box.Rot * ((hi + lo) * 0.5f);
            return r;
        }

        static void CoreDistanceRaw(in Convex a, in Convex b, out ConvexDistance res)
        {
            var s = stackalloc Vert[4];
            var lambda = stackalloc float[4];
            var prevS = stackalloc Vert[4];
            var prevL = stackalloc float[4];
            int n = 0;
            var v = a.Center - b.Center;
            if (M.LengthSq(v) < 1e-12f) v = new V3(1f, 0f, 0f);
            float vv = float.MaxValue;
            float lower = -float.MaxValue;
            var axis = default(V3);
            int it = 0;
            bool overlap = false;
            for (; it < MaxIterations; it++)
            {
                var pa = a.Support(-v);
                var pb = b.Support(v);
                var w = pa - pb;
                float vl2 = M.LengthSq(v);
                float vw = M.Dot(v, w);
                if (vl2 > 1e-24f)
                {
                    float il = 1f / MathF.Sqrt(vl2);
                    if (vw * il > lower)
                    {
                        lower = vw * il;
                        axis = v * il;
                    }
                }
                if (n > 0 && vl2 - vw <= 1e-6f * vl2 + 1e-14f) break;
                bool dup = false;
                for (int i = 0; i < n; i++)
                    if (M.LengthSq(s[i].W - w) < 1e-14f) dup = true;
                if (dup) break;
                for (int i = 0; i < n; i++)
                {
                    prevS[i] = s[i];
                    prevL[i] = lambda[i];
                }
                int prevN = n;
                s[n].W = w;
                s[n].A = pa;
                s[n].B = pb;
                n++;
                n = Closest(s, lambda, n, out var nv);
                float nvv = M.LengthSq(nv);
                if (n == 4 || nvv < 1e-14f)
                {
                    overlap = true;
                    break;
                }
                if (nvv >= vv)
                {
                    for (int i = 0; i < prevN; i++)
                    {
                        s[i] = prevS[i];
                        lambda[i] = prevL[i];
                    }
                    n = prevN;
                    break;
                }
                vv = nvv;
                v = nv;
            }
            if (overlap)
            {
                Epa(a, b, s, n, it, out res);
                return;
            }
            res = default;
            res.Iterations = it;
            var ca = default(V3);
            var cb = default(V3);
            for (int i = 0; i < n; i++)
            {
                ca += s[i].A * lambda[i];
                cb += s[i].B * lambda[i];
            }
            var d = ca - cb;
            float dist = M.Length(d);
            res.Distance = dist;
            res.Normal = dist > 1e-9f ? d / dist : M.NormalizeSafe(a.Center - b.Center, V3.Up);
            res.PointA = ca;
            res.PointB = cb;
            if (lower > dist || lower == -float.MaxValue)
            {
                lower = dist;
                axis = res.Normal;
            }
            res.Lower = lower;
            res.Axis = axis;
        }

        static int Closest(Vert* s, float* l, int n, out V3 v)
        {
            switch (n)
            {
                case 1:
                    l[0] = 1f;
                    v = s[0].W;
                    return 1;
                case 2:
                    return Segment(s, l, out v);
                case 3:
                    return Triangle(s, l, out v);
                default:
                    return Tetra(s, l, out v);
            }
        }

        static int Segment(Vert* s, float* l, out V3 v)
        {
            var a = s[0].W;
            var ab = s[1].W - a;
            float t = -M.Dot(a, ab);
            float d = M.LengthSq(ab);
            if (t <= 0f || d <= 1e-20f)
            {
                l[0] = 1f;
                v = a;
                return 1;
            }
            if (t >= d)
            {
                s[0] = s[1];
                l[0] = 1f;
                v = s[0].W;
                return 1;
            }
            t /= d;
            l[0] = 1f - t;
            l[1] = t;
            v = a + ab * t;
            return 2;
        }

        static int Triangle(Vert* s, float* l, out V3 v)
        {
            var a = s[0].W;
            var b = s[1].W;
            var c = s[2].W;
            var ab = b - a;
            var ac = c - a;
            var ap = -a;
            float d1 = M.Dot(ab, ap), d2 = M.Dot(ac, ap);
            if (d1 <= 0f && d2 <= 0f)
            {
                l[0] = 1f;
                v = a;
                return 1;
            }
            var bp = -b;
            float d3 = M.Dot(ab, bp), d4 = M.Dot(ac, bp);
            if (d3 >= 0f && d4 <= d3)
            {
                s[0] = s[1];
                l[0] = 1f;
                v = b;
                return 1;
            }
            float vc = d1 * d4 - d3 * d2;
            if (vc <= 0f && d1 >= 0f && d3 <= 0f)
            {
                float t = d1 / (d1 - d3);
                l[0] = 1f - t;
                l[1] = t;
                v = a + ab * t;
                return 2;
            }
            var cp = -c;
            float d5 = M.Dot(ab, cp), d6 = M.Dot(ac, cp);
            if (d6 >= 0f && d5 <= d6)
            {
                s[0] = s[2];
                l[0] = 1f;
                v = c;
                return 1;
            }
            float vb = d5 * d2 - d1 * d6;
            if (vb <= 0f && d2 >= 0f && d6 <= 0f)
            {
                float t = d2 / (d2 - d6);
                s[1] = s[2];
                l[0] = 1f - t;
                l[1] = t;
                v = a + ac * t;
                return 2;
            }
            float va = d3 * d6 - d5 * d4;
            if (va <= 0f && d4 - d3 >= 0f && d5 - d6 >= 0f)
            {
                float t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                s[0] = s[1];
                s[1] = s[2];
                l[0] = 1f - t;
                l[1] = t;
                v = b + (c - b) * t;
                return 2;
            }
            float den = 1f / (va + vb + vc);
            float bv = vb * den, cw = vc * den;
            l[0] = 1f - bv - cw;
            l[1] = bv;
            l[2] = cw;
            v = a + ab * bv + ac * cw;
            return 3;
        }

        static int Tetra(Vert* s, float* l, out V3 v)
        {
            var bestS = stackalloc Vert[3];
            var bestL = stackalloc float[3];
            var tmp = stackalloc Vert[3];
            var tl = stackalloc float[3];
            int bestN = 0;
            float best = float.MaxValue;
            bool inside = true;
            v = default;
            var e1 = s[1].W - s[0].W;
            var e2 = s[2].W - s[0].W;
            var e3 = s[3].W - s[0].W;
            float vol = M.Dot(M.Cross(e1, e2), e3);
            float span = M.Max(M.Max(M.LengthSq(e1), M.LengthSq(e2)), M.LengthSq(e3));
            bool flat = vol * vol <= 1e-10f * span * span * span;
            for (int f = 0; f < 4; f++)
            {
                int i0 = f == 0 ? 1 : 0;
                int i1 = f <= 1 ? 2 : 1;
                int i2 = f <= 2 ? 3 : 2;
                var a = s[i0].W;
                var nrm = M.Cross(s[i1].W - a, s[i2].W - a);
                float side = M.Dot(nrm, s[f].W - a);
                float org = M.Dot(nrm, -a);
                if (!flat && side * org >= 0f && MathF.Abs(side) > 1e-20f) continue;
                inside = false;
                tmp[0] = s[i0];
                tmp[1] = s[i1];
                tmp[2] = s[i2];
                int tn = Triangle(tmp, tl, out var tv);
                float d = M.LengthSq(tv);
                if (d < best)
                {
                    best = d;
                    bestN = tn;
                    v = tv;
                    for (int k = 0; k < tn; k++)
                    {
                        bestS[k] = tmp[k];
                        bestL[k] = tl[k];
                    }
                }
            }
            if (inside)
            {
                v = default;
                return 4;
            }
            for (int k = 0; k < bestN; k++)
            {
                s[k] = bestS[k];
                l[k] = bestL[k];
            }
            return bestN;
        }

        struct Face
        {
            public int I0;
            public int I1;
            public int I2;
            public V3 N;
            public float D;
            public int Live;
        }

        static void Epa(in Convex a, in Convex b, Vert* simplex, int n, int gjkIterations, out ConvexDistance res)
        {
            var verts = stackalloc Vert[MaxEpaIterations + 8];
            var faces = stackalloc Face[MaxFaces];
            var edges = stackalloc int[MaxFaces * 3 * 2];
            int vn = 0;
            for (int i = 0; i < n; i++) verts[vn++] = simplex[i];
            if (vn < 4) vn = BlowUp(a, b, verts, vn);
            res = default;
            res.Iterations = gjkIterations;
            if (vn < 4)
            {
                res.Distance = 0f;
                res.Normal = M.NormalizeSafe(a.Center - b.Center, V3.Up);
                res.PointA = verts[0].A;
                res.PointB = verts[0].B;
                res.Lower = 0f;
                res.Axis = res.Normal;
                return;
            }
            if (M.Dot(M.Cross(verts[1].W - verts[0].W, verts[2].W - verts[0].W), verts[3].W - verts[0].W) > 0f)
                (verts[1], verts[2]) = (verts[2], verts[1]);
            int fn = 0;
            AddFace(faces, ref fn, verts, 0, 1, 2);
            AddFace(faces, ref fn, verts, 0, 3, 1);
            AddFace(faces, ref fn, verts, 0, 2, 3);
            AddFace(faces, ref fn, verts, 1, 3, 2);
            int bestFace = 0;
            for (int it = 0; it < MaxEpaIterations; it++)
            {
                bestFace = -1;
                float bd = float.MaxValue;
                for (int f = 0; f < fn; f++)
                    if (faces[f].Live != 0 && faces[f].D < bd)
                    {
                        bd = faces[f].D;
                        bestFace = f;
                    }
                if (bestFace < 0) break;
                var nrm = faces[bestFace].N;
                var pa = a.Support(nrm);
                var pb = b.Support(-nrm);
                var w = pa - pb;
                if (M.Dot(w, nrm) - bd < 1e-5f + 1e-5f * bd || vn >= MaxEpaIterations + 7) break;
                int ni = vn++;
                verts[ni].W = w;
                verts[ni].A = pa;
                verts[ni].B = pb;
                int en = 0;
                for (int f = 0; f < fn; f++)
                {
                    if (faces[f].Live == 0) continue;
                    if (M.Dot(faces[f].N, w - verts[faces[f].I0].W) <= 0f) continue;
                    faces[f].Live = 0;
                    AddEdge(edges, ref en, faces[f].I0, faces[f].I1);
                    AddEdge(edges, ref en, faces[f].I1, faces[f].I2);
                    AddEdge(edges, ref en, faces[f].I2, faces[f].I0);
                }
                int w2 = 0;
                for (int f = 0; f < fn; f++)
                    if (faces[f].Live != 0) faces[w2++] = faces[f];
                fn = w2;
                bool full = false;
                for (int e = 0; e < en; e += 2)
                {
                    if (edges[e] < 0) continue;
                    if (fn >= MaxFaces)
                    {
                        full = true;
                        break;
                    }
                    AddFace(faces, ref fn, verts, edges[e], edges[e + 1], ni);
                }
                if (full) break;
            }
            if (bestFace < 0 || bestFace >= fn) bestFace = 0;
            var fc = faces[bestFace];
            var v0 = verts[fc.I0];
            var v1 = verts[fc.I1];
            var v2 = verts[fc.I2];
            var p = fc.N * fc.D;
            Bary(p, v0.W, v1.W, v2.W, out float l0, out float l1, out float l2);
            res.PointA = v0.A * l0 + v1.A * l1 + v2.A * l2;
            res.PointB = v0.B * l0 + v1.B * l1 + v2.B * l2;
            res.Distance = -fc.D;
            res.Normal = -fc.N;
            res.Lower = res.Distance;
            res.Axis = res.Normal;
        }

        static void AddFace(Face* faces, ref int fn, Vert* v, int i0, int i1, int i2)
        {
            var n = M.Cross(v[i1].W - v[i0].W, v[i2].W - v[i0].W);
            float l = M.Length(n);
            if (l < 1e-12f)
            {
                faces[fn++] = new Face { I0 = i0, I1 = i1, I2 = i2, N = V3.Up, D = float.MaxValue, Live = 0 };
                return;
            }
            n /= l;
            float d = M.Dot(n, v[i0].W);
            if (d < 0f)
            {
                n = -n;
                d = -d;
                (i1, i2) = (i2, i1);
            }
            faces[fn++] = new Face { I0 = i0, I1 = i1, I2 = i2, N = n, D = d, Live = 1 };
        }

        static void AddEdge(int* edges, ref int en, int a, int b)
        {
            for (int e = 0; e < en; e += 2)
            {
                if (edges[e] == b && edges[e + 1] == a)
                {
                    edges[e] = -1;
                    edges[e + 1] = -1;
                    return;
                }
            }
            edges[en++] = a;
            edges[en++] = b;
        }

        static int BlowUp(in Convex a, in Convex b, Vert* v, int n)
        {
            var dirs = stackalloc V3[6];
            dirs[0] = V3.Right;
            dirs[1] = V3.Left;
            dirs[2] = V3.Up;
            dirs[3] = V3.Down;
            dirs[4] = V3.Forward;
            dirs[5] = V3.Back;
            if (n == 1)
            {
                for (int i = 0; i < 6; i++)
                {
                    var c = Make(a, b, dirs[i]);
                    if (M.LengthSq(c.W - v[0].W) > 1e-10f)
                    {
                        v[n++] = c;
                        break;
                    }
                }
                if (n == 1) return n;
            }
            if (n == 2)
            {
                var d = v[1].W - v[0].W;
                M.OrthonormalBasis(M.Normalize(d), out var t1, out var t2);
                var cands = stackalloc V3[4];
                cands[0] = t1;
                cands[1] = t2;
                cands[2] = -t1;
                cands[3] = -t2;
                for (int i = 0; i < 4; i++)
                {
                    var c = Make(a, b, cands[i]);
                    if (M.LengthSq(M.Cross(v[1].W - v[0].W, c.W - v[0].W)) > 1e-12f)
                    {
                        v[n++] = c;
                        break;
                    }
                }
                if (n == 2) return n;
            }
            if (n == 3)
            {
                var nrm = M.Cross(v[1].W - v[0].W, v[2].W - v[0].W);
                float l = M.Length(nrm);
                if (l < 1e-12f) return n;
                nrm /= l;
                var c = Make(a, b, nrm);
                if (MathF.Abs(M.Dot(c.W - v[0].W, nrm)) < 1e-7f) c = Make(a, b, -nrm);
                if (MathF.Abs(M.Dot(c.W - v[0].W, nrm)) < 1e-7f) return n;
                v[n++] = c;
            }
            return n;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vert Make(in Convex a, in Convex b, V3 d)
        {
            var pa = a.Support(d);
            var pb = b.Support(-d);
            return new Vert { W = pa - pb, A = pa, B = pb };
        }

        static void Bary(V3 p, V3 a, V3 b, V3 c, out float u, out float v, out float w)
        {
            var v0 = b - a;
            var v1 = c - a;
            var v2 = p - a;
            float d00 = M.Dot(v0, v0), d01 = M.Dot(v0, v1), d11 = M.Dot(v1, v1), d20 = M.Dot(v2, v0), d21 = M.Dot(v2, v1);
            float den = d00 * d11 - d01 * d01;
            if (MathF.Abs(den) < 1e-20f)
            {
                u = 1f;
                v = 0f;
                w = 0f;
                return;
            }
            v = (d11 * d20 - d01 * d21) / den;
            w = (d00 * d21 - d01 * d20) / den;
            u = 1f - v - w;
        }
    }
}
