using System;

namespace Py
{
    public unsafe partial struct ShapeStore
    {
        struct HullTri
        {
            public int A;
            public int B;
            public int C;
            public V3 N;
            public float D;
            public int Live;
        }

        public int AddConvexHull(ReadOnlySpan<V3> points, float convexRadius = 0f)
        {
            var bb = Aabb.Empty;
            float maxAbs = 0f;
            for (int i = 0; i < points.Length; i++)
            {
                bb.Include(points[i]);
                maxAbs = M.Max(maxAbs, M.CMax(M.Abs(points[i])));
            }
            float size = points.Length > 0 ? M.CMax(bb.Extents) : 0f;
            float eps = M.Max(size * 1e-5f, maxAbs * 8f * M.Epsilon);
            var pts = new Buf<V3>(points.Length + 1);
            float weld2 = eps * eps;
            for (int i = 0; i < points.Length; i++)
            {
                var p = points[i];
                bool dup = false;
                for (int j = 0; j < pts.Length; j++)
                {
                    if (M.LengthSq(pts.Ptr[j] - p) <= weld2)
                    {
                        dup = true;
                        break;
                    }
                }
                if (!dup) pts.Add(p);
            }
            var loops = new Buf<int>(64);
            var loopStart = new Buf<int>(16);
            var loopNormal = new Buf<V3>(16);
            BuildHullLoops(ref pts, eps, ref loops, ref loopStart, ref loopNormal, out int keepA, out int keepB);
            var remap = new Buf<int>(pts.Length + 1);
            remap.Resize(pts.Length);
            for (int i = 0; i < pts.Length; i++) remap.Ptr[i] = -1;
            for (int i = 0; i < loops.Length; i++) remap.Ptr[loops.Ptr[i]] = 0;
            if (loops.Length == 0)
            {
                if (keepA >= 0) remap.Ptr[keepA] = 0;
                if (keepB >= 0) remap.Ptr[keepB] = 0;
            }
            int first = Vertices.Length;
            int count = 0;
            var hb = Aabb.Empty;
            for (int i = 0; i < pts.Length; i++)
            {
                if (remap.Ptr[i] < 0) continue;
                remap.Ptr[i] = count++;
                Vertices.Add(pts.Ptr[i]);
                hb.Include(pts.Ptr[i]);
            }
            var verts = Vertices.Ptr + first;
            int faceFirst = Faces.Length;
            int faceCount = loopStart.Length;
            for (int f = 0; f < faceCount; f++)
            {
                int ls = loopStart.Ptr[f];
                int le = f + 1 < faceCount ? loopStart.Ptr[f + 1] : loops.Length;
                var n = loopNormal.Ptr[f];
                float d = -float.MaxValue;
                int fi = FaceIndices.Length;
                for (int k = ls; k < le; k++)
                {
                    int vi = remap.Ptr[loops.Ptr[k]];
                    FaceIndices.Add(vi);
                    d = M.Max(d, M.Dot(n, verts[vi]));
                }
                Faces.Add(new HullFace { Normal = n, Distance = d, FirstIndex = fi, Count = le - ls });
            }
            var s = default(Shape);
            s.Type = ShapeType.ConvexHull;
            s.Data = first;
            s.Count = count;
            s.Data2 = faceFirst;
            s.Count2 = faceCount;
            s.Radius = convexRadius;
            s.Orientation = Q.Identity;
            s.LocalBounds = count > 0 ? hb.Expanded(convexRadius) : new Aabb(default, default);
            s.Mass = HullMass(verts, count, FaceIndices.Ptr, Faces.Ptr + faceFirst, faceCount, hb);
            pts.Dispose();
            loops.Dispose();
            loopStart.Dispose();
            loopNormal.Dispose();
            remap.Dispose();
            return Shapes.Add(s);
        }

        static void BuildHullLoops(ref Buf<V3> pts, float eps, ref Buf<int> loops, ref Buf<int> loopStart, ref Buf<V3> loopNormal, out int keepA, out int keepB)
        {
            keepA = -1;
            keepB = -1;
            int n = pts.Length;
            if (n == 0) return;
            var p = pts.Ptr;
            keepA = 0;
            var ext = stackalloc int[6];
            for (int k = 0; k < 6; k++) ext[k] = 0;
            for (int i = 1; i < n; i++)
            {
                for (int axis = 0; axis < 3; axis++)
                {
                    if (p[i][axis] < p[ext[axis * 2]][axis]) ext[axis * 2] = i;
                    if (p[i][axis] > p[ext[axis * 2 + 1]][axis]) ext[axis * 2 + 1] = i;
                }
            }
            int i0 = 0, i1 = 0;
            float bd = -1f;
            for (int a = 0; a < 6; a++)
            {
                for (int b = a + 1; b < 6; b++)
                {
                    float d = M.LengthSq(p[ext[a]] - p[ext[b]]);
                    if (d > bd)
                    {
                        bd = d;
                        i0 = ext[a];
                        i1 = ext[b];
                    }
                }
            }
            if (bd <= eps * eps) return;
            keepA = i0;
            keepB = i1;
            var dir = p[i1] - p[i0];
            float dl2 = M.LengthSq(dir);
            int i2 = -1;
            float best = eps * eps;
            for (int i = 0; i < n; i++)
            {
                float d = M.LengthSq(M.Cross(p[i] - p[i0], dir)) / dl2;
                if (d > best)
                {
                    best = d;
                    i2 = i;
                }
            }
            if (i2 < 0) return;
            var pn = M.Normalize(M.Cross(dir, p[i2] - p[i0]));
            int i3 = -1;
            best = eps;
            for (int i = 0; i < n; i++)
            {
                float d = MathF.Abs(M.Dot(pn, p[i] - p[i0]));
                if (d > best)
                {
                    best = d;
                    i3 = i;
                }
            }
            if (i3 < 0)
            {
                PlanarHull(p, n, pn, i0, eps, ref loops, ref loopStart, ref loopNormal);
                return;
            }
            var tris = new Buf<HullTri>(64);
            var owner = new Buf<int>(n + 1);
            owner.Resize(n);
            var edges = new Buf<int>(64);
            var centroid = (p[i0] + p[i1] + p[i2] + p[i3]) * 0.25f;
            AddHullTri(ref tris, p, i0, i1, i2, centroid);
            AddHullTri(ref tris, p, i0, i1, i3, centroid);
            AddHullTri(ref tris, p, i0, i2, i3, centroid);
            AddHullTri(ref tris, p, i1, i2, i3, centroid);
            for (int i = 0; i < n; i++) owner.Ptr[i] = AssignOwner(tris.Ptr, 0, tris.Length, p[i], eps);
            owner.Ptr[i0] = -2;
            owner.Ptr[i1] = -2;
            owner.Ptr[i2] = -2;
            owner.Ptr[i3] = -2;
            for (int guard = 0; guard < n; guard++)
            {
                int bp = -1;
                float bdist = 0f;
                for (int i = 0; i < n; i++)
                {
                    int o = owner.Ptr[i];
                    if (o < 0) continue;
                    float d = M.Dot(tris.Ptr[o].N, p[i]) - tris.Ptr[o].D;
                    if (d > bdist)
                    {
                        bdist = d;
                        bp = i;
                    }
                }
                if (bp < 0) break;
                var q = p[bp];
                edges.Clear();
                int tn = tris.Length;
                for (int f = 0; f < tn; f++)
                {
                    ref var t = ref tris.Ptr[f];
                    if (t.Live == 0 || M.Dot(t.N, q) - t.D <= eps) continue;
                    t.Live = 0;
                    AddHullEdge(ref edges, t.A, t.B);
                    AddHullEdge(ref edges, t.B, t.C);
                    AddHullEdge(ref edges, t.C, t.A);
                }
                int newStart = tris.Length;
                for (int e = 0; e < edges.Length; e += 2)
                {
                    if (edges.Ptr[e] < 0) continue;
                    AddHullTriOriented(ref tris, p, edges.Ptr[e], edges.Ptr[e + 1], bp);
                }
                owner.Ptr[bp] = -2;
                for (int i = 0; i < n; i++)
                {
                    int o = owner.Ptr[i];
                    if (o < 0 || tris.Ptr[o].Live != 0) continue;
                    owner.Ptr[i] = AssignOwner(tris.Ptr, newStart, tris.Length, p[i], eps);
                }
            }
            MergeHullFaces(p, n, ref tris, eps, ref loops, ref loopStart, ref loopNormal);
            tris.Dispose();
            owner.Dispose();
            edges.Dispose();
        }

        static int AssignOwner(HullTri* tris, int from, int to, V3 q, float eps)
        {
            for (int f = from; f < to; f++)
            {
                if (tris[f].Live == 0) continue;
                if (M.Dot(tris[f].N, q) - tris[f].D > eps) return f;
            }
            return -1;
        }

        static void AddHullEdge(ref Buf<int> edges, int a, int b)
        {
            for (int e = 0; e < edges.Length; e += 2)
            {
                if (edges.Ptr[e] == b && edges.Ptr[e + 1] == a)
                {
                    edges.Ptr[e] = -1;
                    edges.Ptr[e + 1] = -1;
                    return;
                }
            }
            edges.Add(a);
            edges.Add(b);
        }

        static void AddHullTri(ref Buf<HullTri> tris, V3* p, int a, int b, int c, V3 inside)
        {
            var nrm = M.NormalizeSafe(M.Cross(p[b] - p[a], p[c] - p[a]), V3.Up);
            if (M.Dot(nrm, inside - p[a]) > 0f)
            {
                (b, c) = (c, b);
                nrm = -nrm;
            }
            tris.Add(new HullTri { A = a, B = b, C = c, N = nrm, D = M.Dot(nrm, p[a]), Live = 1 });
        }

        static void AddHullTriOriented(ref Buf<HullTri> tris, V3* p, int a, int b, int c)
        {
            var nrm = M.NormalizeSafe(M.Cross(p[b] - p[a], p[c] - p[a]), V3.Up);
            tris.Add(new HullTri { A = a, B = b, C = c, N = nrm, D = M.Max(M.Max(M.Dot(nrm, p[a]), M.Dot(nrm, p[b])), M.Dot(nrm, p[c])), Live = 1 });
        }

        static void PlanarHull(V3* p, int n, V3 normal, int start, float eps, ref Buf<int> loops, ref Buf<int> loopStart, ref Buf<V3> loopNormal)
        {
            M.OrthonormalBasis(normal, out var t1, out var t2);
            int s = 0;
            for (int i = 1; i < n; i++)
            {
                float ui = M.Dot(p[i], t1), us = M.Dot(p[s], t1);
                if (ui < us || (ui == us && M.Dot(p[i], t2) < M.Dot(p[s], t2))) s = i;
            }
            var ring = new Buf<int>(16);
            int cur = s;
            for (int guard = 0; guard <= n; guard++)
            {
                ring.Add(cur);
                int next = cur == 0 ? 1 : 0;
                for (int i = 0; i < n; i++)
                {
                    if (i == cur || i == next) continue;
                    var a = p[next] - p[cur];
                    var b = p[i] - p[cur];
                    float cr = M.Dot(M.Cross(a, b), normal);
                    if (cr < -eps * M.Length(a) || (MathF.Abs(cr) <= eps * M.Length(a) && M.LengthSq(b) > M.LengthSq(a))) next = i;
                }
                cur = next;
                if (cur == s) break;
            }
            loopStart.Add(loops.Length);
            loopNormal.Add(normal);
            for (int i = 0; i < ring.Length; i++) loops.Add(ring.Ptr[i]);
            loopStart.Add(loops.Length);
            loopNormal.Add(-normal);
            for (int i = ring.Length - 1; i >= 0; i--) loops.Add(ring.Ptr[i]);
            ring.Dispose();
        }

        static void MergeHullFaces(V3* p, int n, ref Buf<HullTri> all, float eps, ref Buf<int> loops, ref Buf<int> loopStart, ref Buf<V3> loopNormal)
        {
            var tris = new Buf<HullTri>(all.Length);
            for (int i = 0; i < all.Length; i++)
                if (all.Ptr[i].Live != 0) tris.Add(all.Ptr[i]);
            int tc = tris.Length;
            var t = tris.Ptr;
            var degree = new Buf<int>(n + 2);
            degree.Resize(n + 1);
            for (int i = 0; i < tc; i++)
            {
                degree.Ptr[t[i].A + 1]++;
                degree.Ptr[t[i].B + 1]++;
                degree.Ptr[t[i].C + 1]++;
            }
            for (int i = 0; i < n; i++) degree.Ptr[i + 1] += degree.Ptr[i];
            var incident = new Buf<int>(tc * 3 + 1);
            incident.Resize(tc * 3);
            var fill = new Buf<int>(n + 1);
            fill.Resize(n);
            for (int i = 0; i < tc; i++)
            {
                incident.Ptr[degree.Ptr[t[i].A] + fill.Ptr[t[i].A]++] = i;
                incident.Ptr[degree.Ptr[t[i].B] + fill.Ptr[t[i].B]++] = i;
                incident.Ptr[degree.Ptr[t[i].C] + fill.Ptr[t[i].C]++] = i;
            }
            var group = new Buf<int>(tc + 1);
            group.Resize(tc);
            for (int i = 0; i < tc; i++) group.Ptr[i] = -1;
            var stack = new Buf<int>(32);
            var members = new Buf<int>(32);
            var edges = new Buf<int>(64);
            var ring = new Buf<int>(32);
            float tol = eps * 3f;
            for (int seed = 0; seed < tc; seed++)
            {
                if (group.Ptr[seed] >= 0) continue;
                var sn = t[seed].N;
                float sd = M.Dot(sn, p[t[seed].A]);
                members.Clear();
                stack.Clear();
                stack.Add(seed);
                group.Ptr[seed] = seed;
                while (stack.Length > 0)
                {
                    int cur = stack.Ptr[--stack.Length];
                    members.Add(cur);
                    for (int k = 0; k < 3; k++)
                    {
                        int ea = k == 0 ? t[cur].A : k == 1 ? t[cur].B : t[cur].C;
                        int eb = k == 0 ? t[cur].B : k == 1 ? t[cur].C : t[cur].A;
                        for (int j = degree.Ptr[eb]; j < degree.Ptr[eb + 1]; j++)
                        {
                            int u = incident.Ptr[j];
                            if (group.Ptr[u] >= 0) continue;
                            if (!HasEdge(t[u], eb, ea)) continue;
                            if (M.Dot(t[u].N, sn) < 0.999f) continue;
                            if (MathF.Abs(M.Dot(sn, p[t[u].A]) - sd) > tol || MathF.Abs(M.Dot(sn, p[t[u].B]) - sd) > tol || MathF.Abs(M.Dot(sn, p[t[u].C]) - sd) > tol) continue;
                            group.Ptr[u] = seed;
                            stack.Add(u);
                        }
                    }
                }
                edges.Clear();
                for (int m = 0; m < members.Length; m++)
                {
                    ref var tm = ref t[members.Ptr[m]];
                    AddHullEdge(ref edges, tm.A, tm.B);
                    AddHullEdge(ref edges, tm.B, tm.C);
                    AddHullEdge(ref edges, tm.C, tm.A);
                }
                ring.Clear();
                if (!ChainLoop(ref edges, ref ring))
                {
                    for (int m = 0; m < members.Length; m++)
                    {
                        ref var tm = ref t[members.Ptr[m]];
                        loopStart.Add(loops.Length);
                        loopNormal.Add(tm.N);
                        loops.Add(tm.A);
                        loops.Add(tm.B);
                        loops.Add(tm.C);
                    }
                    continue;
                }
                RemoveCollinear(p, ref ring, eps);
                var nn = default(V3);
                for (int i = 0; i < ring.Length; i++)
                {
                    var a = p[ring.Ptr[i]];
                    var b = p[ring.Ptr[(i + 1) % ring.Length]];
                    nn += new V3((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y));
                }
                loopStart.Add(loops.Length);
                loopNormal.Add(M.NormalizeSafe(nn, sn));
                for (int i = 0; i < ring.Length; i++) loops.Add(ring.Ptr[i]);
            }
            tris.Dispose();
            degree.Dispose();
            incident.Dispose();
            fill.Dispose();
            group.Dispose();
            stack.Dispose();
            members.Dispose();
            edges.Dispose();
            ring.Dispose();
        }

        static bool HasEdge(in HullTri t, int a, int b) =>
            (t.A == a && t.B == b) || (t.B == a && t.C == b) || (t.C == a && t.A == b);

        static bool ChainLoop(ref Buf<int> edges, ref Buf<int> ring)
        {
            int start = -1;
            int count = 0;
            for (int e = 0; e < edges.Length; e += 2)
            {
                if (edges.Ptr[e] < 0) continue;
                count++;
                if (start < 0 || edges.Ptr[e] < edges.Ptr[start]) start = e;
            }
            if (start < 0 || count < 3) return false;
            int first = edges.Ptr[start];
            int cur = edges.Ptr[start + 1];
            ring.Add(first);
            for (int guard = 0; guard < count; guard++)
            {
                if (cur == first) return ring.Length == count;
                ring.Add(cur);
                int next = -1;
                for (int e = 0; e < edges.Length; e += 2)
                {
                    if (edges.Ptr[e] == cur)
                    {
                        next = edges.Ptr[e + 1];
                        break;
                    }
                }
                if (next < 0) return false;
                cur = next;
            }
            return false;
        }

        static void RemoveCollinear(V3* p, ref Buf<int> ring, float eps)
        {
            for (int pass = 0; pass < 4 && ring.Length > 3; pass++)
            {
                bool removed = false;
                for (int i = 0; i < ring.Length && ring.Length > 3; i++)
                {
                    var a = p[ring.Ptr[(i + ring.Length - 1) % ring.Length]];
                    var b = p[ring.Ptr[i]];
                    var c = p[ring.Ptr[(i + 1) % ring.Length]];
                    var ac = c - a;
                    float l2 = M.LengthSq(ac);
                    if (l2 <= 1e-30f) continue;
                    if (M.LengthSq(M.Cross(b - a, ac)) / l2 > eps * eps) continue;
                    for (int k = i; k < ring.Length - 1; k++) ring.Ptr[k] = ring.Ptr[k + 1];
                    ring.Length--;
                    removed = true;
                    i--;
                }
                if (!removed) break;
            }
        }

        static MassProperties HullMass(V3* v, int count, int* faceIndices, HullFace* faces, int faceCount, Aabb bounds)
        {
            var refPoint = default(V3);
            for (int i = 0; i < count; i++) refPoint += v[i];
            if (count > 0) refPoint /= count;
            var sums = default(MassSums);
            for (int f = 0; f < faceCount; f++)
            {
                int fi = faces[f].FirstIndex;
                int fc = faces[f].Count;
                var a = v[faceIndices[fi]] - refPoint;
                for (int k = 1; k + 1 < fc; k++)
                    sums.Add(a, v[faceIndices[fi + k]] - refPoint, v[faceIndices[fi + k + 1]] - refPoint);
            }
            return FinishMass(ref sums, refPoint, v, count, bounds);
        }

        struct MassSums
        {
            public double Vol, Cx, Cy, Cz, Xx, Yy, Zz, Xy, Xz, Yz;

            public void Add(V3 a, V3 b, V3 c)
            {
                double ax = a.x, ay = a.y, az = a.z, bx = b.x, by = b.y, bz = b.z, qx = c.x, qy = c.y, qz = c.z;
                double det = ax * (by * qz - bz * qy) - ay * (bx * qz - bz * qx) + az * (bx * qy - by * qx);
                Vol += det / 6.0;
                double sx = ax + bx + qx, sy = ay + by + qy, sz = az + bz + qz;
                Cx += det * sx / 24.0;
                Cy += det * sy / 24.0;
                Cz += det * sz / 24.0;
                double k120 = det / 120.0;
                Xx += k120 * (ax * ax + bx * bx + qx * qx + sx * sx);
                Yy += k120 * (ay * ay + by * by + qy * qy + sy * sy);
                Zz += k120 * (az * az + bz * bz + qz * qz + sz * sz);
                Xy += k120 * (ax * ay + bx * by + qx * qy + sx * sy);
                Xz += k120 * (ax * az + bx * bz + qx * qz + sx * sz);
                Yz += k120 * (ay * az + by * bz + qy * qz + sy * sz);
            }

            public void Negate()
            {
                Vol = -Vol;
                Cx = -Cx;
                Cy = -Cy;
                Cz = -Cz;
                Xx = -Xx;
                Yy = -Yy;
                Zz = -Zz;
                Xy = -Xy;
                Xz = -Xz;
                Yz = -Yz;
            }
        }

        static MassProperties FinishMass(ref MassSums m, V3 refPoint, V3* v, int count, Aabb bounds)
        {
            double vol = m.Vol;
            if (!(vol > 1e-12))
            {
                var e = bounds.IsValid ? bounds.Extents : default;
                float x2 = e.x * e.x, y2 = e.y * e.y, z2 = e.z * e.z;
                return new MassProperties
                {
                    InertiaFrame = new Pose(Q.Identity, count > 0 ? refPoint : default),
                    InertiaTensor = new V3((y2 + z2) / 12f, (x2 + z2) / 12f, (x2 + y2) / 12f),
                    Volume = 0f,
                    AngularExpansion = M.Length(e) * 0.5f
                };
            }
            double ox = m.Cx / vol, oy = m.Cy / vol, oz = m.Cz / vol;
            double xx = m.Xx - vol * ox * ox;
            double yy = m.Yy - vol * oy * oy;
            double zz = m.Zz - vol * oz * oz;
            double xy = m.Xy - vol * ox * oy;
            double xz = m.Xz - vol * ox * oz;
            double yz = m.Yz - vol * oy * oz;
            double tr = xx + yy + zz;
            var a3 = stackalloc double[9];
            a3[0] = (tr - xx) / vol;
            a3[4] = (tr - yy) / vol;
            a3[8] = (tr - zz) / vol;
            a3[1] = a3[3] = -xy / vol;
            a3[2] = a3[6] = -xz / vol;
            a3[5] = a3[7] = -yz / vol;
            var ev = stackalloc double[9];
            Jacobi(a3, ev);
            var c0 = new V3((float)ev[0], (float)ev[3], (float)ev[6]);
            var c1 = new V3((float)ev[1], (float)ev[4], (float)ev[7]);
            var c2 = M.Cross(c0, c1);
            var com = refPoint + new V3((float)ox, (float)oy, (float)oz);
            float reach = 0f;
            for (int i = 0; i < count; i++) reach = M.Max(reach, M.Distance(v[i], com));
            return new MassProperties
            {
                InertiaFrame = new Pose(M.FromBasis(c0, c1, c2), com),
                InertiaTensor = new V3((float)a3[0], (float)a3[4], (float)a3[8]),
                Volume = (float)vol,
                AngularExpansion = reach
            };
        }

        static void Jacobi(double* a, double* v)
        {
            for (int i = 0; i < 9; i++) v[i] = 0;
            v[0] = v[4] = v[8] = 1;
            for (int sweep = 0; sweep < 12; sweep++)
            {
                double off = a[1] * a[1] + a[2] * a[2] + a[5] * a[5];
                double diag = a[0] * a[0] + a[4] * a[4] + a[8] * a[8];
                if (off <= 1e-30 * diag) break;
                for (int pair = 0; pair < 3; pair++)
                {
                    int pi = pair == 2 ? 1 : 0;
                    int qi = pair == 0 ? 1 : 2;
                    double apq = a[pi * 3 + qi];
                    double app = a[pi * 4], aqq = a[qi * 4];
                    if (Math.Abs(apq) <= 1e-15 * (Math.Abs(app) + Math.Abs(aqq))) continue;
                    double theta = (aqq - app) / (2 * apq);
                    double t = (theta >= 0 ? 1.0 : -1.0) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    double c = 1 / Math.Sqrt(t * t + 1);
                    double s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[k * 3 + pi], akq = a[k * 3 + qi];
                        a[k * 3 + pi] = c * akp - s * akq;
                        a[k * 3 + qi] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[pi * 3 + k], aqk = a[qi * 3 + k];
                        a[pi * 3 + k] = c * apk - s * aqk;
                        a[qi * 3 + k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k * 3 + pi], vkq = v[k * 3 + qi];
                        v[k * 3 + pi] = c * vkp - s * vkq;
                        v[k * 3 + qi] = s * vkp + c * vkq;
                    }
                }
            }
        }
    }
}
