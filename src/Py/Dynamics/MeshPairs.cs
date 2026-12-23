using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe partial class Contacts
    {
        public const int MeshPairLimit = 4096;
        public const int MeshPairBatch = 256;
        const float MeshBackFace = 0.1f;
        const float MeshOppose = 0.2f;
        const float MeshClusterCos = 0.98f;
        const float MeshDuplicateSq = 1e-6f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool TriangleSoup(ShapeType t) => t == ShapeType.Mesh || t == ShapeType.Heightfield;

        [SkipLocalsInit]
        public static void MeshPair(in ShapeStore store, int shapeA, in Pose poseA, int shapeB, in Pose poseB, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            ref var sa = ref store.Shapes.Ptr[shapeA];
            ref var sb = ref store.Shapes.Ptr[shapeB];
            if (!TriangleSoup(sa.Type) || !TriangleSoup(sb.Type)) return;
            if (sa.Type == ShapeType.Heightfield && sb.Type == ShapeType.Heightfield) return;
            bool swap = sa.Type != ShapeType.Mesh || (sb.Type == ShapeType.Mesh && sb.Count2 < sa.Count2);
            if (!swap)
            {
                MeshWalk(store, sa, poseA, sb, poseB, margin, ref output, ref scratch);
                return;
            }
            int start = output.Length;
            MeshWalk(store, sb, poseB, sa, poseA, margin, ref output, ref scratch);
            for (int i = start; i < output.Length; i++) Flip(ref output.Ptr[i]);
        }

        [SkipLocalsInit]
        static void MeshWalk(in ShapeStore store, in Shape w, in Pose poseW, in Shape t, in Pose poseT, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            if (w.Count == 0 || w.Count2 == 0) return;
            var rel = poseT.Inverse() * poseW;
            float pad = margin + w.Radius;
            var cull = Aabb.Transform(rel.Inverse(), t.LocalBounds.Expanded(pad));
            int start = output.Length;
            int scratchStart = scratch.Length;
            var nodes = store.Nodes.Ptr + w.Data;
            var items = store.NodeItems.Ptr;
            var tris = store.Triangles.Ptr + w.Data2;
            var verts = store.Vertices.Ptr;
            int* st = stackalloc int[Wide.StackSize];
            var leaf = stackalloc V3[24];
            var normals = stackalloc V3[8];
            var boxes = stackalloc Aabb[8];
            var keys = stackalloc int[8];
            fixed (Buf<Manifold>* found = &output)
            fixed (Buf<V3>* corners = &scratch)
            {
                var v = new TrianglePairs
                {
                    Out = found,
                    Scratch = corners,
                    Leaf = leaf,
                    Normals = normals,
                    Boxes = boxes,
                    Keys = keys,
                    TrianglesW = store.MaterialTriangles == 0 ? null : tris,
                    MaterialsT = store.HasSurfaceMaterials ? ShapeStore.Surface(t, store.Triangles.Ptr, store.CellMaterials.Ptr, store.ChildMaterials) : default,
                    Margin = margin,
                    RadiusW = w.Radius,
                    RadiusT = t.Radius,
                    Start = start,
                    Raw = start,
                    ScratchStart = scratchStart,
                    Left = MeshPairLimit
                };
                int sp = 0;
                st[sp++] = 0;
                while (sp > 0 && v.Left > 0)
                {
                    int code = st[--sp];
                    if (code < 0)
                    {
                        int packed = ~code;
                        int first = packed >> 3, end = first + (packed & 7);
                        int n = 0;
                        var box = Aabb.Empty;
                        for (int i = first; i < end; i++)
                        {
                            int item = items[i];
                            ref var tr = ref tris[item];
                            var a = rel.Apply(verts[tr.I0]);
                            var b = rel.Apply(verts[tr.I1]);
                            var c = rel.Apply(verts[tr.I2]);
                            var tb = new Aabb(M.Min(M.Min(a, b), c), M.Max(M.Max(a, b), c)).Expanded(pad);
                            if (!tb.Overlaps(t.LocalBounds)) continue;
                            var tn = M.NormalizeSafe(M.Cross(b - a, c - a), default);
                            if (M.LengthSq(tn) == 0f) continue;
                            leaf[n * 3] = a;
                            leaf[n * 3 + 1] = b;
                            leaf[n * 3 + 2] = c;
                            normals[n] = tn;
                            boxes[n] = tb;
                            keys[n] = item;
                            box = Aabb.Union(box, tb);
                            n++;
                        }
                        if (n == 0) continue;
                        v.Count = n;
                        ShapeTraverse.Overlap(store, t, box, ref v);
                        continue;
                    }
                    var node = nodes + code;
                    int mask = Wide.OverlapMask(node, cull);
                    for (int k = 3; k >= 0; k--)
                        if ((mask & (1 << k)) != 0) st[sp++] = Wide.Code(node, k);
                }
                if (output.Length > v.Raw) v.Flush();
            }
            scratch.Length = scratchStart;
            for (int i = start; i < output.Length; i++)
            {
                var m = output.Ptr + i;
                m->Normal = poseT.Rotate(m->Normal);
                var pts = &m->P0;
                for (int k = 0; k < m->Count; k++) pts[k].Position = poseT.Apply(pts[k].Position);
            }
        }

        struct TrianglePairs : ILeafVisitor
        {
            public Buf<Manifold>* Out;
            public Buf<V3>* Scratch;
            public V3* Leaf;
            public V3* Normals;
            public Aabb* Boxes;
            public int* Keys;
            public Tri* TrianglesW;
            public SurfaceMaterialLookup MaterialsT;
            public int Count;
            public float Margin;
            public float RadiusW;
            public float RadiusT;
            public int Start;
            public int Raw;
            public int ScratchStart;
            public int Left;

            public void Flush()
            {
                MeshWeld(Out->Ptr + Raw, Out->Length - Raw, Scratch->Ptr + ScratchStart, RadiusT, Margin);
                Scratch->Length = ScratchStart;
                Cluster(ref *Out, Start, Raw, TrianglesW, MaterialsT, ref *Scratch);
                Scratch->Length = ScratchStart;
                Raw = Out->Length;
            }

            [SkipLocalsInit]
            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                var tb = new Aabb(M.Min(M.Min(leaf.P0, leaf.P1), leaf.P2), M.Max(M.Max(leaf.P0, leaf.P1), leaf.P2)).Expanded(leaf.Radius);
                var nt = M.NormalizeSafe(M.Cross(leaf.P1 - leaf.P0, leaf.P2 - leaf.P0), default);
                if (M.LengthSq(nt) == 0f) return true;
                for (int k = 0; k < Count; k++)
                {
                    if (!Boxes[k].Overlaps(tb)) continue;
                    if (!TrianglePair(Leaf + k * 3, Normals[k], RadiusW, leaf, nt, Margin, out var m)) continue;
                    m.KeyA = Keys[k];
                    m.KeyB = subKey;
                    Out->Add(m);
                    Scratch->Add(leaf.P0);
                    Scratch->Add(leaf.P1);
                    Scratch->Add(leaf.P2);
                    if (--Left == 0) return false;
                    if (Out->Length - Raw >= MeshPairBatch) Flush();
                }
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction) => true;
        }

        [SkipLocalsInit]
        static bool TrianglePair(V3* w, in V3 nw, float rw, in Convex t, in V3 nt, float margin, out Manifold m)
        {
            m = default;
            if (M.Dot(nw, nt) > -MeshOppose) return false;
            float rr = rw + t.Radius;
            float sepT = M.Min(M.Min(M.Dot(w[0] - t.P0, nt), M.Dot(w[1] - t.P0, nt)), M.Dot(w[2] - t.P0, nt)) - rr;
            if (sepT > margin) return false;
            float sepW = M.Min(M.Min(M.Dot(t.P0 - w[0], nw), M.Dot(t.P1 - w[0], nw)), M.Dot(t.P2 - w[0], nw)) - rr;
            if (sepW > margin) return false;
            bool refT = sepT >= sepW;
            if (refT ? Outside(t.P0, t.P1, t.P2, nt, w[0], w[1], w[2]) : Outside(w[0], w[1], w[2], nw, t.P0, t.P1, t.P2)) return false;
            if (refT)
            {
                m.Normal = nt;
                ClipTriangle(t.P0, t.P1, t.P2, nt, w[0], w[1], w[2], rw, t.Radius, margin, false, ref m);
            }
            else
            {
                m.Normal = -nw;
                ClipTriangle(w[0], w[1], w[2], nw, t.P0, t.P1, t.P2, rw, t.Radius, margin, true, ref m);
            }
            if (m.Count == 0) return false;
            return !(M.Dot(m.Normal, nw) > MeshBackFace || M.Dot(m.Normal, nt) < -MeshBackFace);
        }

        [SkipLocalsInit]
        static void ClipTriangle(V3 r0, V3 r1, V3 r2, V3 n, V3 i0, V3 i1, V3 i2, float ra, float rb, float margin, bool refIsA, ref Manifold m)
        {
            var cur = stackalloc V3[9];
            var nxt = stackalloc V3[9];
            var ct = stackalloc int[9];
            var nt = stackalloc int[9];
            cur[0] = i0;
            cur[1] = i1;
            cur[2] = i2;
            ct[0] = 0;
            ct[1] = 1;
            ct[2] = 2;
            int count = 3;
            for (int e = 0; e < 3; e++)
            {
                var a = e == 0 ? r0 : e == 1 ? r1 : r2;
                var b = e == 0 ? r1 : e == 1 ? r2 : r0;
                var side = M.Cross(b - a, n);
                float off = M.Dot(side, a);
                int made = 0;
                for (int i = 0; i < count; i++)
                {
                    var p = cur[i];
                    var q = cur[i + 1 == count ? 0 : i + 1];
                    float dp = M.Dot(side, p) - off, dq = M.Dot(side, q) - off;
                    if (dp <= 0f)
                    {
                        nxt[made] = p;
                        nt[made++] = ct[i];
                    }
                    if ((dp <= 0f) != (dq <= 0f))
                    {
                        nxt[made] = p + (q - p) * (dp / (dp - dq));
                        nt[made++] = 64 + e * 2 + (dp <= 0f ? 0 : 1);
                    }
                }
                count = made;
                if (count == 0) return;
                var tv = cur;
                cur = nxt;
                nxt = tv;
                var tt = ct;
                ct = nt;
                nt = tt;
            }
            var pos = stackalloc V3[9];
            var dist = stackalloc float[9];
            var tag = stackalloc int[9];
            float refOff = M.Dot(n, r0);
            var dir = refIsA ? -n : n;
            int baseId = refIsA ? 1 << 28 : 0;
            int kept = 0;
            for (int i = 0; i < count; i++)
            {
                var p = cur[i];
                float sd = M.Dot(n, p) - refOff;
                float d = sd - ra - rb;
                if (d > margin) continue;
                pos[kept] = refIsA ? p + dir * rb : p - n * sd + n * rb;
                dist[kept] = d;
                tag[kept] = baseId | (ct[i] & 1023);
                kept++;
            }
            Reduce(pos, dist, tag, kept, dir, ref m);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Outside(V3 a, V3 b, V3 c, V3 n, V3 p, V3 q, V3 r) => OutsideEdge(a, b, n, p, q, r) || OutsideEdge(b, c, n, p, q, r) || OutsideEdge(c, a, n, p, q, r);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool OutsideEdge(V3 a, V3 b, V3 n, V3 p, V3 q, V3 r)
        {
            var side = M.Cross(b - a, n);
            return M.Min(M.Min(M.Dot(side, p - a), M.Dot(side, q - a)), M.Dot(side, r - a)) > 0f;
        }

        static void MeshWeld(Manifold* ms, int count, V3* tris, float triRadius, float margin)
        {
            for (int i = 0; i < count; i++)
            {
                ref var m = ref ms[i];
                var a = tris[i * 3];
                var b = tris[i * 3 + 1];
                var c = tris[i * 3 + 2];
                var tn = M.NormalizeSafe(M.Cross(b - a, c - a), default);
                if (M.LengthSq(tn) == 0f) continue;
                if (M.Dot(tn, m.Normal) >= WeldCos) continue;
                int deepest = 0;
                for (int k = 1; k < m.Count; k++)
                    if (Get(m, k).Distance < Get(m, deepest).Distance) deepest = k;
                var p = Get(m, deepest).Position;
                Barycentric(p - tn * M.Dot(p - a, tn), a, b, c, out float u, out float v, out float w);
                bool eu = u < EdgeEpsilon, ev = v < EdgeEpsilon, ew = w < EdgeEpsilon;
                int zeros = (eu ? 1 : 0) + (ev ? 1 : 0) + (ew ? 1 : 0);
                bool internalFeature;
                if (zeros == 0) internalFeature = true;
                else if (zeros == 1) internalFeature = SharedByOther(ms, tris, count, i, eu ? b : a, ew ? b : c, true);
                else
                {
                    var vtx = !eu ? a : !ev ? b : c;
                    internalFeature = SharedByOther(ms, tris, count, i, vtx, vtx, false);
                }
                if (!internalFeature) continue;
                var n = m.Normal;
                int kept = 0;
                var snapped = m;
                for (int k = 0; k < m.Count; k++)
                {
                    var cp = Get(m, k);
                    var onA = cp.Position + n * cp.Distance;
                    float d = M.Dot(onA - a, tn) - triRadius;
                    if (d > margin) continue;
                    Set(ref snapped, kept++, new ContactPoint { Position = onA - tn * d, Distance = d, Feature = cp.Feature });
                }
                snapped.Count = kept;
                snapped.Normal = tn;
                m = snapped;
            }
        }

        static bool SharedByOther(Manifold* ms, V3* tris, int count, int self, V3 e0, V3 e1, bool edge)
        {
            int key = ms[self].KeyB;
            for (int j = 0; j < count; j++)
            {
                if (ms[j].KeyB == key) continue;
                int hits = 0;
                for (int k = 0; k < 3; k++)
                {
                    var q = tris[j * 3 + k];
                    if (q.Equals(e0) || q.Equals(e1)) hits++;
                }
                if (hits >= (edge ? 2 : 1)) return true;
            }
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int MeshFeature(int keyA, int keyB, int feature) => (int)(((uint)feature * 0x9E3779B1u ^ (uint)keyA * 0x85EBCA77u ^ (uint)keyB * 0xC2B2AE3Du) & 0x3fffffffu);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong PairKey(in Manifold m) => ((ulong)(uint)m.KeyA << 32) | (uint)m.KeyB;

        [SkipLocalsInit]
        static void Cluster(ref Buf<Manifold> output, int start, int raw, Tri* trianglesA, in SurfaceMaterialLookup materialsB, ref Buf<V3> scratch)
        {
            int count = output.Length - start;
            var order = stackalloc int[count];
            int live = 0, points = 0;
            for (int i = 0; i < count; i++)
            {
                int c = output.Ptr[start + i].Count;
                if (c <= 0) continue;
                order[live++] = i;
                points += c;
            }
            if (live == 0)
            {
                output.Length = start;
                return;
            }
            SortByKeys(output.Ptr + start, order, live);
            int region = scratch.Length;
            scratch.Resize(region + points + (points * 2 + 2) / 3 + 1);
            var pos = scratch.Ptr + region;
            var dist = (float*)(pos + points);
            var tag = (int*)(dist + points);
            var used = stackalloc bool[live];
            for (int i = 0; i < live; i++) used[i] = false;
            int outFirst = output.Length;
            for (int i = 0; i < live; i++)
            {
                if (used[i]) continue;
                used[i] = true;
                var seed = output.Ptr[start + order[i]];
                var nc = seed.Normal;
                ushort materialA = trianglesA == null ? (ushort)0 : trianglesA[seed.KeyA].Material;
                ushort materialB = materialsB.Read(seed.KeyB);
                int pc = 0;
                for (int j = i; j < live; j++)
                {
                    if (j > i)
                    {
                        if (used[j]) continue;
                        ref var candidate = ref output.Ptr[start + order[j]];
                        if (M.Dot(candidate.Normal, nc) < MeshClusterCos || (trianglesA != null && trianglesA[candidate.KeyA].Material != materialA) ||
                            (materialsB.Count != 0 && materialsB.Read(candidate.KeyB) != materialB)) continue;
                        used[j] = true;
                    }
                    var src = output.Ptr + start + order[j];
                    float proj = j == i ? 1f : M.Dot(src->Normal, nc);
                    var sp = &src->P0;
                    for (int k = 0; k < src->Count; k++)
                    {
                        var p = sp[k].Position;
                        pos[pc] = p;
                        dist[pc] = sp[k].Distance * proj;
                        tag[pc] = start + order[j] < raw ? sp[k].Feature : MeshFeature(src->KeyA, src->KeyB, sp[k].Feature);
                        pc++;
                    }
                }
                var r = default(Manifold);
                r.KeyA = seed.KeyA;
                r.KeyB = seed.KeyB;
                r.Normal = nc;
                Reduce(pos, dist, tag, pc, nc, ref r);
                Dedup(&r);
                output.Add(r);
            }
            int made = output.Length - outFirst;
            Buffer.MemoryCopy(output.Ptr + outFirst, output.Ptr + start, (long)made * sizeof(Manifold), (long)made * sizeof(Manifold));
            output.Length = start + made;
        }

        static void Dedup(Manifold* m)
        {
            var pts = &m->P0;
            int kept = 0;
            for (int i = 0; i < m->Count; i++)
            {
                bool dup = false;
                for (int j = 0; j < kept; j++)
                {
                    if (M.DistanceSq(pts[j].Position, pts[i].Position) < MeshDuplicateSq)
                    {
                        dup = true;
                        if (pts[i].Distance < pts[j].Distance) pts[j] = pts[i];
                        break;
                    }
                }
                if (!dup) pts[kept++] = pts[i];
            }
            m->Count = kept;
        }

        static void SortByKeys(Manifold* ms, int* order, int count)
        {
            for (int gap = count >> 1; gap > 0; gap >>= 1)
            {
                for (int i = gap; i < count; i++)
                {
                    int x = order[i];
                    ulong kx = PairKey(ms[x]);
                    int j = i;
                    while (j >= gap && PairKey(ms[order[j - gap]]) > kx)
                    {
                        order[j] = order[j - gap];
                        j -= gap;
                    }
                    order[j] = x;
                }
            }
        }

        static void MeshChildA(in ShapeStore store, int childShape, in Pose childPose, int subKey, int shapeB, in Pose poseB, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            int start = output.Length;
            Collide(store, childShape, childPose, shapeB, poseB, margin, ref output, ref scratch);
            for (int i = start; i < output.Length; i++)
            {
                var m = output.Ptr + i;
                FoldKey(m, m->KeyA);
                m->KeyA = subKey;
            }
        }

        static void MeshChildB(in ShapeStore store, int queryShape, in Pose queryPose, int keyA, int childShape, in Pose childPose, int subKey, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            int start = output.Length;
            ConvexVsShape(store, queryShape, queryPose, keyA, childShape, childPose, margin, ref output, ref scratch);
            for (int i = start; i < output.Length; i++)
            {
                var m = output.Ptr + i;
                FoldKey(m, m->KeyB);
                m->KeyB = subKey;
            }
        }

        static void FoldKey(Manifold* m, int key)
        {
            var pts = &m->P0;
            for (int k = 0; k < m->Count; k++) pts[k].Feature = MeshFeature(key, 0x5bd1e995, pts[k].Feature);
        }
    }
}
