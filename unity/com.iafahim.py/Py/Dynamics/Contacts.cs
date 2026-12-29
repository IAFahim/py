using System;

namespace Py
{
    public static unsafe partial class Contacts
    {
        const float WeldCos = 0.999f;
        const float EdgeEpsilon = 1e-3f;

        public static void Collide(in ShapeStore store, int shapeA, in Pose poseA, int shapeB, in Pose poseB, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            ref var sa = ref store.Shapes.Ptr[shapeA];
            ref var sb = ref store.Shapes.Ptr[shapeB];
            if (sa.IsConvex && sb.IsConvex)
            {
                if (output.Length == output.Capacity) output.Reserve(output.Length + 1);
                if (ConvexPair(store, sa, poseA, sb, poseB, margin, out output.Ptr[output.Length])) output.Length++;
                return;
            }
            if (sa.Type == ShapeType.Compound)
            {
                var box = Aabb.Transform(poseA.Inverse() * poseB, sb.LocalBounds).Expanded(margin);
                fixed (Buf<Manifold>* found = &output)
                fixed (Buf<V3>* corners = &scratch)
                {
                    var v = new ChildCollector { Out = found, Scratch = corners, Store = store, PoseA = poseA, ShapeB = shapeB, PoseB = poseB, Margin = margin };
                    ShapeTraverse.Overlap(store, sa, box, ref v);
                }
                return;
            }
            if (sa.IsConvex)
            {
                ConvexVsShape(store, shapeA, poseA, 0, shapeB, poseB, margin, ref output, ref scratch);
                return;
            }
            if (sb.IsConvex || sb.Type == ShapeType.Compound)
            {
                int start = output.Length;
                Collide(store, shapeB, poseB, shapeA, poseA, margin, ref output, ref scratch);
                for (int i = start; i < output.Length; i++) Flip(ref output.Ptr[i]);
                return;
            }
            MeshPair(store, shapeA, poseA, shapeB, poseB, margin, ref output, ref scratch);
        }

        static void Flip(ref Manifold m)
        {
            var n = m.Normal;
            for (int k = 0; k < m.Count; k++)
            {
                var p = Get(m, k);
                p.Position = p.Position + n * p.Distance;
                Set(ref m, k, p);
            }
            m.Normal = -n;
            (m.KeyA, m.KeyB) = (m.KeyB, m.KeyA);
        }

        struct ChildCollector : ILeafVisitor
        {
            public Buf<Manifold>* Out;
            public Buf<V3>* Scratch;
            public ShapeStore Store;
            public Pose PoseA;
            public int ShapeB;
            public Pose PoseB;
            public float Margin;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction) => true;

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var cs = ref Store.Shapes.Ptr[childShape];
                if (!cs.IsConvex)
                {
                    if (TriangleSoup(cs.Type)) MeshChildA(Store, childShape, PoseA * childPose, subKey, ShapeB, PoseB, Margin, ref *Out, ref *Scratch);
                    return true;
                }
                var world = PoseA * childPose;
                int start = Out->Length;
                ref var sb = ref Store.Shapes.Ptr[ShapeB];
                if (sb.IsConvex)
                {
                    if (ConvexPair(Store, cs, world, sb, PoseB, Margin, out var m)) Out->Add(m);
                }
                else
                {
                    ConvexVsShape(Store, childShape, world, subKey, ShapeB, PoseB, Margin, ref *Out, ref *Scratch);
                }
                for (int i = start; i < Out->Length; i++) Out->Ptr[i].KeyA = subKey;
                return true;
            }
        }

        static void ConvexVsShape(in ShapeStore store, int queryShape, in Pose queryPose, int keyA, int targetShape, in Pose targetPose, float margin, ref Buf<Manifold> output, ref Buf<V3> scratch)
        {
            ref var qs = ref store.Shapes.Ptr[queryShape];
            ref var ts = ref store.Shapes.Ptr[targetShape];
            if (ts.Type != ShapeType.Mesh && ts.Type != ShapeType.Heightfield && ts.Type != ShapeType.Compound) return;
            var rel = targetPose.Inverse() * queryPose;
            var box = Aabb.Transform(rel, qs.LocalBounds).Expanded(margin);
            int start = output.Length;
            int scratchStart = scratch.Length;
            fixed (Buf<Manifold>* found = &output)
            fixed (Buf<V3>* corners = &scratch)
            {
                var v = new LeafCollector
                {
                    Out = found,
                    Scratch = corners,
                    Store = store,
                    Query = qs,
                    QueryShape = queryShape,
                    QueryPose = rel,
                    QueryConvex = Convex.FromShape(store, qs, rel),
                    Margin = margin,
                    KeyA = keyA,
                    TriRadius = ts.Radius
                };
                ShapeTraverse.Overlap(store, ts, box, ref v);
            }
            if (ts.Type != ShapeType.Compound) Weld(output.Ptr + start, output.Length - start, scratch.Ptr + scratchStart, ts.Radius, margin);
            int w = start;
            for (int i = start; i < output.Length; i++)
            {
                ref var m = ref output.Ptr[i];
                if (m.Count == 0) continue;
                m.Normal = targetPose.Rotate(m.Normal);
                for (int k = 0; k < m.Count; k++)
                {
                    var p = Get(m, k);
                    p.Position = targetPose.Apply(p.Position);
                    Set(ref m, k, p);
                }
                output.Ptr[w++] = m;
            }
            output.Length = w;
            scratch.Length = scratchStart;
        }

        struct LeafCollector : ILeafVisitor
        {
            public Buf<Manifold>* Out;
            public Buf<V3>* Scratch;
            public ShapeStore Store;
            public Shape Query;
            public int QueryShape;
            public Pose QueryPose;
            public Convex QueryConvex;
            public float Margin;
            public int KeyA;
            public float TriRadius;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                var tri = default(Shape);
                tri.Type = leaf.Type;
                tri.Radius = leaf.Radius;
                if (ConvexPair(Store, Query, QueryConvex, tri, leaf, Margin, out var m))
                {
                    m.KeyA = KeyA;
                    m.KeyB = subKey;
                    Out->Add(m);
                    Scratch->Add(leaf.P0);
                    Scratch->Add(leaf.P1);
                    Scratch->Add(leaf.P2);
                }
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var cs = ref Store.Shapes.Ptr[childShape];
                if (!cs.IsConvex)
                {
                    if (TriangleSoup(cs.Type)) MeshChildB(Store, QueryShape, QueryPose, KeyA, childShape, childPose, subKey, Margin, ref *Out, ref *Scratch);
                    return true;
                }
                var cc = Convex.FromShape(Store, cs, childPose);
                if (ConvexPair(Store, Query, QueryConvex, cs, cc, Margin, out var m))
                {
                    m.KeyA = KeyA;
                    m.KeyB = subKey;
                    Out->Add(m);
                }
                return true;
            }
        }

        static void Weld(Manifold* ms, int count, V3* tris, float triRadius, float margin)
        {
            for (int i = 0; i < count; i++)
            {
                ref var m = ref ms[i];
                var a = tris[i * 3];
                var b = tris[i * 3 + 1];
                var c = tris[i * 3 + 2];
                var tn = M.NormalizeSafe(M.Cross(b - a, c - a), default);
                if (M.LengthSq(tn) == 0f) continue;
                if (M.Dot(tn, m.Normal) < 0f) tn = -tn;
                if (M.Dot(tn, m.Normal) >= WeldCos) continue;
                int deepest = 0;
                for (int k = 1; k < m.Count; k++)
                    if (Get(m, k).Distance < Get(m, deepest).Distance) deepest = k;
                var p = Get(m, deepest).Position;
                Barycentric(p - tn * M.Dot(p - a, tn), a, b, c, out float u, out float v, out float w);
                bool internalFeature;
                bool eu = u < EdgeEpsilon, ev = v < EdgeEpsilon, ew = w < EdgeEpsilon;
                int zeros = (eu ? 1 : 0) + (ev ? 1 : 0) + (ew ? 1 : 0);
                if (zeros == 0) internalFeature = true;
                else if (zeros == 1)
                {
                    var e0 = eu ? b : a;
                    var e1 = ew ? b : c;
                    internalFeature = SharesEdge(tris, count, i, e0, e1);
                }
                else
                {
                    var vtx = !eu ? a : !ev ? b : c;
                    internalFeature = SharesVertex(tris, count, i, vtx);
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

        static bool SharesEdge(V3* tris, int count, int self, V3 e0, V3 e1)
        {
            for (int j = 0; j < count; j++)
            {
                if (j == self) continue;
                int hits = 0;
                for (int k = 0; k < 3; k++)
                {
                    var q = tris[j * 3 + k];
                    if (q.Equals(e0) || q.Equals(e1)) hits++;
                }
                if (hits >= 2) return true;
            }
            return false;
        }

        static bool SharesVertex(V3* tris, int count, int self, V3 vtx)
        {
            for (int j = 0; j < count; j++)
            {
                if (j == self) continue;
                for (int k = 0; k < 3; k++)
                    if (tris[j * 3 + k].Equals(vtx)) return true;
            }
            return false;
        }

        static void Barycentric(V3 p, V3 a, V3 b, V3 c, out float u, out float v, out float w)
        {
            var v0 = b - a;
            var v1 = c - a;
            var v2 = p - a;
            float d00 = M.Dot(v0, v0), d01 = M.Dot(v0, v1), d11 = M.Dot(v1, v1);
            float d20 = M.Dot(v2, v0), d21 = M.Dot(v2, v1);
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
