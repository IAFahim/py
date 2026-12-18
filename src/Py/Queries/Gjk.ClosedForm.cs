using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe partial class Gjk
    {
        const float TouchEpsilon = 1e-6f;

        public static bool ClosedForm(in Convex a, in Convex b, out ConvexDistance result)
        {
            if (a.Type <= b.Type) return ClosedFormOrdered(a, b, out result);
            if (!ClosedFormOrdered(b, a, out result)) return false;
            float ax = result.PointA.x, ay = result.PointA.y, az = result.PointA.z;
            result.PointA.x = result.PointB.x;
            result.PointA.y = result.PointB.y;
            result.PointA.z = result.PointB.z;
            result.PointB.x = ax;
            result.PointB.y = ay;
            result.PointB.z = az;
            result.Normal.x = -result.Normal.x;
            result.Normal.y = -result.Normal.y;
            result.Normal.z = -result.Normal.z;
            result.Axis.x = -result.Axis.x;
            result.Axis.y = -result.Axis.y;
            result.Axis.z = -result.Axis.z;
            result.Iterations = 0;
            return true;
        }

        public static bool HasClosedForm(ShapeType a, ShapeType b)
        {
            if (a > b) (a, b) = (b, a);
            if (a == ShapeType.Sphere) return b == ShapeType.Sphere || b == ShapeType.Capsule || b == ShapeType.Box || b == ShapeType.Triangle;
            if (a == ShapeType.Capsule) return b == ShapeType.Capsule || b == ShapeType.Box || b == ShapeType.Triangle;
            return false;
        }

        static bool ClosedFormOrdered(in Convex a, in Convex b, out ConvexDistance result)
        {
            switch (a.Type)
            {
                case ShapeType.Sphere:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere:
                            result = SphereSphere(a.P0, a.Radius, b.P0, b.Radius);
                            return true;
                        case ShapeType.Capsule:
                            result = SphereCapsule(a.P0, a.Radius, b.P0, b.P1, b.Radius);
                            return true;
                        case ShapeType.Box:
                            result = SphereBox(a.P0, a.Radius, b);
                            return true;
                        case ShapeType.Triangle:
                            return SphereTriangle(a.P0, a.Radius, b.P0, b.P1, b.P2, b.Radius, out result);
                    }
                    break;
                case ShapeType.Capsule:
                    switch (b.Type)
                    {
                        case ShapeType.Capsule:
                            result = CapsuleCapsule(a.P0, a.P1, a.Radius, b.P0, b.P1, b.Radius);
                            return true;
                        case ShapeType.Box:
                            result = CapsuleBox(a.P0, a.P1, a.Radius, b);
                            return true;
                        case ShapeType.Triangle:
                            return CapsuleTriangle(a.P0, a.P1, a.Radius, b.P0, b.P1, b.P2, b.Radius, out result);
                    }
                    break;
            }
            result = default;
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ConvexDistance Finish(V3 coreA, V3 coreB, V3 normal, float coreDistance, float ra, float rb)
        {
            ConvexDistance r;
            r.Distance = coreDistance - ra - rb;
            r.Normal = normal;
            r.PointA = coreA - normal * ra;
            r.PointB = coreB + normal * rb;
            r.Lower = r.Distance;
            r.Axis = normal;
            r.Iterations = 0;
            return r;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ConvexDistance SphereSphere(V3 ca, float ra, V3 cb, float rb)
        {
            var d = ca - cb;
            float l2 = M.LengthSq(d);
            if (l2 > 1e-18f)
            {
                float l = MathF.Sqrt(l2);
                return Finish(ca, cb, d * (1f / l), l, ra, rb);
            }
            return Finish(ca, cb, V3.Up, 0f, ra, rb);
        }

        public static ConvexDistance SphereCapsule(V3 c, float rs, V3 p0, V3 p1, float rc)
        {
            var q = ClosestOnSegment(c, p0, p1);
            var d = c - q;
            float l2 = M.LengthSq(d);
            if (l2 > TouchEpsilon * TouchEpsilon)
            {
                float l = MathF.Sqrt(l2);
                return Finish(c, q, d * (1f / l), l, rs, rc);
            }
            var axis = p1 - p0;
            V3 n;
            if (M.LengthSq(axis) > 1e-18f)
            {
                M.OrthonormalBasis(M.Normalize(axis), out n, out _);
            }
            else n = V3.Up;
            return Finish(c, q, n, 0f, rs, rc);
        }

        public static ConvexDistance CapsuleCapsule(V3 a0, V3 a1, float ra, V3 b0, V3 b1, float rb)
        {
            SegmentSegment(a0, a1, b0, b1, out _, out _, out var ca, out var cb);
            var d = ca - cb;
            float l2 = M.LengthSq(d);
            if (l2 > TouchEpsilon * TouchEpsilon)
            {
                float l = MathF.Sqrt(l2);
                return Finish(ca, cb, d * (1f / l), l, ra, rb);
            }
            var da = a1 - a0;
            var db = b1 - b0;
            var centers = (a0 + a1) * 0.5f - (b0 + b1) * 0.5f;
            var n = M.Cross(da, db);
            float nl2 = M.LengthSq(n);
            if (nl2 <= 1e-12f * M.LengthSq(da) * M.LengthSq(db) || nl2 <= 1e-30f)
            {
                var axis = M.LengthSq(da) > 1e-18f ? da : db;
                if (M.LengthSq(axis) > 1e-18f)
                {
                    var an = M.Normalize(axis);
                    var perp = centers - an * M.Dot(centers, an);
                    if (M.LengthSq(perp) > 1e-18f) n = M.Normalize(perp);
                    else M.OrthonormalBasis(an, out n, out _);
                }
                else n = M.NormalizeSafe(centers, V3.Up);
            }
            else n = n * (1f / MathF.Sqrt(nl2));
            if (M.Dot(n, centers) < 0f) n = -n;
            return Finish(ca, cb, n, M.Dot(d, n), ra, rb);
        }

        public static bool SphereTriangle(V3 c, float rs, V3 a, V3 b, V3 t2, float rt, out ConvexDistance result)
        {
            var fn = M.Cross(b - a, t2 - a);
            float fl2 = M.LengthSq(fn);
            if (fl2 <= 1e-24f)
            {
                result = default;
                return false;
            }
            var q = ClosestOnTriangle(c, a, b, t2);
            var d = c - q;
            float l2 = M.LengthSq(d);
            if (l2 > TouchEpsilon * TouchEpsilon)
            {
                float l = MathF.Sqrt(l2);
                result = Finish(c, q, d * (1f / l), l, rs, rt);
                return true;
            }
            fn = fn * (1f / MathF.Sqrt(fl2));
            if (M.Dot(fn, c - a) < 0f) fn = -fn;
            result = Finish(c, q, fn, M.Dot(d, fn), rs, rt);
            return true;
        }

        public static bool CapsuleTriangle(in V3 p0, in V3 p1, float rc, in V3 a, in V3 b, in V3 c, float rt, out ConvexDistance result)
        {
            var fn = M.Cross(b - a, c - a);
            float fl2 = M.LengthSq(fn);
            if (fl2 <= 1e-24f)
            {
                result = default;
                return false;
            }
            fn = fn * (1f / MathF.Sqrt(fl2));
            bool crosses = SegmentTriangleClosest(p0, p1, a, b, c, fn, out var sp, out var tp);
            var d = sp - tp;
            float l2 = M.LengthSq(d);
            if (!crosses && l2 > TouchEpsilon * TouchEpsilon)
            {
                float l = MathF.Sqrt(l2);
                result = Finish(sp, tp, d * (1f / l), l, rc, rt);
                return true;
            }
            var ds = p1 - p0;
            var bestAxis = fn;
            float best = TriangleDepth(p0, p1, a, b, c, fn);
            float neg = TriangleDepth(p0, p1, a, b, c, -fn);
            if (neg < best)
            {
                best = neg;
                bestAxis = -fn;
            }
            TriangleEdgeAxis(p0, p1, a, b, c, ds, b - a, ref best, ref bestAxis);
            TriangleEdgeAxis(p0, p1, a, b, c, ds, c - b, ref best, ref bestAxis);
            TriangleEdgeAxis(p0, p1, a, b, c, ds, a - c, ref best, ref bestAxis);
            var coreA = DeepestOnSegment(p0, p1, bestAxis, sp);
            result = Finish(coreA, coreA + bestAxis * best, bestAxis, -best, rc, rt);
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float TriangleDepth(V3 p0, V3 p1, V3 a, V3 b, V3 c, V3 axis)
        {
            float s = M.Min(M.Dot(p0, axis), M.Dot(p1, axis));
            float t = M.Max(M.Max(M.Dot(a, axis), M.Dot(b, axis)), M.Dot(c, axis));
            return t - s;
        }

        static void TriangleEdgeAxis(in V3 p0, in V3 p1, in V3 a, in V3 b, in V3 c, in V3 ds, in V3 edge, ref float best, ref V3 bestAxis)
        {
            var axis = M.Cross(ds, edge);
            float l2 = M.LengthSq(axis);
            if (l2 <= 1e-12f * M.LengthSq(ds) * M.LengthSq(edge) || l2 <= 1e-30f) return;
            axis = axis * (1f / MathF.Sqrt(l2));
            float dp = TriangleDepth(p0, p1, a, b, c, axis);
            if (dp < best)
            {
                best = dp;
                bestAxis = axis;
            }
            float dn = TriangleDepth(p0, p1, a, b, c, -axis);
            if (dn < best)
            {
                best = dn;
                bestAxis = -axis;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 DeepestOnSegment(V3 p0, V3 p1, V3 axis, V3 tie)
        {
            float d0 = M.Dot(p0, axis), d1 = M.Dot(p1, axis);
            float tol = 1e-6f * (1f + M.Length(p1 - p0));
            if (d1 - d0 > tol) return p0;
            if (d0 - d1 > tol) return p1;
            return tie;
        }

        public static ConvexDistance SphereBox(in V3 c, float rs, in Convex box)
        {
            float core = SphereBoxLocal(box.InvRot * (c - box.P0), box.Half, out var ln, out var bp);
            return Finish(c, box.P0 + box.Rot * bp, box.Rot * ln, core, rs, box.Radius);
        }

        internal static float SphereBoxLocal(in V3 p, in V3 h, out V3 ln, out V3 bp)
        {
            var q = new V3(M.Clamp(p.x, -h.x, h.x), M.Clamp(p.y, -h.y, h.y), M.Clamp(p.z, -h.z, h.z));
            var d = p - q;
            float l2 = M.LengthSq(d);
            if (l2 > 1e-18f)
            {
                float l = MathF.Sqrt(l2);
                ln = d * (1f / l);
                bp = q;
                return l;
            }
            int axis = 0;
            float depth = h.x - MathF.Abs(p.x);
            float dy = h.y - MathF.Abs(p.y);
            if (dy < depth)
            {
                depth = dy;
                axis = 1;
            }
            float dz = h.z - MathF.Abs(p.z);
            if (dz < depth)
            {
                depth = dz;
                axis = 2;
            }
            float sign = p[axis] >= 0f ? 1f : -1f;
            ln = default;
            ln[axis] = sign;
            bp = p;
            bp[axis] = sign * h[axis];
            return -depth;
        }

        public static ConvexDistance CapsuleBox(in V3 w0, in V3 w1, float rc, in Convex box)
        {
            var p0 = box.InvRot * (w0 - box.P0);
            var p1 = box.InvRot * (w1 - box.P0);
            var h = box.Half;
            var ds = p1 - p0;
            bool inside = ClipSegmentBox(p0, ds, h, out float t0, out float t1);
            V3 sp = default, bp = default;
            float l2 = 0f;
            if (!inside)
            {
                l2 = SegmentBoxClosest(p0, p1, h, out sp, out bp);
                if (l2 > TouchEpsilon * TouchEpsilon)
                {
                    float l = MathF.Sqrt(l2);
                    var ln = (sp - bp) * (1f / l);
                    return Finish(box.P0 + box.Rot * sp, box.P0 + box.Rot * bp, box.Rot * ln, l, rc, box.Radius);
                }
            }
            else
            {
                sp = p0 + ds * ((t0 + t1) * 0.5f);
            }
            var bestAxis = V3.Right;
            float best = float.MaxValue;
            BoxAxis(p0, p1, h, V3.Right, ref best, ref bestAxis);
            BoxAxis(p0, p1, h, V3.Up, ref best, ref bestAxis);
            BoxAxis(p0, p1, h, V3.Forward, ref best, ref bestAxis);
            float dl2 = M.LengthSq(ds);
            BoxEdgeAxis(p0, p1, h, new V3(0f, -ds.z, ds.y), dl2, ref best, ref bestAxis);
            BoxEdgeAxis(p0, p1, h, new V3(ds.z, 0f, -ds.x), dl2, ref best, ref bestAxis);
            BoxEdgeAxis(p0, p1, h, new V3(-ds.y, ds.x, 0f), dl2, ref best, ref bestAxis);
            var coreA = DeepestOnSegment(p0, p1, bestAxis, sp);
            if (inside)
            {
                var c0 = p0 + ds * t0;
                var c1 = p0 + ds * t1;
                coreA = DeepestOnSegment(c0, c1, bestAxis, sp);
            }
            return Finish(box.P0 + box.Rot * coreA, box.P0 + box.Rot * (coreA + bestAxis * best), box.Rot * bestAxis, -best, rc, box.Radius);
        }

        internal static float CapsuleBoxLocal(in V3 p0, in V3 p1, in V3 h, out V3 sp, out V3 bp, out V3 ln)
        {
            var ds = p1 - p0;
            bool inside = ClipSegmentBox(p0, ds, h, out float t0, out float t1);
            if (!inside)
            {
                float l2 = SegmentBoxClosest(p0, p1, h, out sp, out bp);
                if (l2 > TouchEpsilon * TouchEpsilon)
                {
                    float l = MathF.Sqrt(l2);
                    ln = (sp - bp) * (1f / l);
                    return l;
                }
            }
            else
            {
                sp = p0 + ds * ((t0 + t1) * 0.5f);
            }
            return CapsuleBoxDeep(p0, p1, h, ds, inside, t0, t1, ref sp, out bp, out ln);
        }

        static float CapsuleBoxDeep(in V3 p0, in V3 p1, in V3 h, in V3 ds, bool inside, float t0, float t1, ref V3 sp, out V3 bp, out V3 ln)
        {
            var bestAxis = V3.Right;
            float best = float.MaxValue;
            BoxAxis(p0, p1, h, V3.Right, ref best, ref bestAxis);
            BoxAxis(p0, p1, h, V3.Up, ref best, ref bestAxis);
            BoxAxis(p0, p1, h, V3.Forward, ref best, ref bestAxis);
            float dl2 = M.LengthSq(ds);
            BoxEdgeAxis(p0, p1, h, new V3(0f, -ds.z, ds.y), dl2, ref best, ref bestAxis);
            BoxEdgeAxis(p0, p1, h, new V3(ds.z, 0f, -ds.x), dl2, ref best, ref bestAxis);
            BoxEdgeAxis(p0, p1, h, new V3(-ds.y, ds.x, 0f), dl2, ref best, ref bestAxis);
            var coreA = DeepestOnSegment(p0, p1, bestAxis, sp);
            if (inside)
            {
                var c0 = p0 + ds * t0;
                var c1 = p0 + ds * t1;
                coreA = DeepestOnSegment(c0, c1, bestAxis, sp);
            }
            sp = coreA;
            bp = coreA + bestAxis * best;
            ln = bestAxis;
            return -best;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void BoxAxis(V3 p0, V3 p1, V3 h, V3 axis, ref float best, ref V3 bestAxis)
        {
            float r = h.x * MathF.Abs(axis.x) + h.y * MathF.Abs(axis.y) + h.z * MathF.Abs(axis.z);
            float s0 = M.Dot(p0, axis), s1 = M.Dot(p1, axis);
            float dp = r - M.Min(s0, s1);
            if (dp < best)
            {
                best = dp;
                bestAxis = axis;
            }
            float dn = M.Max(s0, s1) + r;
            if (dn < best)
            {
                best = dn;
                bestAxis = -axis;
            }
        }

        static void BoxEdgeAxis(in V3 p0, in V3 p1, in V3 h, in V3 axis, float dl2, ref float best, ref V3 bestAxis)
        {
            float l2 = M.LengthSq(axis);
            if (l2 <= 1e-12f * dl2 || l2 <= 1e-30f) return;
            BoxAxis(p0, p1, h, axis * (1f / MathF.Sqrt(l2)), ref best, ref bestAxis);
        }

        static bool ClipSegmentBox(in V3 p, in V3 d, in V3 h, out float t0, out float t1)
        {
            t0 = 0f;
            t1 = 1f;
            for (int i = 0; i < 3; i++)
            {
                float o = p[i], di = d[i], hi = h[i];
                if (MathF.Abs(di) < 1e-20f)
                {
                    if (o < -hi || o > hi) return false;
                    continue;
                }
                float inv = 1f / di;
                float a = (-hi - o) * inv, b = (hi - o) * inv;
                if (a > b) (a, b) = (b, a);
                if (a > t0) t0 = a;
                if (b < t1) t1 = b;
                if (t0 > t1) return false;
            }
            return true;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        internal static float SegmentBoxClosest(in V3 a0, in V3 a1, in V3 he, out V3 sp, out V3 bp)
        {
            var p0 = new V3(a0.x, a0.y, a0.z);
            var p1 = new V3(a1.x, a1.y, a1.z);
            var h = new V3(he.x, he.y, he.z);
            var s0 = p0;
            var b0 = ClampBox(p0, h);
            float best = M.LengthSq(s0 - b0);
            var q1 = ClampBox(p1, h);
            float d1 = M.LengthSq(p1 - q1);
            if (d1 < best)
            {
                best = d1;
                s0 = p1;
                b0 = q1;
            }
            var lo = M.Min(p0, p1);
            var hi = M.Max(p0, p1);
            float scale = MathF.Abs(p0.x) + MathF.Abs(p0.y) + MathF.Abs(p0.z) + MathF.Abs(p1.x) + MathF.Abs(p1.y) + MathF.Abs(p1.z) + h.x + h.y + h.z;
            float reach = MathF.Sqrt(best) + 1e-5f * (scale + 1f);
            float reach2 = reach * reach;
            var below = M.Max(M.Max(lo + h, -h - hi), default);
            var above = M.Max(M.Max(lo - h, h - hi), default);
            var along = M.Max(M.Max(lo - h, -h - hi), default);
            below *= below;
            above *= above;
            along *= along;
            var near = M.Min(below, above);
            if (along.x + near.y + near.z <= reach2) BoxEdges(0, p0, p1, h, along.x, below.y, above.y, below.z, above.z, reach2, ref best, ref s0, ref b0);
            if (along.y + near.x + near.z <= reach2) BoxEdges(1, p0, p1, h, along.y, below.x, above.x, below.z, above.z, reach2, ref best, ref s0, ref b0);
            if (along.z + near.x + near.y <= reach2) BoxEdges(2, p0, p1, h, along.z, below.x, above.x, below.y, above.y, reach2, ref best, ref s0, ref b0);
            sp = s0;
            bp = b0;
            return best;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void BoxEdges(int axis, V3 p0, V3 p1, V3 h, float ga2, float um, float up, float vm, float vp, float reach2, ref float best, ref V3 sp, ref V3 bp)
        {
            for (int k = 0; k < 4; k++)
            {
                bool hu = (k & 1) != 0, hv = (k & 2) != 0;
                if (ga2 + (hu ? up : um) + (hv ? vp : vm) > reach2) continue;
                float eu, ev, ea = axis == 0 ? h.x : axis == 1 ? h.y : h.z;
                if (axis == 0) { eu = hu ? h.y : -h.y; ev = hv ? h.z : -h.z; }
                else if (axis == 1) { eu = hu ? h.x : -h.x; ev = hv ? h.z : -h.z; }
                else { eu = hu ? h.x : -h.x; ev = hv ? h.y : -h.y; }
                var e0 = axis == 0 ? new V3(-ea, eu, ev) : axis == 1 ? new V3(eu, -ea, ev) : new V3(eu, ev, -ea);
                var e1 = axis == 0 ? new V3(ea, eu, ev) : axis == 1 ? new V3(eu, ea, ev) : new V3(eu, ev, ea);
                SegmentSegment(p0, p1, e0, e1, out _, out _, out var c0, out var c1);
                float dd = M.LengthSq(c0 - c1);
                if (dd < best)
                {
                    best = dd;
                    sp = c0;
                    bp = c1;
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 ClampBox(V3 p, V3 h) => new V3(M.Clamp(p.x, -h.x, h.x), M.Clamp(p.y, -h.y, h.y), M.Clamp(p.z, -h.z, h.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 ClosestOnSegment(V3 p, V3 a, V3 b)
        {
            var ab = b - a;
            float l2 = M.LengthSq(ab);
            if (l2 <= 1e-30f) return a;
            float t = M.Clamp(M.Dot(p - a, ab) / l2, 0f, 1f);
            return a + ab * t;
        }

        public static float SegmentSegment(in V3 p1, in V3 q1, in V3 p2, in V3 q2, out float s, out float t, out V3 c1, out V3 c2)
        {
            var d1 = q1 - p1;
            var d2 = q2 - p2;
            var r = p1 - p2;
            float a = M.Dot(d1, d1), e = M.Dot(d2, d2), f = M.Dot(d2, r);
            const float eps = 1e-30f;
            if (a <= eps && e <= eps)
            {
                s = 0f;
                t = 0f;
            }
            else if (a <= eps)
            {
                s = 0f;
                t = M.Clamp(f / e, 0f, 1f);
            }
            else
            {
                float c = M.Dot(d1, r);
                if (e <= eps)
                {
                    t = 0f;
                    s = M.Clamp(-c / a, 0f, 1f);
                }
                else
                {
                    float b = M.Dot(d1, d2);
                    float den = a * e - b * b;
                    s = den > 1e-7f * a * e ? M.Clamp((b * f - c * e) / den, 0f, 1f) : 0f;
                    t = (b * s + f) / e;
                    if (t < 0f)
                    {
                        t = 0f;
                        s = M.Clamp(-c / a, 0f, 1f);
                    }
                    else if (t > 1f)
                    {
                        t = 1f;
                        s = M.Clamp((b - c) / a, 0f, 1f);
                    }
                }
            }
            c1 = p1 + d1 * s;
            c2 = p2 + d2 * t;
            return M.LengthSq(c1 - c2);
        }

        public static V3 ClosestOnTriangle(V3 p, V3 a, V3 b, V3 c)
        {
            var ab = b - a;
            var ac = c - a;
            var ap = p - a;
            float d1 = M.Dot(ab, ap), d2 = M.Dot(ac, ap);
            if (d1 <= 0f && d2 <= 0f) return a;
            var bp = p - b;
            float d3 = M.Dot(ab, bp), d4 = M.Dot(ac, bp);
            if (d3 >= 0f && d4 <= d3) return b;
            float vc = d1 * d4 - d3 * d2;
            if (vc <= 0f && d1 >= 0f && d3 <= 0f) return a + ab * (d1 / (d1 - d3));
            var cp = p - c;
            float d5 = M.Dot(ab, cp), d6 = M.Dot(ac, cp);
            if (d6 >= 0f && d5 <= d6) return c;
            float vb = d5 * d2 - d1 * d6;
            if (vb <= 0f && d2 >= 0f && d6 <= 0f) return a + ac * (d2 / (d2 - d6));
            float va = d3 * d6 - d5 * d4;
            if (va <= 0f && d4 - d3 >= 0f && d5 - d6 >= 0f) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
            float den = 1f / (va + vb + vc);
            return a + ab * (vb * den) + ac * (vc * den);
        }

        static bool SegmentTriangleClosest(in V3 s0, in V3 s1, in V3 ta, in V3 tb, in V3 tc, in V3 tn, out V3 sp, out V3 tp)
        {
            var p0 = new V3(s0.x, s0.y, s0.z);
            var p1 = new V3(s1.x, s1.y, s1.z);
            var a = new V3(ta.x, ta.y, ta.z);
            var b = new V3(tb.x, tb.y, tb.z);
            var c = new V3(tc.x, tc.y, tc.z);
            var n = new V3(tn.x, tn.y, tn.z);
            float h0 = M.Dot(n, p0 - a), h1 = M.Dot(n, p1 - a);
            if ((h0 <= 0f && h1 >= 0f) || (h0 >= 0f && h1 <= 0f))
            {
                float den = h0 - h1;
                float t = MathF.Abs(den) > 1e-30f ? h0 / den : 0.5f;
                var x = p0 + (p1 - p0) * t;
                if (InsideTriangle(x, a, b, c, n))
                {
                    sp = x;
                    tp = x;
                    return true;
                }
            }
            var bs = p0;
            var bt = ClosestOnTriangle(p0, a, b, c);
            float best = M.LengthSq(bs - bt);
            var q1 = ClosestOnTriangle(p1, a, b, c);
            float d1 = M.LengthSq(p1 - q1);
            if (d1 < best)
            {
                best = d1;
                bs = p1;
                bt = q1;
            }
            EdgeCandidate(p0, p1, a, b, ref best, ref bs, ref bt);
            EdgeCandidate(p0, p1, b, c, ref best, ref bs, ref bt);
            EdgeCandidate(p0, p1, c, a, ref best, ref bs, ref bt);
            sp = bs;
            tp = bt;
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void EdgeCandidate(V3 p0, V3 p1, V3 e0, V3 e1, ref float best, ref V3 sp, ref V3 tp)
        {
            float d = SegmentSegment(p0, p1, e0, e1, out _, out _, out var c0, out var c1);
            if (d < best)
            {
                best = d;
                sp = c0;
                tp = c1;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool InsideTriangle(V3 x, V3 a, V3 b, V3 c, V3 n)
        {
            return M.Dot(M.Cross(b - a, x - a), n) >= 0f && M.Dot(M.Cross(c - b, x - b), n) >= 0f && M.Dot(M.Cross(a - c, x - c), n) >= 0f;
        }
    }
}
