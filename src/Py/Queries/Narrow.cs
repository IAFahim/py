using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe class Narrow
    {
        const int MaxCastIterations = 40;
        const float CastTolerance = 1e-4f;

        public static bool CastConvex(in Convex moving, V3 translation, in Convex target, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            fraction = 0f;
            position = default;
            normal = default;
            float t = 0f;
            var m = moving;
            bool exact = Gjk.HasClosedForm(moving.Type, target.Type);
            for (int it = 0; it < MaxCastIterations; it++)
            {
                var d = Gjk.Distance(m, target);
                float safe = d.Distance;
                var axis = d.Normal;
                if (!exact && safe > CastTolerance)
                {
                    float sep = M.Dot(m.Support(-d.Normal), d.Normal) - M.Dot(target.Support(d.Normal), d.Normal) - m.Radius - target.Radius;
                    safe = sep;
                    if (d.Lower > safe)
                    {
                        safe = d.Lower;
                        axis = d.Axis;
                    }
                }
                if (safe <= CastTolerance)
                {
                    if (it == 0 && d.Distance < 0f && M.Dot(translation, d.Normal) > 0f && d.Distance > -CastTolerance) return false;
                    fraction = t;
                    position = d.PointB;
                    normal = d.Normal;
                    return true;
                }
                float closing = -M.Dot(translation, axis);
                if (closing <= 1e-12f) return false;
                float dt = (safe - CastTolerance * 0.5f) / closing;
                t += dt;
                if (t > maxFraction) return false;
                Shift(ref m, translation * dt);
            }
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Shift(ref Convex c, V3 d)
        {
            c.P0 += d;
            c.P1 += d;
            c.P2 += d;
            c.P3 += d;
        }

        public static bool RayConvex(V3 start, V3 delta, in Convex target, float maxFraction, out float fraction, out V3 normal)
        {
            switch (target.Type)
            {
                case ShapeType.Sphere:
                    return RaySphere(start, delta, target.P0, target.Radius, maxFraction, out fraction, out normal);
                case ShapeType.Triangle when target.Radius == 0f:
                    return RayTriangle(start, delta, target.P0, target.P1, target.P2, maxFraction, out fraction, out normal);
                case ShapeType.Box when target.Radius == 0f:
                    return RayBox(start, delta, target, maxFraction, out fraction, out normal);
                case ShapeType.Capsule:
                    return RayCapsule(start, delta, target.P0, target.P1, target.Radius, maxFraction, out fraction, out normal);
            }
            var p = Convex.Point(start, 0f);
            bool hit = CastConvex(p, delta, target, maxFraction, out fraction, out _, out normal);
            return hit;
        }

        public static bool RaySphere(V3 o, V3 d, V3 c, float r, float maxFraction, out float fraction, out V3 normal)
        {
            fraction = 0f;
            normal = default;
            var m = o - c;
            float a = M.Dot(d, d);
            float b = M.Dot(m, d);
            float cc = M.Dot(m, m) - r * r;
            if (cc <= 0f)
            {
                normal = M.NormalizeSafe(m, -M.NormalizeSafe(d, V3.Up));
                return true;
            }
            if (b > 0f || a <= 0f) return false;
            float disc = b * b - a * cc;
            if (disc < 0f) return false;
            float t = (-b - MathF.Sqrt(disc)) / a;
            if (t > maxFraction) return false;
            fraction = M.Max(t, 0f);
            normal = M.Normalize(m + d * fraction);
            return true;
        }

        public static bool RayCapsule(V3 o, V3 d, V3 p0, V3 p1, float r, float maxFraction, out float fraction, out V3 normal)
        {
            fraction = 0f;
            normal = default;
            var ab = p1 - p0;
            float abl2 = M.LengthSq(ab);
            if (abl2 < 1e-12f) return RaySphere(o, d, p0, r, maxFraction, out fraction, out normal);
            var ao = o - p0;
            float s0 = M.Clamp(M.Dot(ao, ab) / abl2, 0f, 1f);
            var inside = ao - ab * s0;
            if (M.LengthSq(inside) <= r * r)
            {
                normal = M.NormalizeSafe(inside, -M.NormalizeSafe(d, V3.Up));
                return true;
            }
            var abn = ab / MathF.Sqrt(abl2);
            var dp = d - abn * M.Dot(d, abn);
            var op = ao - abn * M.Dot(ao, abn);
            float a = M.Dot(dp, dp);
            float b = M.Dot(op, dp);
            float c = M.Dot(op, op) - r * r;
            float best = float.MaxValue;
            if (a > 1e-12f)
            {
                float disc = b * b - a * c;
                if (disc >= 0f)
                {
                    float t = (-b - MathF.Sqrt(disc)) / a;
                    if (t >= 0f)
                    {
                        float s = M.Dot(ao + d * t, ab) / abl2;
                        if (s >= 0f && s <= 1f) best = t;
                    }
                }
            }
            if (best == float.MaxValue)
            {
                bool h0 = RaySphere(o, d, p0, r, maxFraction, out float f0, out _);
                bool h1 = RaySphere(o, d, p1, r, maxFraction, out float f1, out _);
                if (h0) best = f0;
                if (h1 && f1 < best) best = f1;
            }
            if (best > maxFraction) return false;
            fraction = best;
            var hp = o + d * best;
            float sc = M.Clamp(M.Dot(hp - p0, ab) / abl2, 0f, 1f);
            normal = M.NormalizeSafe(hp - (p0 + ab * sc), V3.Up);
            return true;
        }

        public static bool RayTriangle(V3 o, V3 d, V3 a, V3 b, V3 c, float maxFraction, out float fraction, out V3 normal)
        {
            fraction = 0f;
            var e1 = b - a;
            var e2 = c - a;
            normal = M.Cross(e1, e2);
            float den = -M.Dot(d, normal);
            if (MathF.Abs(den) < 1e-20f) return false;
            var ao = o - a;
            float t = M.Dot(ao, normal) / den;
            if (t < 0f || t > maxFraction) return false;
            var e = M.Cross(d, ao);
            float v = -M.Dot(e2, e) / den;
            float w = M.Dot(e1, e) / den;
            if (v < 0f || w < 0f || v + w > 1f) return false;
            fraction = t;
            normal = M.Normalize(den > 0f ? normal : -normal);
            return true;
        }

        static bool RayBox(V3 o, V3 d, in Convex box, float maxFraction, out float fraction, out V3 normal)
        {
            fraction = 0f;
            normal = default;
            var lo = box.InvRot * (o - box.P0);
            var ld = box.InvRot * d;
            float tmin = 0f, tmax = maxFraction;
            int axis = -1;
            float sign = 0f;
            for (int i = 0; i < 3; i++)
            {
                float oi = lo[i], di = ld[i], h = box.Half[i];
                if (MathF.Abs(di) < 1e-20f)
                {
                    if (oi < -h || oi > h) return false;
                    continue;
                }
                float inv = 1f / di;
                float t1 = (-h - oi) * inv, t2 = (h - oi) * inv;
                float s = -1f;
                if (t1 > t2)
                {
                    (t1, t2) = (t2, t1);
                    s = 1f;
                }
                if (t1 > tmin)
                {
                    tmin = t1;
                    axis = i;
                    sign = s;
                }
                if (t2 < tmax) tmax = t2;
                if (tmin > tmax) return false;
            }
            fraction = tmin;
            if (axis < 0)
            {
                normal = -M.NormalizeSafe(d, V3.Up);
                return true;
            }
            var ln = default(V3);
            ln[axis] = sign;
            normal = box.Rot * ln;
            return true;
        }

        public static bool RayShape(in ShapeStore store, int shapeId, in Pose pose, V3 start, V3 delta, float maxFraction, out float fraction, out V3 normal, out int subKey)
        {
            ref var s = ref store.Shapes.Ptr[shapeId];
            subKey = 0;
            if (s.IsConvex)
            {
                var c = Convex.FromShape(store, s, pose);
                return RayConvex(start, delta, c, maxFraction, out fraction, out normal);
            }
            var ls = pose.InverseApply(start);
            var ld = pose.InverseRotate(delta);
            var v = new RayLeafVisitor { Store = store, Start = ls, Delta = ld, Best = maxFraction, Shape = shapeId };
            ShapeTraverse.Sweep(store, s, ls, ld, default, maxFraction, ref v);
            fraction = v.Best;
            normal = pose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        struct RayLeafVisitor : ILeafVisitor
        {
            public ShapeStore Store;
            public V3 Start;
            public V3 Delta;
            public float Best;
            public V3 Normal;
            public int SubKey;
            public bool Hit;
            public int Shape;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (RayConvex(Start, Delta, leaf, maxFraction, out float f, out var n))
                {
                    if (!Hit || f < Best || (f == Best && subKey < SubKey))
                    {
                        Best = f;
                        Normal = n;
                        SubKey = subKey;
                        Hit = true;
                        maxFraction = f;
                    }
                }
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                var ls = childPose.InverseApply(Start);
                var ld = childPose.InverseRotate(Delta);
                if (RayShape(Store, childShape, Pose.Identity, ls, ld, maxFraction, out float f, out var n, out int sk))
                {
                    if (!Hit || f < Best)
                    {
                        Best = f;
                        Normal = childPose.Rotate(n);
                        SubKey = subKey;
                        Hit = true;
                        maxFraction = f;
                    }
                }
                return true;
            }
        }

        public static bool CastShape(in ShapeStore store, int castShape, in Pose start, V3 translation, int targetShape, in Pose targetPose, float maxFraction, out float fraction, out V3 position, out V3 normal, out int subKey)
        {
            ref var cs = ref store.Shapes.Ptr[castShape];
            ref var ts = ref store.Shapes.Ptr[targetShape];
            subKey = 0;
            var mc = Convex.FromShape(store, cs, start);
            if (ts.IsConvex)
            {
                var tc = Convex.FromShape(store, ts, targetPose);
                return CastConvex(mc, translation, tc, maxFraction, out fraction, out position, out normal);
            }
            var rel = targetPose.Inverse() * start;
            var localMoving = Convex.FromShape(store, cs, rel);
            var lt = targetPose.InverseRotate(translation);
            var bb = cs.LocalBounds;
            var relBounds = Aabb.Transform(rel, bb);
            var inflate = relBounds.Extents * 0.5f;
            var v = new CastLeafVisitor { Store = store, Moving = localMoving, Translation = lt, Best = maxFraction };
            ShapeTraverse.Sweep(store, ts, relBounds.Center, lt, inflate, maxFraction, ref v);
            fraction = v.Best;
            position = targetPose.Apply(v.Position);
            normal = targetPose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        struct CastLeafVisitor : ILeafVisitor
        {
            public ShapeStore Store;
            public Convex Moving;
            public V3 Translation;
            public float Best;
            public V3 Position;
            public V3 Normal;
            public int SubKey;
            public bool Hit;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (CastConvex(Moving, Translation, leaf, maxFraction, out float f, out var p, out var n))
                {
                    if (!Hit || f < Best || (f == Best && subKey < SubKey))
                    {
                        Best = f;
                        Position = p;
                        Normal = n;
                        SubKey = subKey;
                        Hit = true;
                        maxFraction = f;
                    }
                }
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var s = ref Store.Shapes.Ptr[childShape];
                if (!s.IsConvex) return true;
                var c = Convex.FromShape(Store, s, childPose);
                return Visit(c, subKey, ref maxFraction);
            }
        }

        public static bool DistanceShape(in ShapeStore store, int queryShape, in Pose pose, int targetShape, in Pose targetPose, float maxDistance, out float distance, out V3 position, out V3 normal, out int subKey)
        {
            ref var qs = ref store.Shapes.Ptr[queryShape];
            ref var ts = ref store.Shapes.Ptr[targetShape];
            subKey = 0;
            if (ts.IsConvex)
            {
                var a = Convex.FromShape(store, qs, pose);
                var b = Convex.FromShape(store, ts, targetPose);
                var d = Gjk.Distance(a, b);
                distance = d.Distance;
                position = d.PointB;
                normal = d.Normal;
                return d.Distance <= maxDistance;
            }
            var rel = targetPose.Inverse() * pose;
            var lq = Convex.FromShape(store, qs, rel);
            var box = Aabb.Transform(rel, qs.LocalBounds);
            var v = new DistanceLeafVisitor { Store = store, Query = lq, QueryBox = box, Best = maxDistance };
            ShapeTraverse.Nearest(store, ts, box, maxDistance, ref v);
            distance = v.Best;
            position = targetPose.Apply(v.Position);
            normal = targetPose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        struct DistanceLeafVisitor : ILeafVisitor
        {
            public ShapeStore Store;
            public Convex Query;
            public Aabb QueryBox;
            public float Best;
            public V3 Position;
            public V3 Normal;
            public int SubKey;
            public bool Hit;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (leaf.Type == ShapeType.Triangle)
                {
                    float r = leaf.Radius;
                    var lo = M.Min(M.Min(leaf.P0, leaf.P1), leaf.P2) - new V3(r);
                    var hi = M.Max(M.Max(leaf.P0, leaf.P1), leaf.P2) + new V3(r);
                    float gx = M.Max(M.Max(lo.x - QueryBox.max.x, QueryBox.min.x - hi.x), 0f);
                    float gy = M.Max(M.Max(lo.y - QueryBox.max.y, QueryBox.min.y - hi.y), 0f);
                    float gz = M.Max(M.Max(lo.z - QueryBox.max.z, QueryBox.min.z - hi.z), 0f);
                    float lim = M.Max(Best, 0f);
                    if (gx * gx + gy * gy + gz * gz > lim * lim) return true;
                }
                var d = Gjk.Distance(Query, leaf);
                if (d.Distance <= Best && (!Hit || d.Distance < Best || subKey < SubKey))
                {
                    Best = d.Distance;
                    Position = d.PointB;
                    Normal = d.Normal;
                    SubKey = subKey;
                    Hit = true;
                    maxFraction = Best;
                }
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var s = ref Store.Shapes.Ptr[childShape];
                if (!s.IsConvex) return true;
                var c = Convex.FromShape(Store, s, childPose);
                return Visit(c, subKey, ref maxFraction);
            }
        }
    }
}
