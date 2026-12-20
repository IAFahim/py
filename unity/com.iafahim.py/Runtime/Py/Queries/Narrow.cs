using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [SkipLocalsInit]
    public static unsafe class Narrow
    {
        const int MaxCastIterations = 40;
        const float CastTolerance = 1e-4f;
        const float SweepSlack = 1e-5f;

        public static bool CastConvex(in Convex moving, in V3 translation, in Convex target, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            if (moving.Type <= ShapeType.Capsule)
            {
                if (target.Type == ShapeType.Box) return CastRoundBox(moving, translation, target, maxFraction, out fraction, out position, out normal);
                if (target.Type <= ShapeType.Capsule) return CastRoundRound(moving, translation, target, maxFraction, out fraction, out position, out normal);
            }
            fraction = 0f;
            position = default;
            normal = default;
            float t = 0f;
            var m = moving;
            bool exact = Gjk.HasClosedForm(moving.Type, target.Type);
            for (int it = 0; it < MaxCastIterations; it++)
            {
                Gjk.Distance(m, target, out var d);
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

        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool CastRoundBox(in Convex moving, in V3 sweep, in Convex box, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            var translation = new V3(sweep.x, sweep.y, sweep.z);
            fraction = 0f;
            position = default;
            normal = default;
            bool capsule = moving.Type == ShapeType.Capsule;
            var w0 = moving.P0;
            var w1 = moving.P1;
            float ra = moving.Radius, rb = box.Radius;
            var h = box.Half;
            var p0 = box.InvRot * (w0 - box.P0);
            var p1 = capsule ? box.InvRot * (w1 - box.P0) : p0;
            if (SweptMissesBox(w0, capsule ? w1 : w0, p0, p1, box.InvRot * (translation * maxFraction), translation * maxFraction, h, ra + rb)) return false;
            float t = 0f;
            for (int it = 0; ; )
            {
                V3 ln, bp;
                float core;
                if (capsule)
                {
                    var c0 = p0;
                    var c1 = p1;
                    var ch = h;
                    core = Gjk.CapsuleBoxLocal(c0, c1, ch, out _, out bp, out ln);
                }
                else core = Gjk.SphereBoxLocal(p0, h, out ln, out bp);
                float dist = core - ra - rb;
                var n = box.Rot * ln;
                if (dist <= CastTolerance)
                {
                    if (it == 0 && dist < 0f && M.Dot(translation, n) > 0f && dist > -CastTolerance) return false;
                    fraction = t;
                    position = box.P0 + box.Rot * bp + n * rb;
                    normal = n;
                    return true;
                }
                float closing = -M.Dot(translation, n);
                if (closing <= 1e-12f) return false;
                float dt = (dist - CastTolerance * 0.5f) / closing;
                t += dt;
                if (t > maxFraction || ++it == MaxCastIterations) return false;
                var step = translation * dt;
                w0 += step;
                p0 = box.InvRot * (w0 - box.P0);
                if (capsule)
                {
                    w1 += step;
                    p1 = box.InvRot * (w1 - box.P0);
                }
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool CastRoundRound(in Convex moving, in V3 sweep, in Convex target, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            var translation = new V3(sweep.x, sweep.y, sweep.z);
            fraction = 0f;
            position = default;
            normal = default;
            int kind = (int)moving.Type * 2 + (int)target.Type;
            var w0 = moving.P0;
            var w1 = moving.P1;
            float ra = moving.Radius, rb = target.Radius;
            var b0 = target.P0;
            var b1 = target.P1;
            float t = 0f;
            for (int it = 0; ; )
            {
                ConvexDistance d;
                switch (kind)
                {
                    case 0:
                        d = Gjk.SphereSphere(w0, ra, b0, rb);
                        break;
                    case 1:
                        d = Gjk.SphereCapsule(w0, ra, b0, b1, rb);
                        break;
                    case 2:
                        d = Gjk.SphereCapsule(b0, rb, w0, w1, ra);
                        d.Normal = -d.Normal;
                        d.PointB = d.PointA;
                        break;
                    default:
                        d = Gjk.CapsuleCapsule(w0, w1, ra, b0, b1, rb);
                        break;
                }
                if (d.Distance <= CastTolerance)
                {
                    if (it == 0 && d.Distance < 0f && M.Dot(translation, d.Normal) > 0f && d.Distance > -CastTolerance) return false;
                    fraction = t;
                    position = d.PointB;
                    normal = d.Normal;
                    return true;
                }
                float closing = -M.Dot(translation, d.Normal);
                if (closing <= 1e-12f) return false;
                float dt = (d.Distance - CastTolerance * 0.5f) / closing;
                t += dt;
                if (t > maxFraction || ++it == MaxCastIterations) return false;
                var step = translation * dt;
                w0 += step;
                w1 += step;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool SweptMissesBox(V3 w0, V3 w1, V3 p0, V3 p1, V3 l, V3 sweep, V3 h, float radii)
        {
            float world = MathF.Abs(w0.x) + MathF.Abs(w0.y) + MathF.Abs(w0.z) + MathF.Abs(w1.x) + MathF.Abs(w1.y) + MathF.Abs(w1.z)
                + 3f * (MathF.Abs(sweep.x) + MathF.Abs(sweep.y) + MathF.Abs(sweep.z));
            float local = MathF.Abs(p0.x) + MathF.Abs(p0.y) + MathF.Abs(p0.z) + MathF.Abs(p1.x) + MathF.Abs(p1.y) + MathF.Abs(p1.z)
                + MathF.Abs(l.x) + MathF.Abs(l.y) + MathF.Abs(l.z) + MathF.Abs(h.x) + MathF.Abs(h.y) + MathF.Abs(h.z) + radii;
            float reach = radii + CastTolerance + SweepSlack * (world + local);
            var lo = M.Min(p0, p1) + M.Min(l, default);
            var hi = M.Max(p0, p1) + M.Max(l, default);
            var a = M.Abs(h);
            return lo.x - reach > a.x || lo.y - reach > a.y || lo.z - reach > a.z || hi.x + reach < -a.x || hi.y + reach < -a.y || hi.z + reach < -a.z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Shift(ref Convex c, V3 d)
        {
            c.P0 += d;
            c.P1 += d;
            c.P2 += d;
            c.P3 += d;
        }

        public static bool RayConvex(in V3 start, in V3 delta, in Convex target, float maxFraction, out float fraction, out V3 normal)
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

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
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

        static bool RayBox(in V3 o, in V3 d, in Convex box, float maxFraction, out float fraction, out V3 normal)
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

        public static void SnapFaceNormal(in ShapeStore store, in Shape s, in Convex c, V3 point, ref V3 normal)
        {
            if (s.Type == ShapeType.Box)
            {
                var lp = c.InvRot * (point - c.P0);
                var h = c.Half;
                float ax = MathF.Abs(lp.x), ay = MathF.Abs(lp.y), az = MathF.Abs(lp.z);
                float dx = ax - h.x, dy = ay - h.y, dz = az - h.z;
                float dk, hk, ea, ha, eb, hb;
                V3 ln;
                if (dx >= dy && dx >= dz)
                {
                    dk = dx; hk = h.x; ea = ay; ha = h.y; eb = az; hb = h.z;
                    ln = new V3(lp.x >= 0f ? 1f : -1f, 0f, 0f);
                }
                else if (dy >= dz)
                {
                    dk = dy; hk = h.y; ea = ax; ha = h.x; eb = az; hb = h.z;
                    ln = new V3(0f, lp.y >= 0f ? 1f : -1f, 0f);
                }
                else
                {
                    dk = dz; hk = h.z; ea = ax; ha = h.x; eb = ay; hb = h.y;
                    ln = new V3(0f, 0f, lp.z >= 0f ? 1f : -1f);
                }
                float r = c.Radius;
                if (MathF.Abs(dk - r) > 1e-3f * (1f + hk + r) || ea > ha - 1e-4f * (1f + ha) || eb > hb - 1e-4f * (1f + hb)) return;
                var n = c.Rot * ln;
                if (M.Dot(n, normal) > 0f) normal = n;
                return;
            }
            if (s.Type != ShapeType.ConvexHull || s.Count2 == 0) return;
            var faces = store.Faces.Ptr + s.Data2;
            int fc = s.Count2;
            var hp = c.InvRot * (point - c.P0);
            int best = 0;
            float bd = M.Dot(faces[0].Normal, hp) - faces[0].Distance;
            for (int i = 1; i < fc; i++)
            {
                float d = M.Dot(faces[i].Normal, hp) - faces[i].Distance;
                if (d > bd)
                {
                    bd = d;
                    best = i;
                }
            }
            float hr = s.Radius;
            float scale = 1f + MathF.Abs(faces[best].Distance) + hr;
            if (MathF.Abs(bd - hr) > 1e-3f * scale) return;
            var core = hp - faces[best].Normal * hr;
            float margin = 1e-4f * scale;
            for (int i = 0; i < fc; i++)
                if (i != best && M.Dot(faces[i].Normal, core) - faces[i].Distance > -margin) return;
            var hn = c.Rot * faces[best].Normal;
            if (M.Dot(hn, normal) > 0f) normal = hn;
        }

        public static bool RayShape(in ShapeStore store, int shapeId, in Pose pose, in V3 start, in V3 delta, float maxFraction, out float fraction, out V3 normal, out int subKey)
        {
            ref var s = ref store.Shapes.Ptr[shapeId];
            subKey = 0;
            if (s.IsConvex)
            {
                var c = Convex.FromShape(store, s, pose);
                if (!RayConvex(start, delta, c, maxFraction, out fraction, out normal)) return false;
                if (s.Type == ShapeType.ConvexHull) SnapFaceNormal(store, s, c, start + delta * fraction, ref normal);
                return true;
            }
            var ls = pose.InverseApply(start);
            var ld = pose.InverseRotate(delta);
            if (s.Type == ShapeType.Heightfield && s.Radius == 0f)
            {
                var rt = new RayTriangles { Start = ls, Delta = ld, Best = maxFraction };
                float max = maxFraction;
                ShapeTraverse.HeightfieldDown(store, s, ls, ld, default, ref max, ref rt);
                fraction = rt.Best;
                normal = pose.Rotate(rt.Normal);
                subKey = rt.SubKey;
                return rt.Hit;
            }
            RayLeafVisitor v;
            v.Store = store;
            v.Start = ls;
            v.Delta = ld;
            v.Best = maxFraction;
            v.Normal = default;
            v.SubKey = 0;
            v.Hit = false;
            v.Shape = shapeId;
            ShapeTraverse.Sweep(store, s, ls, ld, default, maxFraction, ref v);
            fraction = v.Best;
            normal = pose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        struct RayTriangles : ITriangleSink
        {
            public V3 Start;
            public V3 Delta;
            public float Best;
            public V3 Normal;
            public int SubKey;
            public bool Hit;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Triangle(V3 a, V3 b, V3 c, int key, ref float maxFraction)
            {
                if (RayTriangle(Start, Delta, a, b, c, maxFraction, out float f, out var n))
                {
                    if (!Hit || f < Best || (f == Best && key < SubKey))
                    {
                        Best = f;
                        Normal = n;
                        SubKey = key;
                        Hit = true;
                        maxFraction = f;
                    }
                }
                return true;
            }
        }

        struct SphereTriangles : ITriangleSink
        {
            public V3 Center;
            public float Radius;
            public V3 Translation;
            public float TriangleRadius;
            public float Best;
            public V3 Position;
            public V3 Normal;
            public int SubKey;
            public bool Hit;

            public bool Triangle(V3 a, V3 b, V3 c, int key, ref float maxFraction)
            {
                if (CastSphereTriangle(Center, Radius, Translation, a, b, c, TriangleRadius, maxFraction, out float f, out var p, out var n) && (!Hit || f < Best || (f == Best && key < SubKey)))
                {
                    Best = f;
                    Position = p;
                    Normal = n;
                    SubKey = key;
                    Hit = true;
                    maxFraction = f;
                }
                return true;
            }
        }

        public static bool CastSphereTriangle(in V3 center, float radius, in V3 translation, in V3 a, in V3 b, in V3 c, float triangleRadius, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            fraction = 0f;
            position = default;
            normal = default;
            float t = 0f;
            var p = center;
            for (int it = 0; it < MaxCastIterations; it++)
            {
                if (!Gjk.SphereTriangle(p, radius, a, b, c, triangleRadius, out var d)) return CastConvex(Convex.Point(center, radius), translation, Convex.Triangle(a, b, c, triangleRadius), maxFraction, out fraction, out position, out normal);
                float safe = d.Distance;
                if (safe <= CastTolerance)
                {
                    if (it == 0 && d.Distance < 0f && M.Dot(translation, d.Normal) > 0f && d.Distance > -CastTolerance) return false;
                    fraction = t;
                    position = d.PointB;
                    normal = d.Normal;
                    return true;
                }
                float closing = -M.Dot(translation, d.Normal);
                if (closing <= 1e-12f) return false;
                float dt = (safe - CastTolerance * 0.5f) / closing;
                t += dt;
                if (t > maxFraction) return false;
                p += translation * dt;
            }
            return false;
        }

        [SkipLocalsInit]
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

        public static bool CastShape(in ShapeStore store, int castShape, in Pose start, in V3 translation, int targetShape, in Pose targetPose, float maxFraction, out float fraction, out V3 position, out V3 normal, out int subKey)
        {
            ref var cs = ref store.Shapes.Ptr[castShape];
            ref var ts = ref store.Shapes.Ptr[targetShape];
            subKey = 0;
            if (ts.IsConvex)
            {
                var mc = Convex.FromShape(store, cs, start);
                var tc = Convex.FromShape(store, ts, targetPose);
                if (!CastConvex(mc, translation, tc, maxFraction, out fraction, out position, out normal)) return false;
                if (!Gjk.HasClosedForm(mc.Type, tc.Type)) SnapFaceNormal(store, ts, tc, position, ref normal);
                return true;
            }
            if (ts.Type == ShapeType.Heightfield && ShapeTraverse.HeightfieldClear(store, ts, cs, start, translation, targetPose, maxFraction))
            {
                fraction = maxFraction;
                position = targetPose.Apply(default);
                normal = targetPose.Rotate(default);
                return false;
            }
            return CastShapeTraverse(store, cs, start, translation, ts, targetPose, maxFraction, out fraction, out position, out normal, out subKey);
        }

        internal static bool CastShapeTraverse(in ShapeStore store, in Shape cs, in Pose start, in V3 translation, in Shape ts, in Pose targetPose, float maxFraction, out float fraction, out V3 position, out V3 normal, out int subKey)
        {
            subKey = 0;
            var rel = targetPose.Inverse() * start;
            var localMoving = Convex.FromShape(store, cs, rel);
            var lt = targetPose.InverseRotate(translation);
            var bb = cs.LocalBounds;
            var relBounds = Aabb.Transform(rel, bb);
            var inflate = relBounds.Extents * 0.5f;
            if (ts.Type == ShapeType.Heightfield && localMoving.Type == ShapeType.Sphere)
            {
                var st = new SphereTriangles { Center = localMoving.P0, Radius = localMoving.Radius, Translation = lt, TriangleRadius = ts.Radius, Best = maxFraction };
                float max = maxFraction;
                ShapeTraverse.HeightfieldSweep(store, ts, relBounds.Center, lt, inflate, ref max, ref st);
                fraction = st.Best;
                position = targetPose.Apply(st.Position);
                normal = targetPose.Rotate(st.Normal);
                subKey = st.SubKey;
                return st.Hit;
            }
            CastLeafVisitor v;
            v.Store = store;
            v.Moving = localMoving;
            v.Translation = lt;
            v.Best = maxFraction;
            v.Position = default;
            v.Normal = default;
            v.SubKey = 0;
            v.Hit = false;
            ShapeTraverse.Sweep(store, ts, relBounds.Center, lt, inflate, maxFraction, ref v);
            fraction = v.Best;
            position = targetPose.Apply(v.Position);
            normal = targetPose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        [SkipLocalsInit]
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
                if (CastConvex(Moving, Translation, c, maxFraction, out float f, out var p, out var n))
                {
                    if (!Hit || f < Best || (f == Best && subKey < SubKey))
                    {
                        if (!Gjk.HasClosedForm(Moving.Type, c.Type)) SnapFaceNormal(Store, s, c, p, ref n);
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
        }

        internal static bool DistancePoint(in ShapeStore store, V3 point, int targetShape, in Pose targetPose, float maxDistance, out DistanceHit hit)
        {
            ref var shape = ref store.Shapes.Ptr[targetShape];
            hit = default;
            if (shape.IsConvex)
            {
                var query = Convex.Point(point, 0f);
                var target = Convex.FromShape(store, shape, targetPose);
                Gjk.Distance(query, target, out var d);
                if (d.Distance > maxDistance) return false;
                hit.Distance = d.Distance;
                hit.Position = d.PointB;
                hit.Normal = d.Normal;
                if (!Gjk.HasClosedForm(query.Type, target.Type)) SnapFaceNormal(store, shape, target, hit.Position, ref hit.Normal);
                return true;
            }
            var local = targetPose.Inverse().Apply(point);
            return DistanceLeaves(store, shape, targetPose, Convex.Point(local, 0f), new Aabb(local, local), maxDistance,
                out hit.Distance, out hit.Position, out hit.Normal, out hit.SubKey);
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
                Gjk.Distance(a, b, out var d);
                distance = d.Distance;
                position = d.PointB;
                normal = d.Normal;
                if (d.Distance > maxDistance) return false;
                if (!Gjk.HasClosedForm(a.Type, b.Type)) SnapFaceNormal(store, ts, b, position, ref normal);
                return true;
            }
            var rel = targetPose.Inverse() * pose;
            var lq = Convex.FromShape(store, qs, rel);
            var box = Aabb.Transform(rel, qs.LocalBounds);
            return DistanceLeaves(store, ts, targetPose, lq, box, maxDistance, out distance, out position, out normal, out subKey);
        }

        static bool DistanceLeaves(in ShapeStore store, in Shape ts, in Pose targetPose, in Convex lq, in Aabb box, float maxDistance,
            out float distance, out V3 position, out V3 normal, out int subKey)
        {
            var v = new DistanceLeafVisitor { Store = store, Query = lq, QueryBox = box, Best = maxDistance };
            ShapeTraverse.Nearest(store, ts, box, maxDistance, ref v);
            distance = v.Best;
            position = targetPose.Apply(v.Position);
            normal = targetPose.Rotate(v.Normal);
            subKey = v.SubKey;
            return v.Hit;
        }

        [SkipLocalsInit]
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
                Gjk.Distance(Query, leaf, out var d);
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
                Gjk.Distance(Query, c, out var d);
                if (d.Distance <= Best && (!Hit || d.Distance < Best || subKey < SubKey))
                {
                    var n = d.Normal;
                    if (!Gjk.HasClosedForm(Query.Type, c.Type)) SnapFaceNormal(Store, s, c, d.PointB, ref n);
                    Best = d.Distance;
                    Position = d.PointB;
                    Normal = n;
                    SubKey = subKey;
                    Hit = true;
                    maxFraction = Best;
                }
                return true;
            }
        }
    }
}
