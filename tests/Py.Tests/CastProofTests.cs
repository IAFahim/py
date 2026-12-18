using System;
using Py;
using Xunit;

namespace Py.Tests;

public class CastProofTests
{
    static class Reference
    {
        const int MaxCastIterations = 40;
        const float CastTolerance = 1e-4f;
        const float TouchEpsilon = 1e-6f;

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
                var d = Distance(m, target);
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
                var s = translation * dt;
                m.P0 += s;
                m.P1 += s;
                m.P2 += s;
                m.P3 += s;
            }
            return false;
        }

        static ConvexDistance Distance(in Convex a, in Convex b)
        {
            if (b.Type == ShapeType.Box && a.Type == ShapeType.Sphere) return SphereBox(a.P0, a.Radius, b);
            if (b.Type == ShapeType.Box && a.Type == ShapeType.Capsule) return CapsuleBox(a.P0, a.P1, a.Radius, b);
            return Gjk.Distance(a, b);
        }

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

        public static ConvexDistance SphereBox(V3 c, float rs, in Convex box)
        {
            var p = box.InvRot * (c - box.P0);
            var h = box.Half;
            var q = new V3(M.Clamp(p.x, -h.x, h.x), M.Clamp(p.y, -h.y, h.y), M.Clamp(p.z, -h.z, h.z));
            var d = p - q;
            float l2 = M.LengthSq(d);
            if (l2 > 1e-18f)
            {
                float l = MathF.Sqrt(l2);
                return Finish(c, box.P0 + box.Rot * q, box.Rot * (d * (1f / l)), l, rs, box.Radius);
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
            var ln = default(V3);
            ln[axis] = sign;
            var lb = p;
            lb[axis] = sign * h[axis];
            return Finish(c, box.P0 + box.Rot * lb, box.Rot * ln, -depth, rs, box.Radius);
        }

        public static ConvexDistance CapsuleBox(V3 w0, V3 w1, float rc, in Convex box)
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
                l2 = Gjk.SegmentBoxClosest(p0, p1, h, out sp, out bp);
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

        static void BoxEdgeAxis(V3 p0, V3 p1, V3 h, V3 axis, float dl2, ref float best, ref V3 bestAxis)
        {
            float l2 = M.LengthSq(axis);
            if (l2 <= 1e-12f * dl2 || l2 <= 1e-30f) return;
            BoxAxis(p0, p1, h, axis * (1f / MathF.Sqrt(l2)), ref best, ref bestAxis);
        }

        static bool ClipSegmentBox(V3 p, V3 d, V3 h, out float t0, out float t1)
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

        static V3 DeepestOnSegment(V3 p0, V3 p1, V3 axis, V3 tie)
        {
            float d0 = M.Dot(p0, axis), d1 = M.Dot(p1, axis);
            float tol = 1e-6f * (1f + M.Length(p1 - p0));
            if (d1 - d0 > tol) return p0;
            if (d0 - d1 > tol) return p1;
            return tie;
        }
    }

    static uint Bits(float f) => BitConverter.SingleToUInt32Bits(f);

    static bool Same(V3 a, V3 b) => Bits(a.x) == Bits(b.x) && Bits(a.y) == Bits(b.y) && Bits(a.z) == Bits(b.z);

    static bool Same(in ConvexDistance a, in ConvexDistance b) =>
        Bits(a.Distance) == Bits(b.Distance) && Same(a.Normal, b.Normal) && Same(a.PointA, b.PointA) && Same(a.PointB, b.PointB) &&
        Bits(a.Lower) == Bits(b.Lower) && Same(a.Axis, b.Axis) && a.Iterations == b.Iterations;

    static float Range(Random r, float lo, float hi) => lo + (float)r.NextDouble() * (hi - lo);

    static V3 Direction(Random r)
    {
        while (true)
        {
            var v = new V3(Range(r, -1f, 1f), Range(r, -1f, 1f), Range(r, -1f, 1f));
            float l2 = M.LengthSq(v);
            if (l2 > 1e-4f && l2 <= 1f) return v * (1f / MathF.Sqrt(l2));
        }
    }

    static Q Rotation(Random r)
    {
        int k = r.Next(8);
        if (k < 2) return Q.Identity;
        if (k == 2) return M.AxisAngle(r.Next(3) == 0 ? V3.Right : r.Next(2) == 0 ? V3.Up : V3.Forward, M.Pi * 0.5f * r.Next(1, 4));
        if (k == 3) return new Q(-0f, -0f, -0f, 1f);
        if (k == 4) return M.AxisAngle(V3.Up, Range(r, -3.2f, 3.2f));
        return M.Normalize(new Q(Range(r, -1f, 1f), Range(r, -1f, 1f), Range(r, -1f, 1f), Range(r, -1f, 1f)));
    }

    static Convex Box(Random r, V3 center)
    {
        var rot = Rotation(r);
        var half = new V3(Range(r, 0.01f, 3f), Range(r, 0.01f, 3f), Range(r, 0.01f, 3f));
        int k = r.Next(10);
        if (k == 0) half[r.Next(3)] = 0f;
        else if (k == 1) half = new V3(Range(r, 50f, 500f), Range(r, 0.1f, 1f), Range(r, 50f, 500f));
        else if (k == 2) half = new V3(0.6f, 0.15f, 0.6f);
        var c = default(Convex);
        c.Type = ShapeType.Box;
        c.Radius = r.Next(2) == 0 ? 0f : Range(r, 0f, 0.2f);
        c.P0 = center;
        c.Rot = rot;
        c.InvRot = M.Conjugate(rot);
        c.Half = half;
        return c;
    }

    static Convex Round(Random r, V3 center, bool allowCapsule)
    {
        float radius = r.Next(10) == 0 ? 0f : Range(r, 0.02f, 1f);
        if (!allowCapsule || r.Next(10) < 3) return Convex.Point(center, radius);
        var axis = r.Next(3) == 0 ? V3.Up : Direction(r);
        float len = r.Next(10) == 0 ? 0f : Range(r, 0.05f, 2f);
        var c = default(Convex);
        c.Type = ShapeType.Capsule;
        c.Radius = radius;
        c.P0 = center - axis * (len * 0.5f);
        c.P1 = center + axis * (len * 0.5f);
        return c;
    }

    static V3 Translation(Random r, V3 from, V3 to)
    {
        float d = Range(r, 0f, 6f);
        switch (r.Next(10))
        {
            case 0:
            case 1:
            case 2: return new V3(0f, -d, 0f);
            case 3:
            case 4: return M.Normalize(new V3(Range(r, -1f, 1f), 0f, Range(r, -1f, 1f) + 1e-3f)) * d;
            case 5:
            case 8: return M.NormalizeSafe(M.NormalizeSafe(to - from, V3.Up) + Direction(r) * 0.3f, V3.Up) * d;
            case 6: return default;
            case 7: return Direction(r) * Range(r, 1e-6f, 1e-3f);
            default: return Direction(r) * d;
        }
    }

    static float MaxFraction(Random r)
    {
        int k = r.Next(20);
        if (k < 13) return 1f;
        if (k < 17) return Range(r, 0f, 2f);
        if (k == 17) return 0f;
        if (k == 18) return -Range(r, 0f, 1f);
        return Range(r, 2f, 50f);
    }

    static V3 Offset(Random r) => r.Next(3) == 0 ? new V3(Range(r, -2000f, 2000f), Range(r, -200f, 200f), Range(r, -2000f, 2000f)) : default;

    static void Check(in Convex moving, V3 translation, in Convex target, float maxFraction, ref int hits, ref int misses)
    {
        bool a = Reference.CastConvex(moving, translation, target, maxFraction, out float fa, out var pa, out var na);
        bool b = Narrow.CastConvex(moving, translation, target, maxFraction, out float fb, out var pb, out var nb);
        if (a != b || Bits(fa) != Bits(fb) || !Same(pa, pb) || !Same(na, nb))
            Assert.Fail($"{moving.Type} {moving.P0} {moving.P1} r {moving.Radius} vs {target.Type} {target.P0} {target.P1} {target.Half} {target.Rot} r {target.Radius} by {translation} max {maxFraction}: {a} {fa} {pa} {na} against {b} {fb} {pb} {nb}");
        if (a) hits++;
        else misses++;
    }

    [Fact]
    public void RoundAgainstBoxCastsMatchTheIterativeCastBitForBit()
    {
        var r = new Random(7001);
        int hits = 0, misses = 0;
        for (int i = 0; i < 300_000; i++)
        {
            var o = Offset(r);
            var box = Box(r, o + Direction(r) * Range(r, 0f, 0.5f));
            float reach = M.Length(box.Half) * Range(r, 0.3f, 1.05f) + Range(r, 0f, 2f);
            var moving = Round(r, box.P0 + Direction(r) * reach, true);
            Check(moving, Translation(r, moving.P0, box.P0), box, MaxFraction(r), ref hits, ref misses);
        }
        Assert.True(hits > 50_000 && misses > 50_000, $"hits {hits} misses {misses}");
    }

    [Fact]
    public void RoundAgainstBoxCastsMatchAtTheSweptSeparationBoundary()
    {
        var r = new Random(7002);
        int hits = 0, misses = 0;
        for (int i = 0; i < 200_000; i++)
        {
            var o = Offset(r);
            var box = Box(r, o + Direction(r) * Range(r, 0f, 0.5f));
            var moving = Round(r, default, true);
            var lt = r.Next(3) == 0 ? default : Direction(r) * Range(r, 0f, 2f);
            int axis = r.Next(3);
            float side = r.Next(2) == 0 ? 1f : -1f;
            if (r.Next(2) == 0) lt[axis] = 0f;
            else lt[axis] = -side * Range(r, 0f, 1e-3f);
            var a0 = moving.P0;
            var a1 = moving.Type == ShapeType.Capsule ? moving.P1 : moving.P0;
            float near = side > 0f ? M.Min(a0[axis], a1[axis]) : M.Max(a0[axis], a1[axis]);
            float gap = moving.Radius + box.Radius + 1e-4f + (r.Next(4) == 0 ? -Range(r, 0f, 1e-3f) : MathF.Pow(10f, Range(r, -8f, -0.5f)));
            var lateral = new V3(Range(r, -1.5f, 1.5f), Range(r, -1.5f, 1.5f), Range(r, -1.5f, 1.5f));
            for (int k = 0; k < 3; k++) lateral[k] *= box.Half[k];
            lateral[axis] = side * (box.Half[axis] + gap) - near;
            float maxFraction = MaxFraction(r);
            var local0 = lateral + a0;
            var local1 = lateral + a1;
            var m = moving;
            m.P0 = box.P0 + box.Rot * local0;
            m.P1 = box.P0 + box.Rot * local1;
            var translation = box.Rot * lt;
            Check(m, translation, box, maxFraction, ref hits, ref misses);
        }
        Assert.True(hits > 1_000 && misses > 50_000, $"hits {hits} misses {misses}");
    }

    [Fact]
    public void RoundAgainstRoundCastsMatchTheIterativeCastBitForBit()
    {
        var r = new Random(7003);
        int hits = 0, misses = 0;
        for (int i = 0; i < 300_000; i++)
        {
            var o = Offset(r);
            var target = Round(r, o, true);
            var moving = Round(r, o + Direction(r) * Range(r, 0f, 4f), true);
            Check(moving, Translation(r, moving.P0, target.P0), target, MaxFraction(r), ref hits, ref misses);
        }
        Assert.True(hits > 50_000 && misses > 50_000, $"hits {hits} misses {misses}");
    }

    [Fact]
    public void SphereAndCapsuleBoxDistancesMatchTheirReferenceBitForBit()
    {
        var r = new Random(7004);
        int inside = 0;
        for (int i = 0; i < 300_000; i++)
        {
            var o = Offset(r);
            var box = Box(r, o);
            var p = box.P0 + Direction(r) * Range(r, 0f, M.Length(box.Half) * 1.5f + 0.5f);
            var q = r.Next(4) == 0 ? p : p + Direction(r) * Range(r, 0f, 3f);
            float rad = Range(r, 0f, 0.5f);
            var a = Gjk.CapsuleBox(p, q, rad, box);
            var b = Reference.CapsuleBox(p, q, rad, box);
            Assert.True(Same(a, b), $"capsule {p} {q} box {box.P0} {box.Half} {box.Rot}");
            var c = Gjk.SphereBox(p, rad, box);
            var d = Reference.SphereBox(p, rad, box);
            Assert.True(Same(c, d), $"sphere {p} box {box.P0} {box.Half} {box.Rot}");
            if (b.Distance < -rad - box.Radius) inside++;
        }
        Assert.True(inside > 10_000, $"inside {inside}");
    }
}
