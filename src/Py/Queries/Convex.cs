using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe struct Convex
    {
        public ShapeType Type;
        public float Radius;
        public V3 P0;
        public V3 P1;
        public V3 P2;
        public V3 P3;
        public V3 Half;
        public Q Rot;
        public Q InvRot;
        public V3* Verts;
        public int Count;

        [SkipLocalsInit]
        public static Convex FromShape(in ShapeStore store, in Shape s, in Pose pose)
        {
            var c = default(Convex);
            c.Type = s.Type;
            c.Radius = s.Radius;
            switch (s.Type)
            {
                case ShapeType.Sphere:
                    c.P0 = pose.Apply(s.A);
                    break;
                case ShapeType.Capsule:
                    c.P0 = pose.Apply(s.A);
                    c.P1 = pose.Apply(s.B);
                    break;
                case ShapeType.Box:
                    c.P0 = pose.Apply(s.A);
                    c.Rot = pose.rot * s.Orientation;
                    c.InvRot = M.Conjugate(c.Rot);
                    c.Half = s.B - new V3(s.Radius);
                    break;
                case ShapeType.Cylinder:
                    c.P0 = pose.Apply(s.A);
                    c.Rot = pose.rot * s.Orientation;
                    c.InvRot = M.Conjugate(c.Rot);
                    c.Half = new V3(s.C.x - s.Radius, s.C.y - s.Radius, 0f);
                    break;
                case ShapeType.Triangle:
                    c.P0 = pose.Apply(s.A);
                    c.P1 = pose.Apply(s.B);
                    c.P2 = pose.Apply(s.C);
                    break;
                case ShapeType.Quad:
                    c.P0 = pose.Apply(s.A);
                    c.P1 = pose.Apply(s.B);
                    c.P2 = pose.Apply(s.C);
                    c.P3 = pose.Apply(s.D);
                    break;
                case ShapeType.ConvexHull:
                    c.P0 = pose.pos;
                    c.Rot = pose.rot;
                    c.InvRot = M.Conjugate(pose.rot);
                    c.Verts = store.Vertices.Ptr + s.Data;
                    c.Count = s.Count;
                    break;
            }
            return c;
        }

        public static Convex Triangle(V3 a, V3 b, V3 c, float radius)
        {
            var t = default(Convex);
            t.Type = ShapeType.Triangle;
            t.Radius = radius;
            t.P0 = a;
            t.P1 = b;
            t.P2 = c;
            return t;
        }

        public static Convex Point(V3 p, float radius)
        {
            var t = default(Convex);
            t.Type = ShapeType.Sphere;
            t.Radius = radius;
            t.P0 = p;
            return t;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 Support(V3 d)
        {
            switch (Type)
            {
                case ShapeType.Sphere:
                    return P0;
                case ShapeType.Capsule:
                    return M.Dot(P1 - P0, d) > 0f ? P1 : P0;
                case ShapeType.Triangle:
                {
                    float a = M.Dot(P0, d), b = M.Dot(P1, d), c = M.Dot(P2, d);
                    return a >= b ? (a >= c ? P0 : P2) : (b >= c ? P1 : P2);
                }
                case ShapeType.Quad:
                {
                    float a = M.Dot(P0, d), b = M.Dot(P1, d), c = M.Dot(P2, d), e = M.Dot(P3, d);
                    var best = P0;
                    float bv = a;
                    if (b > bv) { bv = b; best = P1; }
                    if (c > bv) { bv = c; best = P2; }
                    if (e > bv) best = P3;
                    return best;
                }
                case ShapeType.Box:
                {
                    var l = InvRot * d;
                    var p = new V3(l.x >= 0f ? Half.x : -Half.x, l.y >= 0f ? Half.y : -Half.y, l.z >= 0f ? Half.z : -Half.z);
                    return P0 + Rot * p;
                }
                case ShapeType.Cylinder:
                {
                    var l = InvRot * d;
                    float rl = MathF.Sqrt(l.x * l.x + l.z * l.z);
                    var p = rl > 1e-12f
                        ? new V3(l.x * (Half.x / rl), l.y >= 0f ? Half.y : -Half.y, l.z * (Half.x / rl))
                        : new V3(0f, l.y >= 0f ? Half.y : -Half.y, 0f);
                    return P0 + Rot * p;
                }
                default:
                {
                    var l = InvRot * d;
                    int best = 0;
                    float bv = M.Dot(Verts[0], l);
                    for (int i = 1; i < Count; i++)
                    {
                        float v = M.Dot(Verts[i], l);
                        if (v > bv)
                        {
                            bv = v;
                            best = i;
                        }
                    }
                    return P0 + Rot * Verts[best];
                }
            }
        }

        public readonly V3 Center
        {
            get
            {
                switch (Type)
                {
                    case ShapeType.Capsule: return (P0 + P1) * 0.5f;
                    case ShapeType.Triangle: return (P0 + P1 + P2) * (1f / 3f);
                    case ShapeType.Quad: return (P0 + P1 + P2 + P3) * 0.25f;
                    case ShapeType.ConvexHull:
                    {
                        var s = default(V3);
                        for (int i = 0; i < Count; i++) s += Verts[i];
                        return P0 + Rot * (s / Count);
                    }
                    default: return P0;
                }
            }
        }
    }
}
