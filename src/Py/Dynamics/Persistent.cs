using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe partial class Contacts
    {
        [SkipLocalsInit]
        internal static bool Refresh(CachedManifold* e, int shapeA, in Pose pa, int shapeB, in Pose pb, float distanceSq, float sinSq, int frames, ref Buf<Manifold> manifolds, ref Buf<CachedManifold> cache)
        {
            if (e->Age >= frames || e->ShapeA != shapeA || e->ShapeB != shapeB) return false;
            var ib = M.Conjugate(pb.rot);
            var relPos = ib * (pa.pos - pb.pos);
            var dp = relPos - e->Rel.pos;
            if (M.Dot(dp, dp) > distanceSq) return false;
            var dq = ib * pa.rot * M.Conjugate(e->Rel.rot);
            if (dq.x * dq.x + dq.y * dq.y + dq.z * dq.z > sinSq) return false;
            var n = e->Normal;
            int count = e->Count;
            var src = &e->P0;
            if (manifolds.Length == manifolds.Capacity) manifolds.Reserve(manifolds.Length + 1);
            var m = manifolds.Ptr + manifolds.Length++;
            m->BodyA = 0;
            m->BodyB = 0;
            m->KeyA = 0;
            m->KeyB = 0;
            m->Normal = pb.rot * n;
            m->Count = count;
            var dst = &m->P0;
            var origin = e->Rel.pos;
            for (int k = 0; k < count; k++)
            {
                var p = src[k].Position;
                var a = dq * (p + n * src[k].Distance - origin) + relPos;
                dst[k].Position = pb.rot * p + pb.pos;
                dst[k].Distance = M.Dot(a - p, n);
                dst[k].Feature = src[k].Feature;
            }
            for (int k = count; k < 4; k++) dst[k] = default;
            int at = cache.Add(*e);
            cache.Ptr[at].Age = (ushort)(e->Age + 1);
            return true;
        }

        [SkipLocalsInit]
        internal static bool KeepGap(CachedGap* e, int shapeA, in Pose pa, int shapeB, in Pose pb, float margin, int frames, ref Buf<CachedGap> gaps)
        {
            if (e->Age >= frames || e->ShapeA != shapeA || e->ShapeB != shapeB) return false;
            var ib = M.Conjugate(pb.rot);
            var dp = ib * (pa.pos - pb.pos) - e->Rel.pos;
            var dq = ib * pa.rot * M.Conjugate(e->Rel.rot);
            float drift = MathF.Sqrt(M.Dot(dp, dp)) + 2f * MathF.Sqrt(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z) * e->Reach;
            if (!(e->Gap - drift > margin)) return false;
            int at = gaps.Add(*e);
            gaps.Ptr[at].Age = e->Age + 1;
            return true;
        }

        [SkipLocalsInit]
        internal static void Persist(in ShapeStore store, int bodyA, int bodyB, int shapeA, in Pose pa, int shapeB, in Pose pb, float margin, ref Buf<Manifold> manifolds, ref Buf<CachedManifold> cache, ref Buf<CachedGap> gaps)
        {
            ref var sa = ref store.Shapes.Ptr[shapeA];
            ref var sb = ref store.Shapes.Ptr[shapeB];
            var ca = Convex.FromShape(store, sa, pa);
            var cb = Convex.FromShape(store, sb, pb);
            var ib = M.Conjugate(pb.rot);
            var rel = new Pose(ib * pa.rot, ib * (pa.pos - pb.pos));
            if (manifolds.Length == manifolds.Capacity) manifolds.Reserve(manifolds.Length + 1);
            if (ConvexPair(store, sa, ca, sb, cb, margin, out manifolds.Ptr[manifolds.Length]))
            {
                var m = manifolds.Ptr + manifolds.Length++;
                if (cache.Length == cache.Capacity) cache.Reserve(cache.Length + 1);
                var e = cache.Ptr + cache.Length++;
                e->BodyA = bodyA;
                e->BodyB = bodyB;
                e->ShapeA = shapeA;
                e->ShapeB = shapeB;
                e->Rel = rel;
                e->Normal = ib * m->Normal;
                e->Count = (ushort)m->Count;
                e->Age = 0;
                var dst = &e->P0;
                var src = &m->P0;
                for (int k = 0; k < m->Count; k++)
                {
                    dst[k].Position = ib * (src[k].Position - pb.pos);
                    dst[k].Distance = src[k].Distance;
                    dst[k].Feature = src[k].Feature;
                }
                for (int k = m->Count; k < 4; k++) dst[k] = default;
                return;
            }
            if (sa.Type != ShapeType.Box || sb.Type != ShapeType.Box) return;
            float gap = BoxGap(ca, cb);
            if (!(gap > margin)) return;
            var lb = sa.LocalBounds;
            var far = M.Max(M.Abs(lb.min), M.Abs(lb.max));
            gaps.Add(new CachedGap
            {
                BodyA = bodyA,
                BodyB = bodyB,
                ShapeA = shapeA,
                ShapeB = shapeB,
                Rel = rel,
                Gap = gap,
                Reach = MathF.Sqrt(M.Dot(far, far)),
                Age = 0
            });
        }

        [SkipLocalsInit]
        internal static float BoxGap(in Convex ca, in Convex cb)
        {
            var ra = M3.FromQ(ca.Rot);
            var rb = M3.FromQ(cb.Rot);
            var ha = ca.Half;
            var hb = cb.Half;
            var t = ca.P0 - cb.P0;
            float rr = ca.Radius + cb.Radius;
            var r = stackalloc float[9];
            var aAxes = stackalloc V3[3];
            var bAxes = stackalloc V3[3];
            aAxes[0] = ra.c0;
            aAxes[1] = ra.c1;
            aAxes[2] = ra.c2;
            bAxes[0] = rb.c0;
            bAxes[1] = rb.c1;
            bAxes[2] = rb.c2;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) r[i * 3 + j] = MathF.Abs(M.Dot(aAxes[i], bAxes[j])) + 1e-6f;
            float gap = -float.MaxValue;
            for (int i = 0; i < 3; i++)
                gap = M.Max(gap, MathF.Abs(M.Dot(t, aAxes[i])) - (ha[i] + hb.x * r[i * 3] + hb.y * r[i * 3 + 1] + hb.z * r[i * 3 + 2]) - rr);
            for (int j = 0; j < 3; j++)
                gap = M.Max(gap, MathF.Abs(M.Dot(t, bAxes[j])) - (hb[j] + ha.x * r[j] + ha.y * r[3 + j] + ha.z * r[6 + j]) - rr);
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    var l = M.Cross(aAxes[i], bAxes[j]);
                    float ll = M.LengthSq(l);
                    if (ll < 1e-6f) continue;
                    float inv = 1f / MathF.Sqrt(ll);
                    int i1 = i == 2 ? 0 : i + 1, i2 = i == 0 ? 2 : i - 1;
                    int j1 = j == 2 ? 0 : j + 1, j2 = j == 0 ? 2 : j - 1;
                    float pa = (ha[i1] * r[i2 * 3 + j] + ha[i2] * r[i1 * 3 + j]) * inv;
                    float pb = (hb[j1] * r[i * 3 + j2] + hb[j2] * r[i * 3 + j1]) * inv;
                    gap = M.Max(gap, MathF.Abs(M.Dot(t, l * inv)) - pa - pb - rr);
                }
            }
            return gap;
        }
    }
}
