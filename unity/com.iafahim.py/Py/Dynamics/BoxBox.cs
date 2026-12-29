using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe partial class Contacts
    {
        [SkipLocalsInit]
        public static bool BoxPair(in Convex ca, in Convex cb, float margin, out Manifold m)
        {
            m = default;
            var ra = M3.FromQ(ca.Rot);
            var rb = M3.FromQ(cb.Rot);
            var ha = ca.Half;
            var hb = cb.Half;
            var t = ca.P0 - cb.P0;
            float rr = ca.Radius + cb.Radius;
            var r = stackalloc float[9];
            var ar = stackalloc float[9];
            var aAxes = stackalloc V3[3];
            var bAxes = stackalloc V3[3];
            aAxes[0] = ra.c0;
            aAxes[1] = ra.c1;
            aAxes[2] = ra.c2;
            bAxes[0] = rb.c0;
            bAxes[1] = rb.c1;
            bAxes[2] = rb.c2;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                {
                    float v = M.Dot(aAxes[i], bAxes[j]);
                    r[i * 3 + j] = v;
                    ar[i * 3 + j] = MathF.Abs(v) + 1e-6f;
                }
            float bestFace = -float.MaxValue;
            int faceAxis = -1;
            for (int i = 0; i < 3; i++)
            {
                float proj = ha[i] + hb.x * ar[i * 3] + hb.y * ar[i * 3 + 1] + hb.z * ar[i * 3 + 2];
                float s = MathF.Abs(M.Dot(t, aAxes[i])) - proj - rr;
                if (s > margin) return false;
                if (s > bestFace + 1e-4f)
                {
                    bestFace = s;
                    faceAxis = i;
                }
            }
            for (int j = 0; j < 3; j++)
            {
                float proj = hb[j] + ha.x * ar[j] + ha.y * ar[3 + j] + ha.z * ar[6 + j];
                float s = MathF.Abs(M.Dot(t, bAxes[j])) - proj - rr;
                if (s > margin) return false;
                if (s >= bestFace - 1e-4f)
                {
                    bestFace = s;
                    faceAxis = 3 + j;
                }
            }
            float bestEdge = -float.MaxValue;
            int edgeA = -1, edgeB = -1;
            var edgeN = default(V3);
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    var l = M.Cross(aAxes[i], bAxes[j]);
                    float ll = M.LengthSq(l);
                    if (ll < 1e-6f) continue;
                    float inv = 1f / MathF.Sqrt(ll);
                    l = l * inv;
                    int i1 = i == 2 ? 0 : i + 1, i2 = i == 0 ? 2 : i - 1;
                    int j1 = j == 2 ? 0 : j + 1, j2 = j == 0 ? 2 : j - 1;
                    float pa = (ha[i1] * ar[i2 * 3 + j] + ha[i2] * ar[i1 * 3 + j]) * inv;
                    float pb = (hb[j1] * ar[i * 3 + j2] + hb[j2] * ar[i * 3 + j1]) * inv;
                    float s = MathF.Abs(M.Dot(t, l)) - pa - pb - rr;
                    if (s > margin) return false;
                    if (s > bestEdge)
                    {
                        bestEdge = s;
                        edgeA = i;
                        edgeB = j;
                        edgeN = l;
                    }
                }
            }
            if (edgeA >= 0 && bestEdge > bestFace + 0.005f)
            {
                var n = M.Dot(t, edgeN) < 0f ? -edgeN : edgeN;
                var la = M.Conjugate(ca.Rot) * -n;
                var lb = M.Conjugate(cb.Rot) * n;
                var pa = new V3(la.x >= 0f ? ha.x : -ha.x, la.y >= 0f ? ha.y : -ha.y, la.z >= 0f ? ha.z : -ha.z);
                var pb = new V3(lb.x >= 0f ? hb.x : -hb.x, lb.y >= 0f ? hb.y : -hb.y, lb.z >= 0f ? hb.z : -hb.z);
                var a0 = pa;
                var a1 = pa;
                a0[edgeA] = -ha[edgeA];
                a1[edgeA] = ha[edgeA];
                var b0 = pb;
                var b1 = pb;
                b0[edgeB] = -hb[edgeB];
                b1[edgeB] = hb[edgeB];
                Gjk.SegmentSegment(ca.P0 + ca.Rot * a0, ca.P0 + ca.Rot * a1, cb.P0 + cb.Rot * b0, cb.P0 + cb.Rot * b1, out _, out _, out var ea, out var eb);
                float dist = M.Dot(ea - eb, n) - rr;
                if (dist > margin) return false;
                m.Normal = n;
                m.Count = 1;
                m.P0 = new ContactPoint { Position = eb + n * cb.Radius, Distance = dist, Feature = 0x10000000 | (edgeA << 4) | edgeB };
                return true;
            }
            var refV = stackalloc V3[4];
            var inc = stackalloc V3[4];
            if (faceAxis >= 3)
            {
                var axis = bAxes[faceAxis - 3];
                var nb = M.Dot(t, axis) < 0f ? -axis : axis;
                BoxFace(cb, nb, refV, out var fb, out int idb);
                BoxFace(ca, -fb, inc, out _, out int ida);
                m.Normal = fb;
                Clip(refV, 4, fb, idb, inc, 4, ida, ca.Radius, cb.Radius, margin, false, ref m);
            }
            else
            {
                var axis = aAxes[faceAxis];
                var na = M.Dot(t, axis) > 0f ? -axis : axis;
                BoxFace(ca, na, refV, out var fa, out int ida);
                BoxFace(cb, -fa, inc, out _, out int idb);
                m.Normal = -fa;
                Clip(refV, 4, fa, ida, inc, 4, idb, ca.Radius, cb.Radius, margin, true, ref m);
            }
            return m.Count > 0;
        }
    }
}
