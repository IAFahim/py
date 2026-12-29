using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    internal interface ICastMode
    {
        bool Planar { get; }
    }

    internal struct SweptCasts : ICastMode
    {
        public readonly bool Planar => false;
    }

    internal struct PlanarCasts : ICastMode
    {
        public readonly bool Planar => true;
    }

    internal static class PlanarBoxCast
    {
        const float Tolerance = 1e-4f;
        const float LevelSlack = 1e-3f;
        const float Reach = 256f;

        [MethodImpl(MethodImplOptions.NoInlining)]
        public static int Cast(in V3 a, in V3 b, bool capsule, float ra, in V3 translation, in Shape box, in Pose pose, float maxFraction, out float fraction, out V3 position, out V3 normal)
        {
            fraction = 0f;
            position = default;
            normal = default;
            var rot = pose.rot * box.Orientation;
            var inv = M.Conjugate(rot);
            var center = pose.Apply(box.A);
            float rb = box.Radius;
            var h = box.B - new V3(rb);
            var p0 = inv * (a - center);
            var p1 = capsule ? inv * (b - center) : p0;
            int k = -1;
            float s = 0f;
            for (int i = 0; i < 3; i++)
            {
                float lo = M.Min(p0[i], p1[i]), hi = M.Max(p0[i], p1[i]), hh = h[i];
                if (lo > hh || hi < -hh)
                {
                    if (k >= 0) return -1;
                    k = i;
                    s = lo > hh ? 1f : -1f;
                }
                else if (lo < -hh || hi > hh) return -1;
            }
            if (k < 0) return -1;
            if (M.Max(MathF.Abs(p0[k]), MathF.Abs(p1[k])) + h[k] > Reach) return -1;
            float d0 = s * p0[k] - h[k];
            float d1 = s * p1[k] - h[k];
            if (capsule && MathF.Abs(d0 - d1) < LevelSlack) return -1;
            var low = d1 < d0 ? p1 : p0;
            float gap = M.Min(d0, d1) - ra - rb;
            if (gap <= 2f * Tolerance) return -1;
            var axis = default(V3);
            axis[k] = s;
            var n = rot * axis;
            float closing = -M.Dot(translation, n);
            if (closing <= 1e-12f) return 0;
            float t = (gap - Tolerance * 0.5f) / closing;
            var lt = inv * translation;
            int j0 = k == 0 ? 1 : 0, j1 = k == 2 ? 1 : 2;
            float end = M.Min(t, maxFraction);
            var q = low + lt * end;
            if (MathF.Abs(q[j0]) > h[j0] || MathF.Abs(q[j1]) > h[j1]) return -1;
            if (t > maxFraction) return 0;
            q[k] = s * h[k];
            fraction = t;
            normal = n;
            position = center + rot * q + n * rb;
            return 1;
        }
    }
}
