using System;
using System.Runtime.CompilerServices;

namespace Py.Vehicles
{
    public static class VehicleMath
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 Rotate(this Q q, V3 v) => q * v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 InverseRotate(this Q q, V3 v) => M.Conjugate(q) * v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q AroundY(float angle) => M.AxisAngle(V3.Up, angle);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q TurnY(Q a, float angle)
        {
            M.SinCos(angle * 0.5f, out float s, out float c);
            return new Q(a.x * c - a.z * s, a.w * s + a.y * c, a.x * s + a.z * c, a.w * c - a.y * s);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Basis(Q q, out V3 right, out V3 up, out V3 forward)
        {
            float x = q.x;
            float y = q.y;
            float z = q.z;
            float w = q.w;
            float x2 = x * 2f;
            float y2 = y * 2f;
            float z2 = z * 2f;
            float ry = z2;
            float rz = -y2;
            right = new V3(1f + (y * rz - z * ry), ry * w - x * rz, rz * w + x * ry);
            float ux = -z2;
            float uz = x2;
            up = new V3(ux * w + y * uz, 1f + (z * ux - x * uz), uz * w - y * ux);
            float fx = y2;
            float fy = -x2;
            forward = new V3(fx * w - z * fy, fy * w + z * fx, 1f + (x * fy - y * fx));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float StepTowards(float current, float target, float step)
        {
            step = MathF.Abs(step);
            float difference = target - current;
            if (difference > step)
            {
                return current + step;
            }

            if (difference < -step)
            {
                return current - step;
            }

            return target;
        }
    }
}
