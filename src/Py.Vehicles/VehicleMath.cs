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
