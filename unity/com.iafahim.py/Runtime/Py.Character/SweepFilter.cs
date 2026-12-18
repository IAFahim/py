using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    internal struct RoundSegment
    {
        public V3 Center;
        public V3 Half;
        public float Radius;
        public float Scale;
    }

    internal static class SweepFilter
    {
        const float Slack = 1e-3f;
        const float RelativeSlack = 1e-6f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsRound(ShapeType type) => type == ShapeType.Capsule || type == ShapeType.Sphere;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RoundSegment From(in Shape shape, in Pose pose)
        {
            var a = pose.Apply(shape.A);
            var b = shape.Type == ShapeType.Capsule ? pose.Apply(shape.B) : a;
            var c = (a + b) * 0.5f;
            return new RoundSegment
            {
                Center = c,
                Half = (b - a) * 0.5f,
                Radius = shape.Radius,
                Scale = MathF.Abs(c.x) + MathF.Abs(c.y) + MathF.Abs(c.z) + MathF.Abs(b.x - a.x) + MathF.Abs(b.y - a.y) + MathF.Abs(b.z - a.z),
            };
        }

        public static bool MayHit(in RoundSegment moving, in V3 translation, in RoundSegment target)
        {
            var w = target.Center - moving.Center;
            var t = translation;
            var h = moving.Half;
            var axis = target.Half;
            float axisSq = M.Dot(axis, axis);
            if (axisSq > 0f)
            {
                float k = 1f / axisSq;
                w -= axis * (M.Dot(w, axis) * k);
                t -= axis * (M.Dot(t, axis) * k);
                h -= axis * (M.Dot(h, axis) * k);
            }
            float tt = M.Dot(t, t);
            float s = tt > 0f ? M.Clamp(M.Dot(w, t) / tt, 0f, 1f) : 0f;
            var d = w - t * s;
            float reach = moving.Radius + target.Radius + Slack + RelativeSlack * (moving.Scale + target.Scale + MathF.Abs(translation.x) + MathF.Abs(translation.y) + MathF.Abs(translation.z));
            float limit = reach + MathF.Sqrt(M.Dot(h, h));
            return M.Dot(d, d) <= limit * limit;
        }
    }
}
