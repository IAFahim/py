using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public static class Attach
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose At(in Pose bone, in Pose local) => bone * local;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose Offset(in Pose bone, in Pose world) => bone.Inverse() * world;

        public static void Velocity(in Pose from, in Pose to, V3 centerOfMass, float dt, out V3 linear, out V3 angular)
        {
            float inv = dt > 0f ? 1f / dt : 0f;
            linear = (to.Apply(centerOfMass) - from.Apply(centerOfMass)) * inv;
            angular = M.AngularDelta(from.rot, to.rot) * inv;
        }

        public static float Reach(in Aabb local, V3 center)
        {
            var a = local.min - center;
            var b = local.max - center;
            var e = new V3(MathF.Max(MathF.Abs(a.x), MathF.Abs(b.x)), MathF.Max(MathF.Abs(a.y), MathF.Abs(b.y)), MathF.Max(MathF.Abs(a.z), MathF.Abs(b.z)));
            return M.Length(e);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 PointVelocity(V3 linear, V3 angular, V3 center, V3 point) => linear + M.Cross(angular, point - center);
    }

    public unsafe partial struct World
    {
        public void Follow(int body, in Pose target, float dt)
        {
            ref var b = ref Bodies.Ptr[body];
            ref var m = ref Motions.Ptr[body];
            Attach.Velocity(b.Pose, target, m.CenterOfMass.pos, dt, out var linear, out var angular);
            m.Linear = linear;
            m.Angular = M.Conjugate(b.Pose.rot * m.CenterOfMass.rot) * angular;
            if (m.AngularExpansion == 0f) m.AngularExpansion = Attach.Reach(Shapes.Shapes.Ptr[b.Shape].LocalBounds, m.CenterOfMass.pos);
            if ((b.Flags & BodyFlags.Sleeping) != 0) Wake(body);
        }

        public readonly V3 VelocityAt(int body, V3 point)
        {
            ref var b = ref Bodies.Ptr[body];
            ref var m = ref Motions.Ptr[body];
            var angular = (b.Pose.rot * m.CenterOfMass.rot) * m.Angular;
            return Attach.PointVelocity(m.Linear, angular, b.Pose.Apply(m.CenterOfMass.pos), point);
        }
    }
}
