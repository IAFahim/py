using System.Runtime.CompilerServices;

namespace Py.Character
{
    public static class BodyMath
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 WorldCenterOfMass(in Pose xf, in BodyMass m) => xf.Apply(m.Frame.pos);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q InertiaRotation(in Pose xf, in BodyMass m) => xf.rot * m.Frame.rot;

        public static V3 PointVelocity(in BodyVelocity v, in BodyMass m, in Pose xf, V3 point)
        {
            var w = InertiaRotation(xf, m) * v.Angular;
            return v.Linear + M.Cross(w, point - WorldCenterOfMass(xf, m));
        }

        public static void ApplyImpulse(ref BodyVelocity v, in BodyMass m, in Pose xf, V3 impulse, V3 point)
        {
            v.Linear += impulse * m.InvMass;
            var local = M.Conjugate(InertiaRotation(xf, m)) * M.Cross(point - WorldCenterOfMass(xf, m), impulse);
            v.Angular += m.InvInertia * local;
        }

        public static void SolveCollisionImpulses(in BodyVelocity velA, in BodyVelocity velB, in BodyMass massA, in BodyMass massB, in Pose xfA, in Pose xfB, V3 point, V3 normalBtoA, out V3 impulseOnA, out V3 impulseOnB)
        {
            impulseOnA = default;
            impulseOnB = default;
            var va = PointVelocity(velA, massA, xfA, point);
            var vb = PointVelocity(velB, massB, xfB, point);
            float s = M.Dot(vb - va, normalBtoA);
            if (s <= 0f) return;
            var ra = point - WorldCenterOfMass(xfA, massA);
            var rb = point - WorldCenterOfMass(xfB, massB);
            var angA = M.Conjugate(InertiaRotation(xfA, massA)) * M.Cross(ra, normalBtoA);
            var angB = M.Conjugate(InertiaRotation(xfB, massB)) * M.Cross(normalBtoA, rb);
            float invEff = M.Dot(angA * angA, massA.InvInertia) + M.Dot(angB * angB, massB.InvInertia) + massA.InvMass + massB.InvMass;
            if (invEff <= 0f) return;
            var impulse = -normalBtoA * (s / invEff);
            impulseOnA = -impulse;
            impulseOnB = impulse;
        }

        public static unsafe bool HasVelocityAndMass(in World world, int body)
        {
            if ((uint)body >= (uint)world.Bodies.Length) return false;
            ref var b = ref world.Bodies.Ptr[body];
            return b.IsAlive && b.IsDynamic;
        }

        public static unsafe bool IsDynamic(in World world, int body)
        {
            if ((uint)body >= (uint)world.Bodies.Length) return false;
            ref var b = ref world.Bodies.Ptr[body];
            return b.IsAlive && b.IsDynamic && (b.Flags & BodyFlags.Kinematic) == 0 && world.Motions.Ptr[body].InvMass > 0f;
        }

        public static unsafe bool GetBodyComponents(in World world, int body, out Pose xf, out BodyVelocity velocity, out BodyMass mass)
        {
            xf = Pose.Identity;
            velocity = default;
            mass = default;
            mass.Frame = Pose.Identity;
            if (!HasVelocityAndMass(world, body)) return false;
            ref var b = ref world.Bodies.Ptr[body];
            ref var m = ref world.Motions.Ptr[body];
            xf = b.Pose;
            velocity.Linear = m.Linear;
            velocity.Angular = m.Angular;
            mass.Frame = m.CenterOfMass;
            mass.InvMass = m.InvMass;
            mass.InvInertia = m.InvInertia;
            return true;
        }

        public static unsafe V3 BodyPointVelocity(in World world, int body, V3 point)
        {
            if (!GetBodyComponents(world, body, out var xf, out var v, out var m)) return default;
            return PointVelocity(v, m, xf, point);
        }

        public static bool IsCollidable(in Material material) => material.Response == CollisionResponse.Collide || material.Response == CollisionResponse.CollideRaiseEvents;

        public static bool HasPhysicsTag(byte tags, byte tag) => (tags & tag) == tag;
    }
}
