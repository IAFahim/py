using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py.Vehicles
{
    [StructLayout(LayoutKind.Sequential)]
    public struct VehicleBody
    {
        public V3 Position;
        public Q Rotation;
        public V3 LinearVelocity;
        public V3 AngularVelocity;
        public V3 CenterOfMass;
        public Q InertiaRotation;
        public V3 InverseInertia;
        public float InverseMass;

        public readonly V3 WorldCenterOfMass
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Position + Rotation.Rotate(CenterOfMass);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 PointVelocity(V3 worldPoint, V3 worldCenterOfMass) =>
            LinearVelocity + M.Cross(AngularVelocity, worldPoint - worldCenterOfMass);

        public readonly Q InertiaFrame
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Rotation * InertiaRotation;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 MultiplyInverseInertia(V3 worldVector) => MultiplyInverseInertia(InertiaFrame, worldVector);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly V3 MultiplyInverseInertia(Q inertiaFrame, V3 worldVector)
        {
            V3 local = inertiaFrame.InverseRotate(worldVector);
            return inertiaFrame.Rotate(local * InverseInertia);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void ApplyLinearImpulse(V3 impulse)
        {
            LinearVelocity += impulse * InverseMass;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void ApplyAngularImpulse(V3 worldAngularImpulse)
        {
            AngularVelocity += MultiplyInverseInertia(worldAngularImpulse);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void ApplyAngularImpulse(Q inertiaFrame, V3 worldAngularImpulse)
        {
            AngularVelocity += MultiplyInverseInertia(inertiaFrame, worldAngularImpulse);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void ApplyImpulse(V3 impulse, V3 worldPoint, V3 worldCenterOfMass)
        {
            ApplyLinearImpulse(impulse);
            ApplyAngularImpulse(M.Cross(worldPoint - worldCenterOfMass, impulse));
        }

        public readonly float EffectiveMass(V3 direction, V3 worldPoint, V3 worldCenterOfMass) =>
            EffectiveMass(InertiaFrame, direction, worldPoint, worldCenterOfMass);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float EffectiveMass(Q inertiaFrame, V3 direction, V3 worldPoint, V3 worldCenterOfMass)
        {
            V3 arm = M.Cross(worldPoint - worldCenterOfMass, direction);
            float inverse = InverseMass + M.Dot(arm, MultiplyInverseInertia(inertiaFrame, arm));
            return inverse > 0f ? 1f / inverse : 0f;
        }

        public static VehicleBody Load(in Pose pose, in Motion motion)
        {
            VehicleBody body = default;
            body.LoadFrom(pose, motion);
            return body;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal void LoadFrom(in Pose pose, in Motion motion)
        {
            Position = pose.pos;
            Rotation = pose.rot;
            LinearVelocity = motion.Linear;
            AngularVelocity = (pose.rot * motion.CenterOfMass.rot) * motion.Angular;
            CenterOfMass = motion.CenterOfMass.pos;
            InertiaRotation = motion.CenterOfMass.rot;
            InverseInertia = motion.InvInertia;
            InverseMass = motion.InvMass;
        }

        public readonly void Store(ref Motion motion)
        {
            motion.Linear = LinearVelocity;
            motion.Angular = M.Conjugate(Rotation * InertiaRotation) * AngularVelocity;
        }

        public static VehicleBody FromBox(V3 position, Q rotation, float mass, V3 size, V3 centerOfMass)
        {
            float m = mass / 12f;
            V3 inertia = new V3(
                m * (size.y * size.y + size.z * size.z),
                m * (size.x * size.x + size.z * size.z),
                m * (size.x * size.x + size.y * size.y));
            return new VehicleBody
            {
                Position = position,
                Rotation = rotation,
                CenterOfMass = centerOfMass,
                InertiaRotation = Q.Identity,
                InverseInertia = new V3(1f / inertia.x, 1f / inertia.y, 1f / inertia.z),
                InverseMass = 1f / mass,
            };
        }
    }
}
