using System;

namespace Py
{
    [Flags]
    public enum BodyFlags : ushort
    {
        None = 0,
        Alive = 1,
        Dynamic = 2,
        Kinematic = 4,
        Character = 8,
        Vehicle = 16,
        Sleeping = 32,
        ReportContacts = 64,
        ReportTriggers = 128,
        Bullet = 256
    }

    [Serializable]
    public struct Body
    {
        public Pose Pose;
        public int Shape;
        public Filter Filter;
        public Filter BaseFilter;
        public uint Mode;
        public uint BaseMode;
        public ushort Material;
        public BodyFlags Flags;
        public float MaxAngularSpeed;
        public ulong User;

        public readonly bool IsDynamic => (Flags & BodyFlags.Dynamic) != 0;
        public readonly bool IsAlive => (Flags & BodyFlags.Alive) != 0;
    }

    [Serializable]
    public struct Motion
    {
        public V3 Linear;
        public V3 Angular;
        public Pose CenterOfMass;
        public V3 InvInertia;
        public float InvMass;
        public float LinearDamping;
        public float AngularDamping;
        public float GravityFactor;
        public float AngularExpansion;
        public float MaxLinearSpeed;
        public int SleepTicks;
        public int SleepIsland;

        public static Motion Kinematic => new Motion
        {
            CenterOfMass = Pose.Identity,
            GravityFactor = 0f,
            MaxLinearSpeed = float.MaxValue
        };

        public static Motion FromMass(in MassProperties mp, float mass)
        {
            float invMass = mass > 0f ? 1f / mass : 0f;
            var it = mp.InertiaTensor * mass;
            return new Motion
            {
                CenterOfMass = mp.InertiaFrame,
                InvMass = invMass,
                InvInertia = new V3(it.x > 0f ? 1f / it.x : 0f, it.y > 0f ? 1f / it.y : 0f, it.z > 0f ? 1f / it.z : 0f),
                LinearDamping = 0.01f,
                AngularDamping = 0.05f,
                GravityFactor = 1f,
                AngularExpansion = mp.AngularExpansion,
                MaxLinearSpeed = float.MaxValue
            };
        }
    }

    [Serializable]
    public struct ModeSpan
    {
        public int Body;
        public long StartTick;
        public long EndTick;
        public Filter Filter;
        public uint SetMode;
        public uint ClearMode;
        public byte ReplaceFilter;
    }

    public static class Modes
    {
        public const uint NoGravity = 1u;
        public const uint NoCollide = 2u;
        public const uint NoQuery = 4u;
        public const uint Frozen = 8u;
        public const uint ZoneGravity = 16u;
        public const uint User0 = 1u << 16;
    }
}
