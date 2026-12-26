using System;
using System.Runtime.InteropServices;

namespace Py
{
    public enum JointType : byte
    {
        BallSocket,
        Distance,
        Hinge,
        Fixed,
        Prismatic,
        Dof,
        Grab
    }

    public static class JointLocks
    {
        public const byte LinearX = 1;
        public const byte LinearY = 2;
        public const byte LinearZ = 4;
        public const byte AngularX = 8;
        public const byte AngularY = 16;
        public const byte AngularZ = 32;
        public const byte Linear = LinearX | LinearY | LinearZ;
        public const byte Angular = AngularX | AngularY | AngularZ;
        public const byte All = Linear | Angular;
        public const byte Planar = LinearZ | AngularX | AngularY;
    }

    [Serializable]
    [StructLayout(LayoutKind.Explicit, Size = 28)]
    public struct JointDrive
    {
        [FieldOffset(0)] public Q Target;
        [FieldOffset(0)] public float TargetPosition;
        [FieldOffset(16)] public float Stiffness;
        [FieldOffset(20)] public float Damping;
        [FieldOffset(24)] public float MaxTorque;
        [FieldOffset(24)] public float MaxForce;
    }

    [Serializable]
    public struct Joint
    {
        public JointType Type;
        public byte Enabled;
        public byte Broken;
        public byte EnableLimit;
        public byte EnableMotor;
        public byte EnableDrive;
        public byte Locks;
        internal byte Arc;
        public int BodyA;
        public int BodyB;
        public Pose FrameA;
        public Pose FrameB;
        public float MinDistance;
        public float MaxDistance;
        public float LowerAngle;
        public float UpperAngle;
        public float MotorSpeed;
        public float MaxMotorTorque;
        public float BreakImpulse;
        public JointDrive Drive;
        public V3 LinearImpulse;
        public V3 AngularImpulse;
        public float AxialImpulse;
        public float LowerImpulse;
        public float UpperImpulse;
        public float MotorImpulse;
        public float StepImpulse;

        public const int World = -1;

        internal float SeamSine { readonly get => MinDistance; set => MinDistance = value; }
        internal float SeamCosine { readonly get => MaxDistance; set => MaxDistance = value; }

        internal readonly float GrabStiffness => MinDistance;
        internal readonly float GrabDamping => MaxDistance;
        internal readonly float GrabMaxForce => MaxMotorTorque;

        static Joint Make(JointType type, int bodyA, int bodyB, Pose frameA, Pose frameB) => new Joint
        {
            Type = type,
            Enabled = 1,
            BodyA = bodyA,
            BodyB = bodyB,
            FrameA = frameA,
            FrameB = frameB
        };

        public static Joint Ball(int bodyA, V3 anchorA, int bodyB, V3 anchorB) =>
            Make(JointType.BallSocket, bodyA, bodyB, new Pose(Q.Identity, anchorA), new Pose(Q.Identity, anchorB));

        public static Joint Grab(int bodyA, V3 anchorA, int bodyB, V3 target, float stiffness, float damping, float maxForce,
            JointDrive angular = default)
        {
            var j = Make(JointType.Grab, bodyA, bodyB, new Pose(Q.Identity, anchorA), new Pose(Q.Identity, target));
            j.MinDistance = M.Max(0f, stiffness);
            j.MaxDistance = M.Max(0f, damping);
            j.MaxMotorTorque = M.Max(0f, maxForce);
            if (angular.MaxTorque > 0f && (angular.Stiffness > 0f || angular.Damping > 0f))
            {
                j.EnableDrive = 1;
                angular.Stiffness = M.Max(0f, angular.Stiffness);
                angular.Damping = M.Max(0f, angular.Damping);
                angular.Target = M.Normalize(angular.Target);
                j.Drive = angular;
            }
            return j;
        }

        public static Joint Distance(int bodyA, V3 anchorA, int bodyB, V3 anchorB, float minDistance, float maxDistance)
        {
            var j = Make(JointType.Distance, bodyA, bodyB, new Pose(Q.Identity, anchorA), new Pose(Q.Identity, anchorB));
            j.MinDistance = minDistance;
            j.MaxDistance = maxDistance;
            return j;
        }

        public static Joint Rope(int bodyA, V3 anchorA, int bodyB, V3 anchorB, float maxLength) => Distance(bodyA, anchorA, bodyB, anchorB, 0f, maxLength);

        public static Joint Hinge(int bodyA, Pose frameA, int bodyB, Pose frameB) => Make(JointType.Hinge, bodyA, bodyB, frameA, frameB);

        public static Joint Hinge(int bodyA, Pose frameA, int bodyB, Pose frameB, float lowerAngle, float upperAngle)
        {
            var j = Make(JointType.Hinge, bodyA, bodyB, frameA, frameB);
            j.EnableLimit = 1;
            j.LowerAngle = lowerAngle;
            j.UpperAngle = upperAngle;
            return j;
        }

        public static Joint ConeTwist(int bodyA, Pose frameA, int bodyB, Pose frameB, float swingAngle, float twistLower, float twistUpper) =>
            ConeTwist(bodyA, frameA, bodyB, frameB, swingAngle, swingAngle, twistLower, twistUpper);

        public static Joint ConeTwist(int bodyA, Pose frameA, int bodyB, Pose frameB, float swingY, float swingZ, float twistLower, float twistUpper)
        {
            var j = Make(JointType.BallSocket, bodyA, bodyB, frameA, frameB);
            j.EnableLimit = 1;
            j.MinDistance = swingY;
            j.MaxDistance = swingZ;
            j.LowerAngle = twistLower;
            j.UpperAngle = twistUpper;
            return j;
        }

        public static V3 SwingTwist(Q frameA, Q frameB)
        {
            var r = M.Conjugate(frameA) * frameB;
            if (r.w < 0f) r = new Q(-r.x, -r.y, -r.z, -r.w);
            float ly = 2f * (r.x * r.y + r.w * r.z);
            float lz = 2f * (r.x * r.z - r.w * r.y);
            float lx = 1f - 2f * (r.y * r.y + r.z * r.z);
            float s = MathF.Sqrt(ly * ly + lz * lz);
            float twist = 2f * M.Atan2(r.x, r.w);
            if (s <= 1e-6f) return new V3(twist, 0f, 0f);
            float k = M.Atan2(s, lx) / s;
            return new V3(twist, -lz * k, ly * k);
        }

        public static Joint Servo(int bodyA, Pose frameA, int bodyB, Pose frameB, float targetAngle, float stiffness, float damping, float maxTorque)
        {
            var j = Make(JointType.Hinge, bodyA, bodyB, frameA, frameB);
            j.EnableDrive = 1;
            j.Drive.TargetPosition = targetAngle;
            j.Drive.Stiffness = stiffness;
            j.Drive.Damping = damping;
            j.Drive.MaxTorque = maxTorque;
            return j;
        }

        public static Joint Dof(int bodyA, Pose frameA, int bodyB, Pose frameB, byte locks)
        {
            var j = Make(JointType.Dof, bodyA, bodyB, frameA, frameB);
            j.Locks = locks;
            return j;
        }

        public static Joint Fixed(int bodyA, Pose frameA, int bodyB, Pose frameB) => Make(JointType.Fixed, bodyA, bodyB, frameA, frameB);

        public static Joint Prismatic(int bodyA, Pose frameA, int bodyB, Pose frameB) => Make(JointType.Prismatic, bodyA, bodyB, frameA, frameB);

        public static Joint Prismatic(int bodyA, Pose frameA, int bodyB, Pose frameB, float lower, float upper)
        {
            var j = Make(JointType.Prismatic, bodyA, bodyB, frameA, frameB);
            j.EnableLimit = 1;
            j.MinDistance = lower;
            j.MaxDistance = upper;
            return j;
        }
    }

    [Serializable]
    public struct SolverSettings
    {
        public float ContactHertz;
        public float ContactDampingRatio;
        public float JointHertz;
        public float JointDampingRatio;
        public float MaxPushoutVelocity;
        public float RestitutionThreshold;
        public float TouchDistance;
        public float SleepVelocity;
        public float SleepTime;
        public float PersistentDistance;
        public float PersistentAngle;
        public int PersistentFrames;
        public bool DisablePersistentContacts;

        public bool PersistentContacts
        {
            readonly get => !DisablePersistentContacts;
            set => DisablePersistentContacts = !value;
        }

        public readonly float ContactHertzOr => ContactHertz > 0f ? ContactHertz : 30f;
        public readonly float ContactDampingOr => ContactDampingRatio > 0f ? ContactDampingRatio : 10f;
        public readonly float JointHertzOr => JointHertz > 0f ? JointHertz : 120f;
        public readonly float JointDampingOr => JointDampingRatio > 0f ? JointDampingRatio : 2f;
        public readonly float PushoutOr => MaxPushoutVelocity > 0f ? MaxPushoutVelocity : 3f;
        public readonly float RestitutionThresholdOr => RestitutionThreshold > 0f ? RestitutionThreshold : 1f;
        public readonly float TouchDistanceOr => TouchDistance > 0f ? TouchDistance : 0.005f;
        public readonly float SleepVelocityOr => SleepVelocity > 0f ? SleepVelocity : 0.05f;
        public readonly float SleepTimeOr => SleepTime > 0f ? SleepTime : 0.5f;
        public readonly bool SleepEnabled => SleepVelocity >= 0f;
        public readonly float PersistentDistanceOr => PersistentDistance > 0f ? PersistentDistance : 0.001f;
        public readonly float PersistentAngleOr => PersistentAngle > 0f ? PersistentAngle : 0.001f;
        public readonly int PersistentFramesOr => PersistentFrames > 0 ? PersistentFrames : 32;
        internal readonly bool PersistentSet => !DisablePersistentContacts || PersistentDistance != 0f || PersistentAngle != 0f || PersistentFrames != 0;
    }

    public static class ContactKind
    {
        public const byte Enter = 0;
        public const byte Stay = 1;
        public const byte Leave = 2;
    }

    [Serializable]
    public struct ContactEvent
    {
        public int BodyA;
        public int BodyB;
        public byte Kind;
        public byte IsTrigger;
        public ushort ColliderKeyA;
        public V3 Point;
        public V3 Normal;
        public float Impulse;
    }
}
