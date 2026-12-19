using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct RagdollBone
    {
        public int Parent;
        public Pose Local;
        public Q Cone;
        public float Length;
        public float Radius;
        public float Mass;
        public float SwingY;
        public float SwingZ;
        public float TwistLower;
        public float TwistUpper;
        public float AngularDamping;
    }

    public static unsafe class Ragdoll
    {
        public const int HumanoidBones = 12;
        public const int Pelvis = 0;
        public const int Spine = 1;
        public const int Chest = 2;
        public const int Head = 3;
        public const int UpperArmL = 4;
        public const int LowerArmL = 5;
        public const int UpperArmR = 6;
        public const int LowerArmR = 7;
        public const int UpperLegL = 8;
        public const int LowerLegL = 9;
        public const int UpperLegR = 10;
        public const int LowerLegR = 11;

        const float Half = 0.707106781186548f;

        public static void Humanoid(float height, float mass, Span<RagdollBone> bones)
        {
            var up = new Q(0f, 0f, Half, Half);
            var left = new Q(0f, 0f, 1f, 0f);
            var down = new Q(0f, 0f, -Half, Half);
            var right = Q.Identity;
            var y = new V3(0f, 1f, 0f);
            var elbow = M.AxisAngle(y, -1f);
            var hip = M.AxisAngle(y, -0.4f);
            var knee = M.AxisAngle(y, 1.05f);
            float h = height, m = mass;
            Bone(bones, Pelvis, -1, up, new V3(0f, 0.50f, 0f) * h, 0.10f * h, 0.07f * h, 0.15f * m, Q.Identity, 0f, 0f, 0f, 0f);
            Bone(bones, Spine, Pelvis, up, new V3(0f, 0.60f, 0f) * h, 0.12f * h, 0.065f * h, 0.15f * m, Q.Identity, 0.4f, 0.3f, -0.35f, 0.35f);
            Bone(bones, Chest, Spine, up, new V3(0f, 0.72f, 0f) * h, 0.10f * h, 0.075f * h, 0.21f * m, Q.Identity, 0.3f, 0.25f, -0.3f, 0.3f);
            Bone(bones, Head, Chest, up, new V3(0f, 0.82f, 0f) * h, 0.14f * h, 0.055f * h, 0.08f * m, Q.Identity, 0.6f, 0.4f, -0.8f, 0.8f);
            Bone(bones, UpperArmL, Chest, left, new V3(-0.10f, 0.79f, 0f) * h, 0.16f * h, 0.03f * h, 0.03f * m, Q.Identity, 1.2f, 1.2f, -1f, 1f);
            Bone(bones, LowerArmL, UpperArmL, left, new V3(-0.26f, 0.79f, 0f) * h, 0.20f * h, 0.025f * h, 0.025f * m, elbow, 1.05f, 0.15f, -0.9f, 0.9f);
            Bone(bones, UpperArmR, Chest, right, new V3(0.10f, 0.79f, 0f) * h, 0.16f * h, 0.03f * h, 0.03f * m, Q.Identity, 1.2f, 1.2f, -1f, 1f);
            Bone(bones, LowerArmR, UpperArmR, right, new V3(0.26f, 0.79f, 0f) * h, 0.20f * h, 0.025f * h, 0.025f * m, elbow, 1.05f, 0.15f, -0.9f, 0.9f);
            Bone(bones, UpperLegL, Pelvis, down, new V3(-0.055f, 0.50f, 0f) * h, 0.24f * h, 0.045f * h, 0.10f * m, hip, 1f, 0.6f, -0.5f, 0.5f);
            Bone(bones, LowerLegL, UpperLegL, down, new V3(-0.055f, 0.26f, 0f) * h, 0.25f * h, 0.035f * h, 0.05f * m, knee, 1.1f, 0.1f, -0.2f, 0.2f);
            Bone(bones, UpperLegR, Pelvis, down, new V3(0.055f, 0.50f, 0f) * h, 0.24f * h, 0.045f * h, 0.10f * m, hip, 1f, 0.6f, -0.5f, 0.5f);
            Bone(bones, LowerLegR, UpperLegR, down, new V3(0.055f, 0.26f, 0f) * h, 0.25f * h, 0.035f * h, 0.05f * m, knee, 1.1f, 0.1f, -0.2f, 0.2f);
            for (int i = HumanoidBones - 1; i > 0; i--)
            {
                ref var b = ref bones[i];
                b.Local = bones[b.Parent].Local.Inverse() * b.Local;
            }
        }

        static void Bone(Span<RagdollBone> bones, int i, int parent, Q rot, V3 pos, float length, float radius, float mass, Q cone, float swingY, float swingZ, float twistLower, float twistUpper)
        {
            bones[i] = new RagdollBone
            {
                Parent = parent,
                Local = new Pose(rot, pos),
                Cone = cone,
                Length = length,
                Radius = radius,
                Mass = mass,
                SwingY = swingY,
                SwingZ = swingZ,
                TwistLower = twistLower,
                TwistUpper = twistUpper,
                AngularDamping = 0.3f
            };
        }

        public static void AddShapes(ref ShapeStore shapes, ReadOnlySpan<RagdollBone> bones, Span<int> shapeIds)
        {
            for (int i = 0; i < bones.Length; i++)
            {
                float l = bones[i].Length, r = bones[i].Radius;
                shapeIds[i] = l > 2f * r
                    ? shapes.AddCapsule(new V3(r, 0f, 0f), new V3(l - r, 0f, 0f), r)
                    : shapes.AddSphere(new V3(0.5f * l, 0f, 0f), r);
            }
        }

        [SkipLocalsInit]
        public static void BindPose(ReadOnlySpan<RagdollBone> bones, Pose root, Span<Pose> world)
        {
            for (int i = 0; i < bones.Length; i++)
            {
                int p = bones[i].Parent;
                world[i] = (p < 0 ? root : world[p]) * bones[i].Local;
            }
        }

        public static void Create(ref World w, ReadOnlySpan<RagdollBone> bones, ReadOnlySpan<int> shapes, ReadOnlySpan<Pose> pose, Filter filter, Span<int> bodies, Span<int> joints)
        {
            for (int i = 0; i < bones.Length; i++)
            {
                bodies[i] = w.AddDynamic(shapes[i], pose[i], bones[i].Mass, filter);
                w.MotionRef(bodies[i]).AngularDamping = bones[i].AngularDamping;
            }
            for (int i = 0; i < bones.Length; i++)
            {
                ref readonly var b = ref bones[i];
                joints[i] = b.Parent < 0
                    ? -1
                    : w.AddJoint(Joint.ConeTwist(bodies[b.Parent], new Pose(b.Local.rot * b.Cone, b.Local.pos), bodies[i], Pose.Identity, b.SwingY, b.SwingZ, b.TwistLower, b.TwistUpper));
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Handoff(in Pose previous, in Pose current, in Pose com, float invDt, out V3 linear, out V3 angular)
        {
            linear = (current.Apply(com.pos) - previous.Apply(com.pos)) * invDt;
            angular = M.Conjugate(current.rot * com.rot) * (M.AngularDelta(previous.rot, current.rot) * invDt);
        }

        public static void SetPoses(ref World w, ReadOnlySpan<int> bodies, ReadOnlySpan<Pose> previous, ReadOnlySpan<Pose> current, float dt)
        {
            float invDt = dt > 0f ? 1f / dt : 0f;
            for (int i = 0; i < bodies.Length; i++)
            {
                int id = bodies[i];
                w.Wake(id);
                w.BodyRef(id).Pose = current[i];
                ref var m = ref w.MotionRef(id);
                Handoff(previous[i], current[i], m.CenterOfMass, invDt, out m.Linear, out m.Angular);
            }
        }

        public static void GetPoses(in World w, ReadOnlySpan<int> bodies, Span<Pose> poses)
        {
            var b = w.Bodies.Ptr;
            for (int i = 0; i < bodies.Length; i++) poses[i] = b[bodies[i]].Pose;
        }
    }
}
