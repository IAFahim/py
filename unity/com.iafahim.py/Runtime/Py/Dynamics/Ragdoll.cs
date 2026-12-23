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

    [Serializable]
    public struct BoneGains
    {
        public float Stiffness;
        public float Damping;
        public float MaxTorque;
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

        [SkipLocalsInit]
        public static bool DriveJoint(ref Joint joint, Q targetLocal, in BoneGains gains, float strength = 1f)
        {
            if (joint.Type != JointType.BallSocket || joint.Enabled == 0 || joint.Broken != 0) return false;
            strength = M.Clamp(strength, 0f, 1f);
            float torque = gains.MaxTorque * strength;
            float stiffness = M.Max(gains.Stiffness, 0f) * strength;
            float damping = M.Max(gains.Damping, 0f) * strength;
            if (!(torque > 0f && (stiffness > 0f || damping > 0f)))
            {
                if (joint.EnableDrive == 0) return false;
                joint.EnableDrive = 0;
                joint.Drive = default;
                joint.AngularImpulse = default;
                return true;
            }

            var target = M.Conjugate(joint.FrameA.rot) * targetLocal * joint.FrameB.rot;
            if (joint.EnableLimit != 0) target = LimitTarget(joint, target);
            if (M.Dot(target, joint.Drive.Target) < 0f) target = new Q(-target.x, -target.y, -target.z, -target.w);
            if (joint.EnableDrive != 0 && joint.Drive.Target.Equals(target) && joint.Drive.Stiffness == stiffness
                && joint.Drive.Damping == damping && joint.Drive.MaxTorque == torque) return false;

            if (joint.EnableDrive == 0 || joint.Drive.MaxTorque <= 0f || torque < joint.Drive.MaxTorque)
                joint.AngularImpulse = default;
            joint.EnableDrive = 1;
            joint.Drive.Target = target;
            joint.Drive.Stiffness = stiffness;
            joint.Drive.Damping = damping;
            joint.Drive.MaxTorque = torque;
            return true;
        }

        [SkipLocalsInit]
        public static void Drive(ref World w, ReadOnlySpan<int> joints, ReadOnlySpan<Q> targetLocal, ReadOnlySpan<BoneGains> gains, float strength = 1f)
        {
            for (int i = 0; i < joints.Length; i++)
            {
                int id = joints[i];
                if ((uint)id >= (uint)w.Joints.Length) continue;
                ref var joint = ref w.Joints.Ptr[id];
                if (!DriveJoint(ref joint, targetLocal[i], gains[i], strength)) continue;
                w.Wake(joint.BodyA);
                w.Wake(joint.BodyB);
            }
        }

        [SkipLocalsInit]
        public static V3 RootPullDelta(V3 position, V3 velocity, V3 target, float invMass, float dt, float stiffness, float damping, float maxForce)
        {
            if (!(invMass > 0f && dt > 0f && maxForce > 0f)) return V3.Zero;
            float k = M.Max(stiffness, 0f);
            float c = M.Max(damping, 0f) + dt * k;
            var force = ((target - position) * k - velocity * c) * (1f / (1f + invMass * dt * c));
            return M.ClampLength(force, maxForce) * (invMass * dt);
        }

        public static void PullRoot(ref World w, int body, in Pose target, float dt, float stiffness, float damping, float maxForce)
        {
            if (!(maxForce > 0f) || (uint)body >= (uint)w.Bodies.Length) return;
            ref readonly var root = ref w.Bodies.Ptr[body];
            if ((root.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) != (BodyFlags.Alive | BodyFlags.Dynamic) || (root.Mode & Modes.Frozen) != 0) return;
            ref var motion = ref w.Motions.Ptr[body];
            var localCom = motion.CenterOfMass.pos;
            var delta = RootPullDelta(root.Pose.Apply(localCom), motion.Linear, target.Apply(localCom), motion.InvMass, dt, stiffness, damping, maxForce);
            if (M.LengthSq(delta) == 0f) return;
            w.Wake(body);
            motion.Linear += delta;
        }

        [SkipLocalsInit]
        public static bool RecoveryPose(in Joint joint, in Pose parent, in Pose child, Q targetLocal, float angleThreshold, out Pose target)
        {
            target = child;
            if (!(angleThreshold > 0f && angleThreshold < M.Pi)) return false;
            var rotation = M.Normalize(parent.rot * targetLocal);
            var parentFrame = parent * joint.FrameA;
            if (joint.EnableLimit != 0)
            {
                var relative = M.Conjugate(joint.FrameA.rot) * targetLocal * joint.FrameB.rot;
                rotation = M.Normalize(parentFrame.rot * LimitTarget(joint, relative) * M.Conjugate(joint.FrameB.rot));
            }
            if (MathF.Abs(M.Dot(child.rot, rotation)) >= M.Cos(0.5f * angleThreshold)) return false;
            target = new Pose(rotation, parentFrame.pos - rotation * joint.FrameB.pos);
            return true;
        }

        static Q LimitTarget(in Joint joint, Q relative)
        {
            if (relative.w < 0f) relative = new Q(-relative.x, -relative.y, -relative.z, -relative.w);
            var twist = M.Normalize(new Q(relative.x, 0f, 0f, relative.w));
            var swing = relative * M.Conjugate(twist);
            var axis = new V3(0f, swing.y, swing.z);
            float length = M.Length(axis);
            float angle = 2f * M.Atan2(length, swing.w);
            float extent = 0f;
            if (length > 0f)
            {
                axis *= 1f / length;
                float y = axis.y / M.Max(joint.MinDistance, 0.001f);
                float z = axis.z / M.Max(joint.MaxDistance, 0.001f);
                extent = 1f / MathF.Sqrt(y * y + z * z);
            }
            float signedTwist = 2f * M.Atan2(twist.x, twist.w);
            float boundedTwist = M.Clamp(signedTwist, joint.LowerAngle, joint.UpperAngle);
            if (angle <= extent && signedTwist == boundedTwist) return relative;
            return M.AxisAngle(axis, M.Min(angle, extent)) * M.AxisAngle(V3.Right, boundedTwist);
        }

        [SkipLocalsInit]
        public static int Snap(ref World w, ReadOnlySpan<int> joints, ReadOnlySpan<Q> targetLocal, ReadOnlySpan<float> angleThresholds, int maxBones)
        {
            int snapped = 0;
            for (int i = 0; i < joints.Length && snapped < maxBones; i++)
            {
                int id = joints[i];
                if ((uint)id >= (uint)w.Joints.Length || !(angleThresholds[i] > 0f)) continue;
                ref var joint = ref w.Joints.Ptr[id];
                if (joint.Enabled == 0 || joint.Broken != 0 || joint.Type != JointType.BallSocket) continue;
                int body = joint.BodyB;
                if ((uint)body >= (uint)w.Bodies.Length || w.Motions.Ptr[body].InvMass <= 0f) continue;
                ref readonly var child = ref w.Bodies.Ptr[body];
                if ((child.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) != (BodyFlags.Alive | BodyFlags.Dynamic) || (child.Mode & Modes.Frozen) != 0) continue;
                var parent = joint.BodyA == Joint.World ? Pose.Identity : w.Bodies.Ptr[joint.BodyA].Pose;
                if (!RecoveryPose(joint, parent, child.Pose, targetLocal[i], angleThresholds[i], out var pose)) continue;
                w.Wake(body);
                w.BodyRef(body).Pose = pose;
                w.Motions.Ptr[body].Linear = default;
                w.Motions.Ptr[body].Angular = default;
                snapped++;
            }

            if (snapped == 0) return 0;
            for (int i = 0; i < joints.Length; i++)
            {
                int id = joints[i];
                if ((uint)id >= (uint)w.Joints.Length) continue;
                ref var joint = ref w.Joints.Ptr[id];
                joint.LinearImpulse = joint.AngularImpulse = default;
                joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            }
            return snapped;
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
