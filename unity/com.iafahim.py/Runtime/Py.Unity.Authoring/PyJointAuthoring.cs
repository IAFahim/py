#if PY_ENTITIES
using Unity.Entities;
using UnityEngine;

namespace Py.Unity
{
    public enum PyJointKind : byte
    {
        BallSocket,
        Distance,
        Rope,
        Fixed,
        Hinge,
        Prismatic
    }

    public enum PyJointDrive : byte
    {
        Off,
        Speed,
        Target
    }

    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Joint")]
    public sealed class PyJointAuthoring : MonoBehaviour
    {
        public PyBodyAuthoring? BodyA;
        public PyBodyAuthoring? BodyB;
        public PyJointKind Kind = PyJointKind.Hinge;
        [Tooltip("Lower orders solve first. Equal orders use the physics IDs of Body A then Body B. Joints on the same pair follow their order in the hierarchy.")]
        public int Order;
        [Tooltip("Accumulated impulse needed to break this joint. Zero keeps the joint intact.")]
        [Min(0f)] public float BreakImpulse;

        [Header("Local frames")]
        [Tooltip("Pivot in body A's local coordinates. The object's scale applies to the pivot.")]
        public Vector3 AnchorA;
        [Tooltip("Pivot in body B's local coordinates. The object's scale applies to the pivot.")]
        public Vector3 AnchorB;
        [Tooltip("Local hinge or sliding direction on A.")]
        public Vector3 AxisA = new Vector3(0f, 1f, 0f);
        [Tooltip("Local hinge or sliding direction on B.")]
        public Vector3 AxisB = new Vector3(0f, 1f, 0f);
        [Tooltip("A direction perpendicular to A's axis that defines zero rotation.")]
        public Vector3 ReferenceA = new Vector3(0f, 0f, 1f);
        [Tooltip("A direction perpendicular to B's axis that defines zero rotation.")]
        public Vector3 ReferenceB = new Vector3(0f, 0f, 1f);

        [Header("Limits")]
        [Tooltip("Restrict the travel of hinges and sliders. Distance and rope joints always use their lengths.")]
        public bool Limit;
        [Tooltip("Shortest length for a distance joint or lower travel limit along a slider, in metres.")]
        public float Minimum;
        [Tooltip("Longest length for distance or rope, or upper travel limit along a slider, in metres.")]
        public float Maximum = 1f;
        [Range(-180f, 180f)] public float LowerAngle = -90f;
        [Range(-180f, 180f)] public float UpperAngle = 90f;

        [Header("Hinge and prismatic drive")]
        public PyJointDrive Drive;
        [Tooltip("Desired speed in degrees per second for a hinge or metres per second for a slider.")]
        public float Speed;
        [Tooltip("Spring target in degrees for a hinge or metres for a slider.")]
        public float Target;
        [Min(0f)] public float Stiffness = 50f;
        [Min(0f)] public float Damping = 5f;
        [Tooltip("Maximum drive torque in Nm for a hinge or force in N for a slider. Zero disables a speed motor and uncaps a target drive.")]
        [Min(0f)] public float MaxEffort = 100f;

        static Pose Frame(Vector3 anchor, Vector3 axis, Vector3 reference, Vector3 scale)
        {
            var x = M.NormalizeSafe(PyAuthoringMath.ToPy(axis), V3.Up);
            var z = M.Cross(x, PyAuthoringMath.ToPy(reference));
            if (M.LengthSq(z) < 1e-8f) z = M.Cross(x, x.z * x.z < 0.9f ? V3.Forward : V3.Up);
            z = M.Normalize(z);
            var rotation = M.FromBasis(x, M.Cross(z, x), z);
            return new Pose(rotation, PyAuthoringMath.ToPy(anchor) * PyAuthoringMath.Abs(scale));
        }

        public PyJoint ToDefinition(Entity a, Entity b, Vector3 scaleA, Vector3 scaleB)
        {
            var fa = Frame(AnchorA, AxisA, ReferenceA, scaleA);
            var fb = Frame(AnchorB, AxisB, ReferenceB, scaleB);
            float low = M.Min(Minimum, Maximum), high = M.Max(Minimum, Maximum);
            const int unbound = Joint.World;
            Joint joint;
            switch (Kind)
            {
                case PyJointKind.Distance:
                    joint = Joint.Distance(unbound, fa.pos, unbound, fb.pos, M.Max(0f, low), M.Max(0f, high));
                    break;
                case PyJointKind.Rope:
                    joint = Joint.Rope(unbound, fa.pos, unbound, fb.pos, M.Max(0f, Maximum));
                    break;
                case PyJointKind.Fixed:
                    joint = Joint.Fixed(unbound, fa, unbound, fb);
                    break;
                case PyJointKind.Hinge:
                    const float radians = PyAuthoringMath.DegreesToRadians;
                    joint = Limit
                        ? Joint.Hinge(unbound, fa, unbound, fb, M.Min(LowerAngle, UpperAngle) * radians, M.Max(LowerAngle, UpperAngle) * radians)
                        : Joint.Hinge(unbound, fa, unbound, fb);
                    ApplyDrive(ref joint, radians);
                    break;
                case PyJointKind.Prismatic:
                    joint = Limit ? Joint.Prismatic(unbound, fa, unbound, fb, low, high) : Joint.Prismatic(unbound, fa, unbound, fb);
                    ApplyDrive(ref joint, 1f);
                    break;
                default:
                    joint = Joint.Ball(unbound, fa.pos, unbound, fb.pos);
                    break;
            }
            joint.BreakImpulse = M.Max(0f, BreakImpulse);
            return new PyJoint { BodyA = a, BodyB = b, Order = Order, Constraint = joint };
        }

        void ApplyDrive(ref Joint joint, float units)
        {
            if (Drive == PyJointDrive.Speed)
            {
                joint.EnableMotor = 1;
                joint.MotorSpeed = Speed * units;
                joint.MaxMotorTorque = M.Max(0f, MaxEffort);
            }
            else if (Drive == PyJointDrive.Target)
            {
                joint.EnableDrive = 1;
                joint.Drive.TargetPosition = Target * units;
                joint.Drive.Stiffness = M.Max(0f, Stiffness);
                joint.Drive.Damping = M.Max(0f, Damping);
                joint.Drive.MaxForce = M.Max(0f, MaxEffort);
            }
        }

        void OnDrawGizmosSelected()
        {
            if (BodyA == null || BodyB == null) return;
            var a = BodyA.transform;
            var b = BodyB.transform;
            var pa = PyAuthoringMath.ToPose(a.position, a.rotation) * Frame(AnchorA, AxisA, ReferenceA, a.lossyScale);
            var pb = PyAuthoringMath.ToPose(b.position, b.rotation) * Frame(AnchorB, AxisB, ReferenceB, b.lossyScale);
            var start = PyAuthoringMath.ToVector(pa.pos);
            var end = PyAuthoringMath.ToVector(pb.pos);
            Gizmos.DrawWireSphere(start, 0.04f);
            Gizmos.DrawWireSphere(end, 0.04f);
            Gizmos.DrawLine(start, end);
            if (Kind != PyJointKind.Hinge && Kind != PyJointKind.Prismatic) return;
            Gizmos.DrawLine(start, PyAuthoringMath.ToVector(pa.Apply(V3.Right * 0.4f)));
            Gizmos.DrawLine(end, PyAuthoringMath.ToVector(pb.Apply(V3.Right * 0.4f)));
        }
    }
}
#endif
