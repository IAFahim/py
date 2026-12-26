#if PY_ENTITIES
using System;
using UnityEngine;

namespace Py.Unity
{
    [CreateAssetMenu(menuName = "py/Body", fileName = "py Body")]
    public sealed class PyBodyAsset : ScriptableObject
    {
        [Header("Motion")]
        [Tooltip("Static never moves (ground, walls). Dynamic is moved by py: it falls and gets pushed. Kinematic is moved by your game code through its LocalTransform and pushes dynamic bodies.")]
        public PyBodyMode Mode = PyBodyMode.Dynamic;
        [Tooltip("Mass in kg. Only dynamic bodies use it.")]
        [Min(0.001f)] public float Mass = 1f;

        [Header("Dynamic motion")]
        [Tooltip("Starting velocity along the world axes, in metres per second.")]
        public Vector3 InitialLinearVelocity;
        [Tooltip("Starting spin around the world axes, in degrees per second.")]
        public Vector3 InitialAngularVelocity;
        [Tooltip("How fast the body loses speed. Zero turns off linear damping.")]
        [Min(0f)] public float LinearDamping = 0.01f;
        [Tooltip("How fast the body loses spin. Zero turns off angular damping.")]
        [Min(0f)] public float AngularDamping = 0.05f;
        [Tooltip("Multiply world gravity by this value. Use 0 to float, 1 for normal gravity or a negative value to rise.")]
        public float GravityFactor = 1f;

        [Header("Shape at unit scale")]
        public PyShapeKind Shape = PyShapeKind.Box;
        [Tooltip("Box: full size in metres. 1 x 1 x 1 fits Unity's cube.")]
        public Vector3 BoxSize = Vector3.one;
        [Tooltip("Radius in metres for spheres, capsules and cylinders. A radius of 0.5 fits the Unity primitives.")]
        [Min(0.001f)] public float Radius = 0.5f;
        [Tooltip("Full height in metres along the local Y axis, including capsule caps. A height of 2 fits the Unity capsule and cylinder.")]
        [Min(0.001f)] public float Height = 2f;
        [Tooltip("Where the shape sits relative to the object's pivot, in metres.")]
        public Vector3 Center;

        internal const byte ClimbTag = 1;

        [Header("Surface")]
        [Tooltip("Choose solid collisions, solid collisions with events, trigger events without contact forces, or no collision.")]
        public CollisionResponse Response = CollisionResponse.Collide;
        [Tooltip("Enable this on a moving kinematic body to detect static triggers. Trigger surfaces already report overlaps.")]
        public bool ReportTriggers;
        [Tooltip("Give this body's entity a PyBodyEvent buffer holding the bodies that entered or left it in the latest fixed step.")]
        public bool PublishEvents;
        [Tooltip("Characters with the Climb ability can climb this surface by moving toward it.")]
        public bool Climbable;
        [Tooltip("Use 0 for a slippery surface or 1 for high grip.")]
        [Min(0f)] public float Friction = Material.Default.Friction;
        [Tooltip("Combine friction from both surfaces. Arithmetic Mean takes priority over Maximum, then Minimum, then Geometric Mean.")]
        public CombinePolicy FrictionCombine = Material.Default.FrictionCombine;
        [Tooltip("Use 0 for no bounce or 1 for a fully elastic bounce.")]
        [Range(0f, 1f)] public float Restitution = Material.Default.Restitution;
        [Tooltip("Combine bounce from both surfaces. Arithmetic Mean takes priority over Maximum, then Minimum, then Geometric Mean.")]
        public CombinePolicy RestitutionCombine = Material.Default.RestitutionCombine;

        [Header("Collision layers")]
        [Tooltip("The layers this body is on.")]
        public LayerMask BelongsTo = -1;
        [Tooltip("The layers it collides with. By default, each body must include a layer of the other.")]
        public LayerMask CollidesWith = -1;
        [Tooltip("Two bodies with the same positive group bypass layer masks. The same negative group blocks contact. Zero uses layer masks.")]
        public int GroupIndex;

        public PyBodyDefinition ToDefinition(Vector3 position, Quaternion rotation, Vector3 scale)
        {
            var s = PyAuthoringMath.Abs(scale);
            var material = Material.Default;
            if (Climbable) material.CustomTags |= ClimbTag;
            material.Friction = Friction;
            material.Restitution = Restitution;
            material.Response = Response;
            material.FrictionCombine = FrictionCombine;
            material.RestitutionCombine = RestitutionCombine;
            var filter = PyAuthoringMath.ToFilter(BelongsTo, CollidesWith);
            filter.GroupIndex = GroupIndex;
            var body = new PyBodyDefinition
            {
                Pose = PyAuthoringMath.ToPose(position, rotation),
                Center = PyAuthoringMath.ToPy(Center) * s,
                Material = material,
                Filter = filter,
                ReportTriggers = ReportTriggers ? (byte)1 : (byte)0,
                PublishEvents = PublishEvents ? (byte)1 : (byte)0,
                OverrideMotion = 1,
                InitialLinearVelocity = PyAuthoringMath.ToPy(InitialLinearVelocity),
                InitialAngularVelocity = PyAuthoringMath.ToPy(InitialAngularVelocity) * PyAuthoringMath.DegreesToRadians,
                LinearDamping = MathF.Max(0f, LinearDamping),
                AngularDamping = MathF.Max(0f, AngularDamping),
                GravityFactor = GravityFactor,
                Mass = Mass,
                Shape = Shape,
                Mode = Mode
            };
            switch (Shape)
            {
                case PyShapeKind.Sphere:
                    body.Size = new V3(Radius * MathF.Max(s.x, MathF.Max(s.y, s.z)), 0f, 0f);
                    break;
                case PyShapeKind.Cylinder:
                    body.Size = new V3(Radius * MathF.Max(s.x, s.z), Height * s.y * 0.5f, 0f);
                    break;
                case PyShapeKind.Capsule:
                    float radius = Radius * MathF.Max(s.x, s.z);
                    body.Size = new V3(radius, MathF.Max(0f, Height * s.y * 0.5f - radius), 0f);
                    break;
                default:
                    body.Size = PyAuthoringMath.ToPy(BoxSize) * s * 0.5f;
                    break;
            }
            return body;
        }
    }
}
#endif
