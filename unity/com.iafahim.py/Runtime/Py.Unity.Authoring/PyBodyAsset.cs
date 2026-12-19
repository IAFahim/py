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

        [Header("Shape (at scale 1; the object's scale stretches it)")]
        public PyShapeKind Shape = PyShapeKind.Box;
        [Tooltip("Box: full size in metres. 1 x 1 x 1 fits Unity's cube.")]
        public Vector3 BoxSize = Vector3.one;
        [Tooltip("Sphere and capsule: radius in metres. 0.5 fits Unity's sphere and capsule.")]
        [Min(0.001f)] public float Radius = 0.5f;
        [Tooltip("Capsule: full height in metres along the object's up axis, both caps included. 2 fits Unity's capsule.")]
        [Min(0.001f)] public float Height = 2f;
        [Tooltip("Where the shape sits relative to the object's pivot, in metres.")]
        public Vector3 Center;

        [Header("Surface")]
        [Tooltip("0 is ice, 1 is rubber. Two touching bodies use the geometric mean of theirs.")]
        [Min(0f)] public float Friction = Material.Default.Friction;
        [Tooltip("Bounce: 0 does not bounce, 1 bounces back at full speed. Two touching bodies use the larger of theirs.")]
        [Range(0f, 1f)] public float Restitution = Material.Default.Restitution;

        [Header("Collision layers")]
        [Tooltip("The layers this body is on.")]
        public LayerMask BelongsTo = -1;
        [Tooltip("The layers it collides with. Two bodies collide only when each one's Collides With has a layer of the other.")]
        public LayerMask CollidesWith = -1;

        public PyBodyDefinition ToDefinition(Vector3 position, Quaternion rotation, Vector3 scale)
        {
            var s = PyAuthoringMath.Abs(scale);
            var material = Material.Default;
            material.Friction = Friction;
            material.Restitution = Restitution;
            var body = new PyBodyDefinition
            {
                Pose = PyAuthoringMath.ToPose(position, rotation),
                Center = PyAuthoringMath.ToPy(Center) * s,
                Material = material,
                Filter = PyAuthoringMath.ToFilter(BelongsTo, CollidesWith),
                Mass = Mass,
                Shape = Shape,
                Mode = Mode
            };
            switch (Shape)
            {
                case PyShapeKind.Sphere:
                    body.Size = new V3(Radius * MathF.Max(s.x, MathF.Max(s.y, s.z)), 0f, 0f);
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
