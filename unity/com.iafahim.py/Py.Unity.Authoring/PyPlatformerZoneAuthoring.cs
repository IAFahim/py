#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Platformer Zone")]
    public sealed class PyPlatformerZoneAuthoring : MonoBehaviour
    {
        [Tooltip("Affects characters with a py Platformer profile. The top of a water box is its surface.")]
        public PyPlatformerZoneKind Kind;
        [Tooltip("World-axis box centred on this object. Its scale stretches the box. Point gravity uses Radius instead.")]
        public Vector3 Size = new Vector3(5f, 3f, 5f);
        [Tooltip("Higher values win when two jump pads or two replacement gravity zones overlap.")]
        public int Priority;

        [Header("Jump pad")]
        [Tooltip("Launch velocity in world metres per second. Place the box across the character's feet.")]
        public Vector3 LaunchVelocity = new Vector3(0f, 16f, 4f);

        [Header("Gravity")]
        [Tooltip("Acceleration in world metres per second squared for a directional gravity box.")]
        public Vector3 Gravity = new Vector3(0f, -9.81f, 0f);
        [Tooltip("Add this acceleration to the current gravity. Leave off to replace it.")]
        public bool Additive;
        [Tooltip("Point gravity radius in world metres, independent of transform scale.")]
        [Min(0.01f)] public float Radius = 5f;
        [Min(0f)] public float InnerRadius = 1f;
        [Tooltip("Point gravity acceleration toward the centre. Negative values repel.")]
        public float Strength = 9.81f;
        public Falloff Falloff;

        [Header("Water and gravity layers")]
        public LayerMask BelongsTo = -1;
        public LayerMask CollidesWith = -1;

        public PyPlatformerZone ToZone(Vector3 position, Vector3 scale)
        {
            var center = PyAuthoringMath.ToPy(position);
            var half = Kind == PyPlatformerZoneKind.PointGravity
                ? new V3(Radius)
                : PyAuthoringMath.Abs(Size) * PyAuthoringMath.Abs(scale) * 0.5f;
            return new PyPlatformerZone
            {
                Kind = Kind,
                Priority = Priority,
                Region = new Aabb(center - half, center + half),
                Vector = PyAuthoringMath.ToPy(Kind == PyPlatformerZoneKind.JumpPad ? LaunchVelocity : Gravity),
                Filter = PyAuthoringMath.ToFilter(BelongsTo, CollidesWith),
                Strength = Strength,
                InnerRadius = M.Clamp(InnerRadius, 0f, Radius),
                Falloff = Falloff,
                Additive = Additive
            };
        }

        void OnDrawGizmosSelected()
        {
            var t = transform;
            var zone = ToZone(t.position, t.lossyScale);
            if (Kind == PyPlatformerZoneKind.PointGravity)
            {
                Gizmos.DrawWireSphere(t.position, Radius);
                if (Falloff != Falloff.Constant) Gizmos.DrawWireSphere(t.position, zone.InnerRadius);
                return;
            }
            var size = PyAuthoringMath.ToVector(zone.Region.Extents);
            Gizmos.DrawWireCube(t.position, size);
            if (Kind == PyPlatformerZoneKind.Water)
                Gizmos.DrawWireCube(new Vector3(t.position.x, zone.Region.max.y, t.position.z), new Vector3(size.x, 0f, size.z));
            else Gizmos.DrawLine(t.position, t.position + PyAuthoringMath.ToVector(zone.Vector) * 0.25f);
        }
    }
}
#endif
