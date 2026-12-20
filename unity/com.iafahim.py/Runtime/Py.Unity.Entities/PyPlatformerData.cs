#if PY_ENTITIES
using Py.Character;
using Unity.Entities;
using Unity.Mathematics;

namespace Py.Unity
{
    public struct PyPlatformerDefinition : IComponentData
    {
        public PlatformerParams Settings;
        public float CrouchHeight;
    }

    public struct PyPlatformerInput : IComponentData
    {
        public float3 Look;
        public PlatformerButtons Held;
        public PlatformerButtons Pressed;
    }

    public struct PyPlatformerState : IComponentData
    {
        public PlatformerState Value;
        public bool IsActive;
    }

    public enum PyPlatformerZoneKind : byte
    {
        Water,
        JumpPad,
        DirectionalGravity,
        PointGravity
    }

    public struct PyPlatformerZone : IComponentData
    {
        public PyPlatformerZoneKind Kind;
        public int Priority;
        public Aabb Region;
        public V3 Vector;
        public Filter Filter;
        public float Strength;
        public float InnerRadius;
        public Falloff Falloff;
        public bool Additive;
    }

    public struct PyRopeAnchor : IComponentData
    {
        public Entity Body;
        public V3 Point;
        public bool RequiresBody;
    }
}
#endif
