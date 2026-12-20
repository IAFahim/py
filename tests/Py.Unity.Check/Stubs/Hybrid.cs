#nullable disable
using System;
using UnityEngine;

namespace Unity.Entities
{
    [Flags]
    public enum TransformUsageFlags
    {
        None = 0,
        Renderable = 1,
        Dynamic = 2,
        WorldSpace = 4,
        NonUniformScale = 8,
        ManualOverride = 16
    }

    public abstract unsafe class Baker<TAuthoring> where TAuthoring : Component
    {
        public abstract void Bake(TAuthoring authoring);

        public Entity GetEntity(TransformUsageFlags flags) => default;
        public Entity GetEntity(Component component, TransformUsageFlags flags) => default;

        public T DependsOn<T>(T dependency) where T : UnityEngine.Object => dependency;

        public T GetComponent<T>() where T : Component => null;
        public T GetComponent<T>(Component component) where T : Component => null;
        public T[] GetComponentsInChildren<T>(Component component) where T : Component => Array.Empty<T>();

        public void AddComponent<T>(Entity entity, in T component) where T : unmanaged, IComponentData
        {
        }

        public DynamicBuffer<T> AddBuffer<T>(Entity entity) where T : unmanaged, IBufferElementData => default;
    }
}
