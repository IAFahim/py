using System;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Unity.Entities
{
    public interface IComponentData
    {
    }

    public struct Disabled : IComponentData
    {
    }

    public struct Entity
    {
        public int Index;
        public int Version;

        public static Entity Null => new Entity();
    }

    public unsafe struct BlobAssetReference<T> : IDisposable where T : unmanaged
    {
        internal T* Ptr;

        public static BlobAssetReference<T> Create(T value)
        {
            var r = default(BlobAssetReference<T>);
            r.Ptr = (T*)UnsafeAlloc.Alloc(sizeof(T));
            *r.Ptr = value;
            return r;
        }

        public readonly bool IsCreated => Ptr != null;
        public readonly ref T Value => ref *Ptr;
        public readonly void* GetUnsafePtr() => Ptr;

        public void Dispose()
        {
            if (Ptr != null) UnsafeAlloc.Free(Ptr);
            Ptr = null;
        }
    }

    static unsafe class UnsafeAlloc
    {
        public static void* Alloc(int size) => (void*)System.Runtime.InteropServices.Marshal.AllocHGlobal(size);
        public static void Free(void* p) => System.Runtime.InteropServices.Marshal.FreeHGlobal((IntPtr)p);
    }

    public interface ISystem
    {
    }

    public interface ISystemStartStop
    {
        void OnStartRunning(ref SystemState state);
        void OnStopRunning(ref SystemState state);
    }

    public interface IBufferElementData
    {
    }

    public interface ICleanupComponentData : IComponentData
    {
    }

    [AttributeUsage(AttributeTargets.Struct)]
    public sealed class InternalBufferCapacityAttribute : Attribute
    {
        public InternalBufferCapacityAttribute(int capacity)
        {
        }
    }

    public unsafe struct DynamicBuffer<T> where T : unmanaged
    {
        internal T* Items;
        internal int Count;

        public readonly int Length => Count;
        public readonly ref T this[int index] => ref Items[index];
        public readonly void* GetUnsafePtr() => Items;
        public readonly void* GetUnsafeReadOnlyPtr() => Items;

        public void Clear() => Count = 0;

        public int Add(T item)
        {
            Items[Count] = item;
            return Count++;
        }
    }

    public struct WorldUnmanaged
    {
        public readonly Unity.Core.TimeData Time => default;
    }

    public struct EntityManager
    {
        public Entity CreateEntity() => default;
        public bool Exists(Entity entity) => false;
        public void DestroyEntity(Entity entity)
        {
        }
        public bool AddComponent<T>(Entity entity) => true;
        public bool AddComponentData<T>(Entity entity, T componentData) where T : unmanaged, IComponentData => true;
        public bool RemoveComponent<T>(Entity entity) => true;
        public void RemoveComponent<T>(EntityQuery entityQuery)
        {
        }
        public bool HasComponent<T>(Entity entity) => false;
        public T GetComponentData<T>(Entity entity) where T : unmanaged, IComponentData => default;
        public void SetComponentData<T>(Entity entity, T componentData) where T : unmanaged, IComponentData
        {
        }
        public DynamicBuffer<T> GetBuffer<T>(Entity entity, bool isReadOnly = false) where T : unmanaged, IBufferElementData => default;
        public DynamicBuffer<T> AddBuffer<T>(Entity entity) where T : unmanaged, IBufferElementData => default;
        public void CompleteDependencyBeforeRW<T>()
        {
        }
        public void CompleteAllTrackedJobs()
        {
        }
    }

    public struct ComponentType
    {
        public int TypeIndex;
        public byte AccessModeType;

        public static ComponentType ReadOnly<T>() => default;
        public static ComponentType ReadWrite<T>() => default;
        public static ComponentType Exclude<T>() => default;
    }

    public struct EntityQuery
    {
        public T GetSingleton<T>() where T : unmanaged, IComponentData => default;
        public Entity GetSingletonEntity() => default;
        public readonly bool IsEmptyIgnoreFilter => true;
        public int CalculateEntityCount() => 0;
        public int CalculateChunkCountWithoutFiltering() => 0;
        public NativeArray<Entity> ToEntityArray(Allocator allocator) => new NativeArray<Entity>(0, allocator);
        public NativeList<Entity> ToEntityListAsync(Allocator allocator, JobHandle dependsOn, out JobHandle handle)
        {
            handle = dependsOn;
            return new NativeList<Entity>(0, allocator);
        }
        public NativeList<T> ToComponentDataListAsync<T>(Allocator allocator, JobHandle dependsOn, out JobHandle handle) where T : unmanaged, IComponentData
        {
            handle = dependsOn;
            return new NativeList<T>(0, allocator);
        }
        public void CompleteDependency()
        {
        }
    }

    [Flags]
    public enum EntityQueryOptions
    {
        Default = 0,
        IncludePrefab = 1,
        IncludeDisabledEntities = 2
    }

    public class EntityQueryDesc
    {
        public ComponentType[] All = Array.Empty<ComponentType>();
        public ComponentType[] Any = Array.Empty<ComponentType>();
        public ComponentType[] None = Array.Empty<ComponentType>();
        public EntityQueryOptions Options;
    }

    public struct SystemState
    {
        public JobHandle Dependency { get; set; }
        public EntityManager EntityManager => default;
        public WorldUnmanaged WorldUnmanaged => default;

        public EntityQuery GetEntityQuery(params ComponentType[] componentTypes) => default;
        public EntityQuery GetEntityQuery(params EntityQueryDesc[] queries) => default;
        public ComponentTypeHandle<T> GetComponentTypeHandle<T>(bool isReadOnly = false) where T : unmanaged, IComponentData => default;
        public BufferTypeHandle<T> GetBufferTypeHandle<T>(bool isReadOnly = false) where T : unmanaged, IBufferElementData => default;
        public ComponentLookup<T> GetComponentLookup<T>(bool isReadOnly = false) where T : unmanaged, IComponentData => default;
        public EntityTypeHandle GetEntityTypeHandle() => default;
        public BufferLookup<T> GetBufferLookup<T>(bool isReadOnly = false) where T : unmanaged, IBufferElementData => default;
        public Allocator WorldUpdateAllocator => Allocator.TempJob;
        public void CompleteDependency() => Dependency.Complete();
        public void RequireForUpdate(EntityQuery query)
        {
        }
    }

    public struct ComponentLookup<T> where T : unmanaged, IComponentData
    {
        public readonly bool HasComponent(Entity entity) => false;
        public void Update(ref SystemState state)
        {
        }

        public readonly bool TryGetComponent(Entity entity, out T component)
        {
            component = default;
            return false;
        }
        public T this[Entity entity]
        {
            get => default;
            set { }
        }
    }

    public struct BufferLookup<T> where T : unmanaged, IBufferElementData
    {
        public readonly bool HasBuffer(Entity entity) => false;
        public DynamicBuffer<T> this[Entity entity] => default;
        public void Update(ref SystemState state)
        {
        }
    }

    public struct ComponentTypeHandle<T> where T : unmanaged, IComponentData
    {
        public void Update(ref SystemState state)
        {
        }
    }

    public struct BufferTypeHandle<T> where T : unmanaged, IBufferElementData
    {
        public void Update(ref SystemState state)
        {
        }
    }

    public struct BufferAccessor<T> where T : unmanaged, IBufferElementData
    {
        public readonly DynamicBuffer<T> this[int index] => default;
    }

    public struct EntityTypeHandle
    {
        public void Update(ref SystemState state)
        {
        }
    }

    public unsafe struct ArchetypeChunk
    {
        public readonly int Count => 0;
        public readonly NativeArray<Entity> GetNativeArray(EntityTypeHandle typeHandle) => default;
        public readonly BufferAccessor<T> GetBufferAccessor<T>(ref BufferTypeHandle<T> typeHandle) where T : unmanaged, IBufferElementData => default;
        public readonly T* GetComponentDataPtrRO<T>(ref ComponentTypeHandle<T> typeHandle) where T : unmanaged, IComponentData => null;
        public readonly T* GetComponentDataPtrRW<T>(ref ComponentTypeHandle<T> typeHandle) where T : unmanaged, IComponentData => null;
    }

    public interface IJobChunk
    {
        void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask);
    }

    public static class JobChunkExtensions
    {
        public static JobHandle Schedule<T>(this T jobData, EntityQuery query, JobHandle dependsOn) where T : struct, IJobChunk => dependsOn;
        public static JobHandle ScheduleParallel<T>(this T jobData, EntityQuery query, JobHandle dependsOn) where T : struct, IJobChunk => dependsOn;
        public static void Run<T>(this T jobData, EntityQuery query) where T : struct, IJobChunk
        {
        }
    }

    [AttributeUsage(AttributeTargets.Class | AttributeTargets.Struct)]
    public sealed class UpdateInGroupAttribute : Attribute
    {
        public UpdateInGroupAttribute(Type groupType)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Class | AttributeTargets.Struct, AllowMultiple = true)]
    public sealed class UpdateBeforeAttribute : Attribute
    {
        public UpdateBeforeAttribute(Type systemType)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Class | AttributeTargets.Struct, AllowMultiple = true)]
    public sealed class UpdateAfterAttribute : Attribute
    {
        public UpdateAfterAttribute(Type systemType)
        {
        }
    }

    public class ComponentSystemGroup
    {
    }

    public class FixedStepSimulationSystemGroup : ComponentSystemGroup
    {
    }
}

namespace Unity.Core
{
    public struct TimeData
    {
        public double ElapsedTime;
        public float DeltaTime;
    }
}

namespace Unity.Transforms
{
    using Unity.Entities;

    public struct LocalTransform : IComponentData
    {
        public float3 Position;
        public float Scale;
        public quaternion Rotation;

        public static LocalTransform FromPositionRotation(float3 position, quaternion rotation) => new LocalTransform { Position = position, Scale = 1f, Rotation = rotation };
    }
}
