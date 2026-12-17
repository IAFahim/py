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
    }

    public struct SystemState
    {
        public JobHandle Dependency { get; set; }

        public EntityQuery GetEntityQuery(params ComponentType[] componentTypes) => default;
        public ComponentTypeHandle<T> GetComponentTypeHandle<T>(bool isReadOnly = false) where T : unmanaged, IComponentData => default;
        public void RequireForUpdate(EntityQuery query)
        {
        }
    }

    public struct ComponentTypeHandle<T> where T : unmanaged, IComponentData
    {
        public void Update(ref SystemState state)
        {
        }
    }

    public unsafe struct ArchetypeChunk
    {
        public readonly int Count => 0;
        public readonly T* GetComponentDataPtrRO<T>(ref ComponentTypeHandle<T> typeHandle) where T : unmanaged, IComponentData => null;
        public readonly T* GetComponentDataPtrRW<T>(ref ComponentTypeHandle<T> typeHandle) where T : unmanaged, IComponentData => null;
    }

    public interface IJobChunk
    {
        void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask);
    }

    public static class JobChunkExtensions
    {
        public static JobHandle ScheduleParallel<T>(this T jobData, EntityQuery query, JobHandle dependsOn) where T : struct, IJobChunk => dependsOn;
    }

    [AttributeUsage(AttributeTargets.Class | AttributeTargets.Struct)]
    public sealed class UpdateInGroupAttribute : Attribute
    {
        public UpdateInGroupAttribute(Type groupType)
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
