#if PY_ENTITIES
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Transforms;

namespace Py.Unity
{
    public struct PyBody : IComponentData
    {
        public int Id;
    }

    public struct PyDriven : IComponentData
    {
    }

    public unsafe struct PyWorld : IComponentData
    {
        public World* Value;

        public static PyWorld Create(int capacity)
        {
            var p = (World*)UnsafeUtility.Malloc(sizeof(World), 64, Allocator.Persistent);
            *p = World.Create(capacity);
            return new PyWorld { Value = p };
        }

        public void Dispose()
        {
            if (Value == null) return;
            Value->Dispose();
            UnsafeUtility.Free(Value, Allocator.Persistent);
            Value = null;
        }
    }

    public static unsafe class PyTransforms
    {
        public static void CopyIn(Body* bodies, PyBody* ids, LocalTransform* transforms, int count)
        {
            for (int i = 0; i < count; i++)
            {
                ref var pose = ref bodies[ids[i].Id].Pose;
                pose.pos = PyUnity.AsPy(ref transforms[i].Position);
                pose.rot = PyUnity.AsPy(ref transforms[i].Rotation);
            }
        }

        public static void CopyOut(Body* bodies, PyBody* ids, LocalTransform* transforms, int count)
        {
            for (int i = 0; i < count; i++)
            {
                ref var pose = ref bodies[ids[i].Id].Pose;
                transforms[i].Position = PyUnity.AsUnity(ref pose.pos);
                transforms[i].Rotation = PyUnity.AsUnity(ref pose.rot);
            }
        }
    }

    [BurstCompile]
    public unsafe struct PyCopyInJob : IJobChunk
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [ReadOnly] public ComponentTypeHandle<PyBody> Ids;
        [ReadOnly] public ComponentTypeHandle<LocalTransform> Transforms;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask) =>
            PyTransforms.CopyIn(World->Bodies.Ptr, chunk.GetComponentDataPtrRO(ref Ids), chunk.GetComponentDataPtrRO(ref Transforms), chunk.Count);
    }

    [BurstCompile]
    public unsafe struct PyCopyOutJob : IJobChunk
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [ReadOnly] public ComponentTypeHandle<PyBody> Ids;
        public ComponentTypeHandle<LocalTransform> Transforms;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask) =>
            PyTransforms.CopyOut(World->Bodies.Ptr, chunk.GetComponentDataPtrRO(ref Ids), chunk.GetComponentDataPtrRW(ref Transforms), chunk.Count);
    }

#if PY_BURST_STEP
    [BurstCompile]
#endif
    public unsafe struct PyStepJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;

        public void Execute() => World->Step();
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    public unsafe partial struct PyStepSystem : ISystem
    {
        EntityQuery worldQuery;
        EntityQuery drivenQuery;
        EntityQuery bodyQuery;
        ComponentTypeHandle<PyBody> ids;
        ComponentTypeHandle<LocalTransform> readTransforms;
        ComponentTypeHandle<LocalTransform> writeTransforms;

        public void OnCreate(ref SystemState state)
        {
            worldQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            drivenQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyDriven>());
            bodyQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>(), ComponentType.ReadWrite<LocalTransform>(), ComponentType.Exclude<PyDriven>());
            ids = state.GetComponentTypeHandle<PyBody>(true);
            readTransforms = state.GetComponentTypeHandle<LocalTransform>(true);
            writeTransforms = state.GetComponentTypeHandle<LocalTransform>(false);
            state.RequireForUpdate(worldQuery);
        }

        public void OnUpdate(ref SystemState state)
        {
            var world = worldQuery.GetSingleton<PyWorld>().Value;
            if (world == null) return;
            ids.Update(ref state);
            readTransforms.Update(ref state);
            writeTransforms.Update(ref state);
            var dep = new PyCopyInJob { World = world, Ids = ids, Transforms = readTransforms }.ScheduleParallel(drivenQuery, state.Dependency);
            dep = new PyStepJob { World = world }.Schedule(dep);
            state.Dependency = new PyCopyOutJob { World = world, Ids = ids, Transforms = writeTransforms }.ScheduleParallel(bodyQuery, dep);
        }
    }
}
#endif
