#if PY_ENTITIES
using System.Threading;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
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
        public int Workers;
        internal int Lifetime;

        public readonly int Generation => Lifetime;

        struct LifetimeKey
        {
        }

        static readonly SharedStatic<int> Lifetimes = SharedStatic<int>.GetOrCreate<LifetimeKey>();

        public static PyWorld Create(int capacity, int workers = 0)
        {
            var p = (World*)UnsafeUtility.Malloc(sizeof(World), 64, Allocator.Persistent);
            *p = World.Create(capacity);
            return new PyWorld { Value = p, Workers = workers, Lifetime = Interlocked.Increment(ref Lifetimes.Data) };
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

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    public unsafe partial struct PyStepSystem : ISystem, ISystemStartStop
    {
        PyWorldBindings bindings;
        PyJointStep joints;
        PyBodyEventDelivery delivery;
        EntityQuery drivenQuery;
        EntityQuery bodyQuery;
        ComponentTypeHandle<PyBody> ids;
        ComponentTypeHandle<LocalTransform> readTransforms;
        ComponentTypeHandle<LocalTransform> writeTransforms;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            joints.Create(ref state);
            delivery.Create(ref state);
            drivenQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyDriven>());
            bodyQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>(), ComponentType.ReadWrite<LocalTransform>(), ComponentType.Exclude<PyDriven>());
            ids = state.GetComponentTypeHandle<PyBody>(true);
            readTransforms = state.GetComponentTypeHandle<LocalTransform>(true);
            writeTransforms = state.GetComponentTypeHandle<LocalTransform>(false);
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnStartRunning(ref SystemState state)
        {
        }

        public void OnStopRunning(ref SystemState state) => joints.Stop(ref state);

        public void OnDestroy(ref SystemState state)
        {
            joints.Dispose(ref state);
            state.CompleteDependency();
            delivery.Dispose();
        }

        public void OnUpdate(ref SystemState state)
        {
            var py = bindings.Resolve(state.EntityManager);
            var world = py.Value;
            if (world == null)
            {
                joints.Stop(ref state);
                delivery.Forget(ref state);
                return;
            }
            ids.Update(ref state);
            writeTransforms.Update(ref state);
            var dep = state.Dependency;
            var frame = bindings.Binding.Driven;
            if (frame != null && frame->Prepared) frame->Prepared = false;
            else if (!drivenQuery.IsEmptyIgnoreFilter)
            {
                readTransforms.Update(ref state);
                dep = new PyCopyInJob { World = world, Ids = ids, Transforms = readTransforms }.ScheduleParallel(drivenQuery, dep);
            }
            dep = joints.Attach(ref state, py, dep);
            dep = PyJobs.ScheduleStep(world, py.Workers, dep);
            dep = joints.Detach(ref state, py, dep);
            dep = delivery.Schedule(ref state, world, dep);
            state.Dependency = new PyCopyOutJob { World = world, Ids = ids, Transforms = writeTransforms }.ScheduleParallel(bodyQuery, dep);
        }
    }
}
#endif
