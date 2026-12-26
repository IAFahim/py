#if PY_ENTITIES
using System.Threading;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Transforms;

namespace Py.Unity
{
    [InternalBufferCapacity(2)]
    public struct PyTriggerEvent : IBufferElementData
    {
        public Entity Other;
        public byte Kind;
    }

    [BurstCompile]
    struct PyClearTriggersJob : IJobChunk
    {
        public BufferTypeHandle<PyTriggerEvent> Events;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var buffers = chunk.GetBufferAccessor(ref Events);
            for (int i = 0; i < chunk.Count; i++) buffers[i].Clear();
        }
    }

    [BurstCompile]
    unsafe struct PyTriggerOwnersJob : IJobChunk
    {
        [ReadOnly] public EntityTypeHandle Entities;
        [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
        public NativeList<Entity> Owners;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var entities = chunk.GetNativeArray(Entities);
            var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
            for (int i = 0; i < chunk.Count; i++)
            {
                int id = bodies[i].Id;
                if (id < 0) continue;
                while (Owners.Length <= id) Owners.Add(Entity.Null);
                Owners[id] = entities[i];
            }
        }
    }

    [BurstCompile]
    unsafe struct PyDeliverTriggersJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [ReadOnly] public NativeList<Entity> Current;
        public NativeList<Entity> Previous;
        public BufferLookup<PyTriggerEvent> Events;
        public bool SameWorld;

        public void Execute()
        {
            for (int i = 0; i < World->Transitions.Length; i++)
            {
                ref readonly var edge = ref World->Events[World->Transitions[i]];
                if (edge.IsTrigger == 0) continue;
                var owners = Current;
                if (edge.Kind == ContactKind.Leave)
                {
                    if (!SameWorld) continue;
                    owners = Previous;
                }
                if ((uint)edge.BodyA >= (uint)owners.Length || (uint)edge.BodyB >= (uint)owners.Length) continue;
                var a = owners[edge.BodyA];
                var b = owners[edge.BodyB];
                if (a.Equals(Entity.Null) || b.Equals(Entity.Null)) continue;
                if (Events.TryGetBuffer(a, out var first)) first.Add(new PyTriggerEvent { Other = b, Kind = edge.Kind });
                if (Events.TryGetBuffer(b, out var second)) second.Add(new PyTriggerEvent { Other = a, Kind = edge.Kind });
            }
            Previous.Clear();
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateAfter(typeof(PyStepSystem))]
    public unsafe partial struct PyTriggerEventSystem : ISystem, ISystemStartStop
    {
        EntityQuery listeners;
        EntityQuery bodies;
        EntityQuery worlds;
        EntityTypeHandle entities;
        ComponentTypeHandle<PyBody> ids;
        BufferTypeHandle<PyTriggerEvent> buffers;
        BufferLookup<PyTriggerEvent> events;
        NativeList<Entity> previous;
        NativeList<Entity> current;
        int generation;

        public void OnCreate(ref SystemState state)
        {
            listeners = state.GetEntityQuery(new EntityQueryDesc
            {
                All = new[] { ComponentType.ReadWrite<PyTriggerEvent>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
            state.RequireForUpdate(listeners);
            bodies = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>());
            worlds = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            entities = state.GetEntityTypeHandle();
            ids = state.GetComponentTypeHandle<PyBody>(true);
            buffers = state.GetBufferTypeHandle<PyTriggerEvent>();
            events = state.GetBufferLookup<PyTriggerEvent>();
        }

        public void OnStartRunning(ref SystemState state)
        {
            int count = bodies.CalculateEntityCount();
            previous = new NativeList<Entity>(count, Allocator.Persistent);
            current = new NativeList<Entity>(count, Allocator.Persistent);
        }

        public void OnUpdate(ref SystemState state)
        {
            buffers.Update(ref state);
            state.Dependency = new PyClearTriggersJob { Events = buffers }.Schedule(listeners, state.Dependency);
            var py = worlds.CalculateEntityCount() == 1 ? worlds.GetSingleton<PyWorld>() : default;
            if (py.Value == null)
            {
                generation = 0;
                return;
            }
            entities.Update(ref state);
            ids.Update(ref state);
            events.Update(ref state);
            var collected = new PyTriggerOwnersJob
            {
                Entities = entities, Bodies = ids, Owners = current
            }.Schedule(bodies, state.Dependency);
            state.Dependency = new PyDeliverTriggersJob
            {
                World = py.Value, Current = current, Previous = previous, Events = events,
                SameWorld = generation == py.Generation
            }.Schedule(collected);
            generation = py.Generation;
            var spare = previous;
            previous = current;
            current = spare;
        }

        public void OnStopRunning(ref SystemState state)
        {
            state.CompleteDependency();
            previous.Dispose();
            current.Dispose();
            generation = 0;
        }

        public void OnDestroy(ref SystemState state)
        {
            if (previous.IsCreated) OnStopRunning(ref state);
        }
    }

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
        EntityQuery drivenQuery;
        EntityQuery bodyQuery;
        ComponentTypeHandle<PyBody> ids;
        ComponentTypeHandle<LocalTransform> readTransforms;
        ComponentTypeHandle<LocalTransform> writeTransforms;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            joints.Create(ref state);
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

        public void OnDestroy(ref SystemState state) => joints.Dispose(ref state);

        public void OnUpdate(ref SystemState state)
        {
            var py = bindings.Resolve(state.EntityManager);
            var world = py.Value;
            if (world == null)
            {
                joints.Stop(ref state);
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
            state.Dependency = new PyCopyOutJob { World = world, Ids = ids, Transforms = writeTransforms }.ScheduleParallel(bodyQuery, dep);
        }
    }
}
#endif
