#if PY_ENTITIES
using System.Threading;
using System.Runtime.CompilerServices;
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

    [InternalBufferCapacity(2)]
    public struct PyContactEvent : IBufferElementData
    {
        public Entity Other;
        public byte Kind;
    }

    struct PyEdgeOwner
    {
        public Entity Entity;
        public const int Trigger = 1;
        public const int Contact = 2;
        public int Buffers;
    }

    [BurstCompile]
    unsafe struct PyTriggerOwnersJob : IJobChunk
    {
        [ReadOnly] public EntityTypeHandle Entities;
        [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
        [ReadOnly] public ComponentTypeHandle<Disabled> DisabledType;
        public BufferTypeHandle<PyTriggerEvent> Triggers;
        public BufferTypeHandle<PyContactEvent> Contacts;
        public NativeList<PyEdgeOwner> Owners;
        public bool Collect;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var triggers = chunk.GetBufferAccessor(ref Triggers);
            var contacts = chunk.GetBufferAccessor(ref Contacts);
            for (int i = 0; i < triggers.Length; i++) triggers[i].Clear();
            for (int i = 0; i < contacts.Length; i++) contacts[i].Clear();
            if (!Collect || !chunk.Has(ref Bodies) || chunk.Has(ref DisabledType)) return;
            var entities = chunk.GetNativeArray(Entities);
            var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
            int buffers = (triggers.Length != 0 ? PyEdgeOwner.Trigger : 0) | (contacts.Length != 0 ? PyEdgeOwner.Contact : 0);
            for (int i = 0; i < chunk.Count; i++)
            {
                int id = bodies[i].Id;
                if (id < 0) continue;
                var owner = new PyEdgeOwner { Entity = entities[i], Buffers = buffers };
                while (Owners.Length < id) Owners.Add(default);
                if (Owners.Length == id) Owners.Add(owner);
                else Owners[id] = owner;
            }
        }
    }

    [BurstCompile]
    unsafe struct PyDeliverEdgesJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [ReadOnly] public NativeList<PyEdgeOwner> Current;
        public NativeList<PyEdgeOwner> Previous;
        public BufferLookup<PyTriggerEvent> Triggers;
        public BufferLookup<PyContactEvent> Contacts;
        [ReadOnly] public ComponentLookup<Disabled> DisabledEntities;
        public bool SameWorld;

        public void Execute()
        {
            for (int i = 0; i < World->Transitions.Length; i++)
            {
                ref readonly var edge = ref World->Events[World->Transitions[i]];
                var owners = Current;
                if (edge.Kind == ContactKind.Leave)
                {
                    if (!SameWorld) continue;
                    owners = Previous;
                }
                if ((uint)edge.BodyA >= (uint)owners.Length || (uint)edge.BodyB >= (uint)owners.Length) continue;
                var a = owners[edge.BodyA];
                var b = owners[edge.BodyB];
                if (a.Entity.Equals(Entity.Null) || b.Entity.Equals(Entity.Null)) continue;
                int buffer = edge.IsTrigger != 0 ? PyEdgeOwner.Trigger : PyEdgeOwner.Contact;
                if (edge.Kind == ContactKind.Leave)
                {
                    a.Buffers = Resolve(edge.BodyA, a.Entity);
                    b.Buffers = Resolve(edge.BodyB, b.Entity);
                }
                if ((a.Buffers & buffer) != 0) Deliver(a.Entity, b.Entity, edge);
                if ((b.Buffers & buffer) != 0) Deliver(b.Entity, a.Entity, edge);
            }
            Previous.Clear();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        int Resolve(int id, Entity entity)
        {
            if ((uint)id < (uint)Current.Length)
            {
                var owner = Current[id];
                if (owner.Entity.Equals(entity)) return owner.Buffers;
            }
            return DisabledEntities.HasComponent(entity) ? 0 : PyEdgeOwner.Trigger | PyEdgeOwner.Contact;
        }

        void Deliver(Entity listener, Entity other, in ContactEvent edge)
        {
            if (edge.IsTrigger != 0)
            {
                if (Triggers.TryGetBuffer(listener, out var triggers))
                    triggers.Add(new PyTriggerEvent { Other = other, Kind = edge.Kind });
            }
            else if (Contacts.TryGetBuffer(listener, out var contacts))
                contacts.Add(new PyContactEvent { Other = other, Kind = edge.Kind });
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateAfter(typeof(PyStepSystem))]
    public unsafe partial struct PyTriggerEventSystem : ISystem, ISystemStartStop
    {
        EntityQuery listeners;
        EntityQuery bodies;
        EntityQuery delivery;
        ComponentTypeHandle<Disabled> disabledType;
        EntityQuery worlds;
        EntityTypeHandle entities;
        ComponentTypeHandle<PyBody> ids;
        BufferTypeHandle<PyTriggerEvent> triggerBuffers;
        BufferTypeHandle<PyContactEvent> contactBuffers;
        BufferLookup<PyTriggerEvent> triggers;
        BufferLookup<PyContactEvent> contacts;
        NativeList<PyEdgeOwner> previous;
        NativeList<PyEdgeOwner> current;
        ComponentLookup<Disabled> disabledEntities;
        int generation;

        public void OnCreate(ref SystemState state)
        {
            listeners = state.GetEntityQuery(new EntityQueryDesc
            {
                Any = new[] { ComponentType.ReadWrite<PyTriggerEvent>(), ComponentType.ReadWrite<PyContactEvent>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
            state.RequireForUpdate(listeners);
            delivery = state.GetEntityQuery(new EntityQueryDesc
            {
                Any = new[] { ComponentType.ReadOnly<PyBody>(), ComponentType.ReadWrite<PyTriggerEvent>(), ComponentType.ReadWrite<PyContactEvent>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
            disabledType = state.GetComponentTypeHandle<Disabled>(true);
            bodies = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>());
            worlds = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            entities = state.GetEntityTypeHandle();
            ids = state.GetComponentTypeHandle<PyBody>(true);
            disabledEntities = state.GetComponentLookup<Disabled>(true);
            triggerBuffers = state.GetBufferTypeHandle<PyTriggerEvent>();
            contactBuffers = state.GetBufferTypeHandle<PyContactEvent>();
            triggers = state.GetBufferLookup<PyTriggerEvent>();
            contacts = state.GetBufferLookup<PyContactEvent>();
        }

        public void OnStartRunning(ref SystemState state)
        {
            int count = bodies.CalculateEntityCount();
            previous = new NativeList<PyEdgeOwner>(count, Allocator.Persistent);
            current = new NativeList<PyEdgeOwner>(count, Allocator.Persistent);
        }

        public void OnUpdate(ref SystemState state)
        {
            triggerBuffers.Update(ref state);
            contactBuffers.Update(ref state);
            var py = worlds.CalculateEntityCount() == 1 ? worlds.GetSingleton<PyWorld>() : default;
            entities.Update(ref state);
            ids.Update(ref state);
            disabledType.Update(ref state);
            state.Dependency = new PyTriggerOwnersJob
            {
                Entities = entities, Bodies = ids, Owners = current, DisabledType = disabledType,
                Triggers = triggerBuffers, Contacts = contactBuffers, Collect = py.Value != null
            }.Schedule(py.Value == null ? listeners : delivery, state.Dependency);
            if (py.Value == null)
            {
                generation = 0;
                return;
            }
            disabledEntities.Update(ref state);
            triggers.Update(ref state);
            contacts.Update(ref state);
            state.Dependency = new PyDeliverEdgesJob
            {
                World = py.Value, Current = current, Previous = previous, Triggers = triggers, Contacts = contacts,
                DisabledEntities = disabledEntities, SameWorld = generation == py.Generation
            }.Schedule(state.Dependency);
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
