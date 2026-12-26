#if PY_ENTITIES
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;

namespace Py.Unity
{
    [InternalBufferCapacity(0)]
    public struct PyBodyEvent : IBufferElementData
    {
        public Entity Other;
        public int OtherBody;
        public byte Kind;
        public byte IsTrigger;
    }

    unsafe struct PyBodyEventDelivery
    {
        [BurstCompile]
        struct Deliver : IJob
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [ReadOnly] public NativeList<Entity> Listeners;
            [ReadOnly] public NativeList<Entity> Bodies;
            [ReadOnly] public NativeList<PyBody> Ids;
            public NativeList<Entity> Previous;
            public BufferLookup<PyBodyEvent> Events;

            public void Execute()
            {
                for (int i = 0; i < Listeners.Length; i++)
                    Events[Listeners[i]].Clear();
                var current = new NativeArray<Entity>(World->Bodies.Length, Allocator.Temp);
                for (int i = 0; i < Ids.Length; i++)
                    current[Ids[i].Id] = Bodies[i];
                for (int i = 0; i < World->Transitions.Length; i++)
                {
                    var contact = World->Events.Ptr[World->Transitions.Ptr[i]];
                    var before = contact.Kind == ContactKind.Leave && Previous.Length > 0;
                    var a = before ? Owner(Previous.AsArray(), contact.BodyA) : Owner(current, contact.BodyA);
                    var b = before ? Owner(Previous.AsArray(), contact.BodyB) : Owner(current, contact.BodyB);
                    Add(a, b, contact.BodyB, contact);
                    Add(b, a, contact.BodyA, contact);
                }
                Previous.Clear();
                Previous.AddRange(current);
            }

            static Entity Owner(NativeArray<Entity> owners, int body) => (uint)body < (uint)owners.Length ? owners[body] : Entity.Null;

            void Add(Entity listener, Entity other, int otherBody, in ContactEvent contact)
            {
                if (Events.HasBuffer(listener))
                    Events[listener].Add(new PyBodyEvent { Other = other, OtherBody = otherBody, Kind = contact.Kind, IsTrigger = contact.IsTrigger });
            }
        }

        EntityQuery listeners;
        EntityQuery bodies;
        BufferLookup<PyBodyEvent> events;
        NativeList<Entity> previous;

        internal void Create(ref SystemState state)
        {
            listeners = state.GetEntityQuery(ComponentType.ReadWrite<PyBodyEvent>());
            bodies = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>());
            events = state.GetBufferLookup<PyBodyEvent>();
            previous = new NativeList<Entity>(Allocator.Persistent);
        }

        internal void Dispose() => previous.Dispose();

        internal void Forget(ref SystemState state)
        {
            state.CompleteDependency();
            previous.Clear();
        }

        internal JobHandle Schedule(ref SystemState state, World* world, JobHandle dependsOn)
        {
            if (listeners.IsEmptyIgnoreFilter)
            {
                if (previous.IsCreated && previous.Length > 0) Forget(ref state);
                return dependsOn;
            }
            events.Update(ref state);
            var allocator = state.WorldUpdateAllocator;
            var listening = listeners.ToEntityListAsync(allocator, dependsOn, out var a);
            var owners = bodies.ToEntityListAsync(allocator, dependsOn, out var b);
            var ids = bodies.ToComponentDataListAsync<PyBody>(allocator, dependsOn, out var c);
            return new Deliver
            {
                World = world, Listeners = listening, Bodies = owners, Ids = ids, Previous = previous, Events = events
            }.Schedule(JobHandle.CombineDependencies(a, b, c));
        }
    }
}
#endif
