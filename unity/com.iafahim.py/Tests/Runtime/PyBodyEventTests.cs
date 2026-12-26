#if PY_ENTITIES && UNITY_5_3_OR_NEWER
using System;
using NUnit.Framework;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace Py.Unity
{
    public unsafe class PyBodyEventTests
    {
        global::Unity.Entities.World ecs = null!;
        PyWorld py;
        SystemHandle spawn;
        SystemHandle step;

        EntityManager Entities => ecs.EntityManager;

        [SetUp]
        public void Open()
        {
            ecs = new global::Unity.Entities.World("py events");
            py = PyWorld.Create(64);
            py.Value->Gravity = V3.Zero;
            Entities.AddComponentData(Entities.CreateEntity(), py);
            spawn = ecs.CreateSystem<PyBodySpawnSystem>();
            step = ecs.CreateSystem<PyStepSystem>();
        }

        [TearDown]
        public void Close()
        {
            ecs.Dispose();
            py.Dispose();
        }

        Entity Spawn(PyBodyMode mode, float x, bool publish)
        {
            var material = Material.Default;
            if (mode == PyBodyMode.Static) material.Response = CollisionResponse.RaiseTriggerEvents;
            var e = Entities.CreateEntity();
            Entities.AddComponentData(e, new PyBodyDefinition
            {
                Pose = new Pose(Q.Identity, new V3(x, 0f, 0f)),
                Size = new V3(0.5f, 0.5f, 0.5f),
                Material = material,
                Filter = Filter.Default,
                Shape = PyShapeKind.Box,
                Mode = mode,
                ReportTriggers = 1,
                PublishEvents = publish ? (byte)1 : (byte)0
            });
            Entities.AddComponentData(e, LocalTransform.FromPosition(new float3(x, 0f, 0f)));
            return e;
        }

        void Move(Entity e, float x) => Entities.SetComponentData(e, LocalTransform.FromPosition(new float3(x, 0f, 0f)));

        void Tick()
        {
            spawn.Update(ecs.Unmanaged);
            step.Update(ecs.Unmanaged);
            Entities.CompleteAllTrackedJobs();
        }

        PyBodyEvent[] Events(Entity e) => Entities.GetBuffer<PyBodyEvent>(e, true).AsNativeArray().ToArray();

        static void AssertOne(PyBodyEvent[] events, Entity other, byte kind)
        {
            Assert.AreEqual(1, events.Length);
            Assert.AreEqual(other, events[0].Other);
            Assert.AreEqual(kind, events[0].Kind);
            Assert.AreEqual(1, events[0].IsTrigger);
        }

        [Test]
        public void EnterAndLeaveReachBothEntitiesOnTheStepTheyHappen()
        {
            var vent = Spawn(PyBodyMode.Static, 0f, true);
            var raider = Spawn(PyBodyMode.Kinematic, 5f, true);
            Tick();
            Assert.AreEqual(0, Events(vent).Length);

            Move(raider, 0f);
            Tick();
            AssertOne(Events(vent), raider, ContactKind.Enter);
            AssertOne(Events(raider), vent, ContactKind.Enter);

            Tick();
            Assert.AreEqual(0, Events(vent).Length);
            Assert.AreEqual(0, Events(raider).Length);

            Move(raider, 5f);
            Tick();
            AssertOne(Events(vent), raider, ContactKind.Leave);
            AssertOne(Events(raider), vent, ContactKind.Leave);
        }

        [Test]
        public void OnlyBodiesThatAskGetABuffer()
        {
            var vent = Spawn(PyBodyMode.Static, 0f, true);
            var raider = Spawn(PyBodyMode.Kinematic, 0f, false);
            Tick();
            Assert.IsFalse(Entities.HasBuffer<PyBodyEvent>(raider));
            AssertOne(Events(vent), raider, ContactKind.Enter);
        }

        [Test]
        public void LeaveNamesTheBodyThatWasThereWhenItsIdIsReused()
        {
            var vent = Spawn(PyBodyMode.Static, 0f, true);
            var first = Spawn(PyBodyMode.Kinematic, 0f, false);
            Tick();
            int id = Entities.GetComponentData<PyBody>(first).Id;

            Entities.DestroyEntity(first);
            var second = Spawn(PyBodyMode.Kinematic, 0f, false);
            Tick();
            Assert.AreEqual(id, Entities.GetComponentData<PyBody>(second).Id);

            var events = Events(vent);
            Assert.AreEqual(2, events.Length);
            Assert.AreEqual(first, events[0].Other);
            Assert.AreEqual(ContactKind.Leave, events[0].Kind);
            Assert.AreEqual(second, events[1].Other);
            Assert.AreEqual(ContactKind.Enter, events[1].Kind);
        }

        [Test]
        public void DeliveryAllocatesNoManagedMemory()
        {
            Spawn(PyBodyMode.Static, 0f, true);
            var raider = Spawn(PyBodyMode.Kinematic, 5f, true);
            for (int i = 0; i < 20; i++)
            {
                Move(raider, i % 2 == 0 ? 0f : 5f);
                Tick();
            }

            long least = long.MaxValue;
            for (int window = 0; window < 5; window++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 20; i++)
                {
                    Move(raider, i % 2 == 0 ? 0f : 5f);
                    Tick();
                }
                least = Math.Min(least, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            Assert.AreEqual(0L, least);
        }
    }
}
#endif
