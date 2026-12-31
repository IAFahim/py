#if PY_ENTITIES && UNITY_5_3_OR_NEWER
using NUnit.Framework;
using Py.Character;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;
using UnityEngine.TestTools;

namespace Py.Unity
{
    public unsafe class PySetupSystemsTests
    {
        [Test]
        public void WorldGenerationDistinguishesReplacementsFromComponentCopies()
        {
            var first = PyWorld.Create(2);
            var second = PyWorld.Create(2);
            try
            {
                var copy = first;
                Assert.AreEqual(first.Generation, copy.Generation);
                Assert.AreNotEqual(first.Generation, second.Generation);
            }
            finally
            {
                second.Dispose();
                first.Dispose();
            }
        }

        [Test]
        public void BodyGenerationChangesOnlyForTheEntityThatGotANewBody()
        {
            var py = PyWorld.Create(4, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py body generation");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>() };
                var definition = new PyBodyDefinition
                {
                    Mode = PyBodyMode.Dynamic, Mass = 1f, Shape = PyShapeKind.Sphere, Size = V3.One,
                    Material = Material.Default, Filter = Filter.Default
                };
                var reused = Dynamic(entities, new float3(0f, 0f, 0f));
                var kept = Dynamic(entities, new float3(9f, 0f, 0f));
                entities.AddComponentData(reused, definition);
                entities.AddComponentData(kept, definition);
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                int body = entities.GetComponentData<PyBody>(reused).Id;
                int shape = py.Value->BodyRef(body).Shape;
                int first = entities.GetComponentData<PyBodyCleanup>(reused).Generation;
                int neighbor = entities.GetComponentData<PyBodyCleanup>(kept).Generation;
                Assert.AreNotEqual(0, first);
                Assert.AreNotEqual(first, neighbor);
                Tick(ecs, systems, 3, ref time);
                Assert.AreEqual(first, entities.GetComponentData<PyBodyCleanup>(reused).Generation);

                int last = first;
                for (int cycle = 0; cycle < 3; cycle++)
                {
                    entities.SetEnabled(reused, false);
                    Tick(ecs, systems, 1, ref time);
                    Assert.IsFalse(entities.HasComponent<PyBodyCleanup>(reused));
                    entities.SetEnabled(reused, true);
                    Tick(ecs, systems, 1, ref time);
                    Assert.AreEqual(body, entities.GetComponentData<PyBody>(reused).Id);
                    Assert.AreEqual(shape, py.Value->BodyRef(body).Shape);
                    int next = entities.GetComponentData<PyBodyCleanup>(reused).Generation;
                    Assert.Greater(next, last);
                    last = next;
                }

                entities.RemoveComponent<PyBody>(reused);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(body, entities.GetComponentData<PyBody>(reused).Id);
                Assert.Greater(entities.GetComponentData<PyBodyCleanup>(reused).Generation, last);
                Assert.AreEqual(neighbor, entities.GetComponentData<PyBodyCleanup>(kept).Generation);
            }
            finally
            {
                py.Dispose();
            }
        }

        const float Dt = 1f / 60f;

        [Test]
        public void ABatchThatFailsNeverGivesTheSameGenerationTwice()
        {
            var py = PyWorld.Create(8, 1);
            bool ignored = LogAssert.ignoreFailingMessages;
            try
            {
                using var ecs = new global::Unity.Entities.World("py failed spawn batch");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>() };
                PyBodies.MaterialIndex(ref *py.Value, Material.Default);
                while (py.Value->Materials.Length <= ushort.MaxValue) py.Value->AddMaterial(Material.Default);
                var definition = new PyBodyDefinition
                {
                    Mode = PyBodyMode.Dynamic, Mass = 1f, Shape = PyShapeKind.Sphere, Size = V3.One,
                    Material = Material.Default, Filter = Filter.Default
                };
                var spawned = Dynamic(entities, new float3(0f, 0f, 0f));
                var rejected = Dynamic(entities, new float3(9f, 0f, 0f));
                entities.AddComponentData(spawned, definition);
                definition.Material.Friction = 0.123f;
                entities.AddComponentData(rejected, definition);
                double time = 0;
                LogAssert.ignoreFailingMessages = true;
                try
                {
                    Tick(ecs, systems, 1, ref time);
                }
                catch (System.InvalidOperationException)
                {
                }
                LogAssert.ignoreFailingMessages = ignored;
                Assert.IsFalse(entities.HasComponent<PyBodyCleanup>(rejected), "the material table is full");
                int first = entities.GetComponentData<PyBodyCleanup>(spawned).Generation;
                entities.RemoveComponent<PyBodyDefinition>(rejected);
                entities.SetEnabled(spawned, false);
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.HasComponent<PyBodyCleanup>(spawned));
                entities.SetEnabled(spawned, true);
                Tick(ecs, systems, 1, ref time);
                Assert.Greater(entities.GetComponentData<PyBodyCleanup>(spawned).Generation, first);
                entities.CompleteAllTrackedJobs();
            }
            finally
            {
                LogAssert.ignoreFailingMessages = ignored;
                py.Dispose();
            }
        }

        static void Tick(global::Unity.Entities.World ecs, SystemHandle[] systems, int count, ref double time)
        {
            for (int i = 0; i < count; i++)
            {
                time += Dt;
                ecs.SetTime(new global::Unity.Core.TimeData(time, Dt));
                foreach (var system in systems) system.Update(ecs.Unmanaged);
                ecs.EntityManager.CompleteAllTrackedJobs();
            }
        }

        static Entity Dynamic(EntityManager entities, float3 position)
        {
            var e = entities.CreateEntity();
            entities.AddComponentData(e, LocalTransform.FromPositionRotation(position, quaternion.identity));
            return e;
        }

        static Entity Runner(EntityManager entities, PyCharacterAsset characterAsset, float x)
        {
            var character = Dynamic(entities, new float3(x, 0.05f, 0f));
            entities.AddComponentData(character, characterAsset.ToDefinition());
            entities.AddComponentData(character, characterAsset.ToControl());
            entities.AddComponentData(character, new PyCharacterInput { Move = new float3(1f, 0f, 0f) });
            entities.AddComponentData(character, new PyCharacterState());
            return character;
        }

        static Entity Vehicle(EntityManager entities, PyVehicleAsset vehicleAsset)
        {
            var car = Dynamic(entities, new float3(10f, 0.75f, 0f));
            entities.AddComponentData(car, vehicleAsset.ToDefinition());
            entities.AddComponentData(car, new PyVehicleInput { Throttle = 1f });
            entities.AddComponentData(car, new PyVehicleState());
            var wheels = entities.AddBuffer<PyWheel>(car);
            for (int i = 0; i < vehicleAsset.Wheels.Length; i++) wheels.Add(new PyWheel { Spec = vehicleAsset.ToWheel(i) });
            var table = entities.AddBuffer<PyVehicleTable>(car);
            for (int i = 0; i < vehicleAsset.TableLength; i++) table.Add(new PyVehicleTable { Value = vehicleAsset.TableValue(i) });
            return car;
        }

        static Entity Trigger(EntityManager entities)
        {
            var pad = Dynamic(entities, new float3(0f, 0f, 0f));
            var material = Material.Default;
            material.Response = CollisionResponse.RaiseTriggerEvents;
            entities.AddComponentData(pad, new PyBodyDefinition
            {
                Mode = PyBodyMode.Kinematic, Pose = Pose.Identity, Size = V3.One, Material = material, Filter = Filter.Default
            });
            entities.AddBuffer<PyTriggerEvent>(pad);
            return pad;
        }

        static void Edge(EntityManager entities, Entity listener, int index, Entity other, byte kind)
        {
            var edge = entities.GetBuffer<PyTriggerEvent>(listener)[index];
            Assert.AreEqual(other, edge.Other);
            Assert.AreEqual(kind, edge.Kind);
        }

        [Test]
        public void TriggerEdgesReachEachListenerOncePerFixedStepWithoutGarbage()
        {
            var py = PyWorld.Create(16, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py trigger delivery");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var pad = Trigger(entities);
                var actor = Deck(entities, 0f);
                entities.AddBuffer<PyTriggerEvent>(actor);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>(), ecs.CreateSystem<PyTriggerEventSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Edge(entities, pad, 0, actor, ContactKind.Enter);
                Edge(entities, actor, 0, pad, ContactKind.Enter);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(actor).Length);
                entities.SetComponentData(actor, LocalTransform.FromPositionRotation(new float3(20f, 0f, 0f), quaternion.identity));
                Tick(ecs, systems, 1, ref time);
                Edge(entities, pad, 0, actor, ContactKind.Leave);
                Edge(entities, actor, 0, pad, ContactKind.Leave);
                Tick(ecs, systems, 12, ref time);
                long start = System.GC.GetAllocatedBytesForCurrentThread();
                Tick(ecs, systems, 60, ref time);
                long bytes = System.GC.GetAllocatedBytesForCurrentThread() - start;
                Assert.AreEqual(0L, bytes);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(pad).Length);
            }
            finally
            {
                py.Dispose();
            }
        }

        [Test]
        public void TriggerLeaveUsesSubscriptionsAtDelivery()
        {
            var py = PyWorld.Create(16, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py trigger subscriptions");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var pad = Trigger(entities);
                var actor = Deck(entities, 0f);
                entities.AddBuffer<PyContactEvent>(actor);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>(), ecs.CreateSystem<PyTriggerEventSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Edge(entities, pad, 0, actor, ContactKind.Enter);
                Assert.AreEqual(0, entities.GetBuffer<PyContactEvent>(actor).Length);
                entities.RemoveComponent<PyTriggerEvent>(pad);
                entities.AddBuffer<PyTriggerEvent>(actor);
                entities.SetComponentData(actor, LocalTransform.FromPositionRotation(new float3(20f, 0f, 0f), quaternion.identity));
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(actor).Length);
                Edge(entities, actor, 0, pad, ContactKind.Leave);
                Assert.AreEqual(0, entities.GetBuffer<PyContactEvent>(actor).Length);
                entities.AddBuffer<PyTriggerEvent>(pad);
                entities.SetComponentData(actor, LocalTransform.FromPositionRotation(new float3(0f, 0f, 0f), quaternion.identity));
                Tick(ecs, systems, 1, ref time);
                Edge(entities, pad, 0, actor, ContactKind.Enter);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(actor).Length);
                Edge(entities, actor, 0, pad, ContactKind.Enter);
            }
            finally
            {
                py.Dispose();
            }
        }

        [Test]
        public void TriggerLeaveKeepsDestroyedOwnerAcrossSameTickSlotReuse()
        {
            var py = PyWorld.Create(16, 1);
            var replacement = PyWorld.Create(16, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py trigger reuse");
                var entities = ecs.EntityManager;
                var holder = entities.CreateEntity();
                entities.AddComponentData(holder, py);
                var pad = Trigger(entities);
                var survivor = Trigger(entities);
                entities.SetComponentData(survivor, LocalTransform.FromPosition(new float3(40f, 0f, 0f)));
                var partner = Deck(entities, 40f);
                entities.AddBuffer<PyTriggerEvent>(partner);
                var old = Deck(entities, 0f);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>(), ecs.CreateSystem<PyTriggerEventSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Edge(entities, pad, 0, old, ContactKind.Enter);
                int id = entities.GetComponentData<PyBody>(old).Id;
                entities.DestroyEntity(old);
                var next = Deck(entities, 0f);
                entities.AddBuffer<PyTriggerEvent>(next);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyBody>(next).Id, "same tick body slot reuse");
                Assert.IsFalse(entities.Exists(old));
                Assert.AreEqual(2, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Edge(entities, pad, 0, old, ContactKind.Leave);
                Edge(entities, pad, 1, next, ContactKind.Enter);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(next).Length);
                Edge(entities, next, 0, pad, ContactKind.Enter);
                entities.SetEnabled(holder, false);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(pad).Length, "disabled world pad");
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(next).Length, "disabled world replacement body");
                py.Dispose();
                entities.SetComponentData(holder, replacement);
                entities.SetEnabled(holder, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Edge(entities, pad, 0, next, ContactKind.Enter);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(survivor).Length);
                Edge(entities, survivor, 0, partner, ContactKind.Enter);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(partner).Length);
                Edge(entities, partner, 0, survivor, ContactKind.Enter);
                entities.SetEnabled(next, false);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Edge(entities, pad, 0, next, ContactKind.Leave);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(next).Length, "disabled body received leave");
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(survivor).Length);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(partner).Length);
                entities.SetEnabled(next, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Edge(entities, pad, 0, next, ContactKind.Enter);
                Assert.AreEqual(1, entities.GetBuffer<PyTriggerEvent>(next).Length);
                Edge(entities, next, 0, pad, ContactKind.Enter);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(pad).Length);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(next).Length);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(survivor).Length);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(partner).Length);
            }
            finally
            {
                py.Dispose();
                replacement.Dispose();
            }
        }

        [Test]
        public void SolidEdgesReachOnlyContactBuffersAndKeepTheRetiredEntity()
        {
            var py = PyWorld.Create(16, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py solid delivery");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var floor = entities.CreateEntity();
                var material = Material.Default;
                material.Response = CollisionResponse.CollideRaiseEvents;
                entities.AddComponentData(floor, new PyBodyDefinition
                {
                    Shape = PyShapeKind.Sphere, Pose = Pose.Identity, Size = V3.One, Material = material, Filter = Filter.Default
                });
                entities.AddBuffer<PyContactEvent>(floor);
                entities.AddBuffer<PyTriggerEvent>(floor);
                var actor = Dynamic(entities, new float3(0f, 2f, 0f));
                entities.AddComponentData(actor, new PyBodyDefinition
                {
                    Mode = PyBodyMode.Dynamic, Mass = 1f, Shape = PyShapeKind.Sphere, Size = V3.One,
                    Material = Material.Default, Filter = Filter.Default
                });
                entities.AddBuffer<PyContactEvent>(actor);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>(), ecs.CreateSystem<PyTriggerEventSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(floor).Length);
                Assert.AreEqual(1, entities.GetBuffer<PyContactEvent>(floor).Length);
                var enter = entities.GetBuffer<PyContactEvent>(floor)[0];
                Assert.AreEqual(actor, enter.Other);
                Assert.AreEqual(ContactKind.Enter, enter.Kind);
                Assert.AreEqual(floor, entities.GetBuffer<PyContactEvent>(actor)[0].Other);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyContactEvent>(floor).Length);
                entities.DestroyEntity(actor);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0, entities.GetBuffer<PyTriggerEvent>(floor).Length);
                Assert.AreEqual(1, entities.GetBuffer<PyContactEvent>(floor).Length);
                var leave = entities.GetBuffer<PyContactEvent>(floor)[0];
                Assert.AreEqual(actor, leave.Other);
                Assert.AreEqual(ContactKind.Leave, leave.Kind);
            }
            finally
            {
                py.Dispose();
            }
        }

        static Entity Deck(EntityManager entities, float x)
        {
            var deck = Dynamic(entities, new float3(x, 0f, 0f));
            entities.AddComponentData(deck, new PyBodyDefinition
            {
                Mode = PyBodyMode.Kinematic,
                Center = new V3(0f, -0.25f, 0f),
                Size = new V3(4f, 0.25f, 4f),
                Material = Material.Default,
                Filter = Filter.Default
            });
            return deck;
        }

        static Entity Rider(EntityManager entities, PyCharacterAsset asset)
        {
            var rider = Runner(entities, asset, 2f);
            entities.SetComponentData(rider, new PyCharacterInput());
            return rider;
        }

        public enum StaticFloorCase { Initial, Later, Replacement }

        [TestCase(false, 1, StaticFloorCase.Initial)]
        [TestCase(true, 1, StaticFloorCase.Initial)]
        [TestCase(false, 4, StaticFloorCase.Initial)]
        [TestCase(true, 4, StaticFloorCase.Initial)]
        [TestCase(false, 1, StaticFloorCase.Later)]
        [TestCase(true, 1, StaticFloorCase.Later)]
        [TestCase(false, 4, StaticFloorCase.Later)]
        [TestCase(true, 4, StaticFloorCase.Later)]
        [TestCase(false, 1, StaticFloorCase.Replacement)]
        [TestCase(true, 1, StaticFloorCase.Replacement)]
        [TestCase(false, 4, StaticFloorCase.Replacement)]
        [TestCase(true, 4, StaticFloorCase.Replacement)]
        public void StaticFloorsAreReadyBeforeTheFirstCharacterQuery(bool requests, int requestedWorkerLimit, StaticFloorCase scenario)
        {
            var py = PyWorld.Create(128, requestedWorkerLimit);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py static floor readiness");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                Floor(0f);
                var first = Stationary(0f);
                Entity secondFloor = Entity.Null, second = Entity.Null;
                if (scenario == StaticFloorCase.Replacement)
                {
                    secondFloor = Floor(20f);
                    second = Stationary(20f);
                }
                if (requestedWorkerLimit > 1)
                    for (int i = 0; i < 64; i++) Stationary(100f + 3f * i);
                var spawn = ecs.CreateSystem<PyBodySpawnSystem>();
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                var systems = new[] { spawn, controller, step };
                double time = 0;
                long expectedTicks = scenario == StaticFloorCase.Initial ? 1 : 12;
                Tick(ecs, systems, (int)expectedTicks, ref time);
                Grounded(first, 0f);
                int neighborBody = entities.GetComponentData<PyBody>(first).Id;
                if (scenario == StaticFloorCase.Later)
                {
                    Floor(20f);
                    second = Stationary(20f);
                    Tick(ecs, systems, 1, ref time);
                    expectedTicks++;
                    Grounded(second, 20f);
                }
                else if (scenario == StaticFloorCase.Replacement)
                {
                    Grounded(second, 20f);
                    int retired = entities.GetComponentData<PyBody>(secondFloor).Id;
                    entities.DestroyEntity(secondFloor);
                    var replacement = Floor(40f);
                    var third = Stationary(40f);
                    Tick(ecs, systems, 1, ref time);
                    expectedTicks++;
                    Assert.AreEqual(retired, entities.GetComponentData<PyBody>(replacement).Id);
                    var state = entities.GetComponentData<PyCharacterState>(second);
                    Assert.IsFalse(state.IsGrounded);
                    Assert.Less(state.Velocity.y, 0f);
                    Assert.Less(entities.GetComponentData<LocalTransform>(second).Position.y, CharacterConstants.CollisionOffset);
                    Grounded(third, 40f);
                }
                Assert.AreEqual(neighborBody, entities.GetComponentData<PyBody>(first).Id);
                Grounded(first, 0f);
                Assert.AreEqual(expectedTicks, py.Value->Tick);

                Tick(ecs, systems, 12, ref time);
                expectedTicks += 12;
                int broadphase = py.Value->BroadphaseStamp;
                ulong statics = py.Value->StaticTreeStamp;
                ecs.SetTime(new global::Unity.Core.TimeData(time += Dt, Dt));
                spawn.Update(ecs.Unmanaged);
                controller.Update(ecs.Unmanaged);
                entities.CompleteAllTrackedJobs();
                Assert.AreEqual(expectedTicks, py.Value->Tick);
                Assert.AreEqual(broadphase, py.Value->BroadphaseStamp);
                Assert.AreEqual(statics, py.Value->StaticTreeStamp);
                step.Update(ecs.Unmanaged);
                entities.CompleteAllTrackedJobs();
                expectedTicks++;
                Assert.AreEqual(expectedTicks, py.Value->Tick);

                long before = System.GC.GetAllocatedBytesForCurrentThread();
                Tick(ecs, systems, 60, ref time);
                long bytes = System.GC.GetAllocatedBytesForCurrentThread() - before;
                Assert.AreEqual(0L, bytes);
                Assert.AreEqual(expectedTicks + 60, py.Value->Tick);
                Grounded(first, 0f);

                Entity Floor(float x)
                {
                    var floor = Dynamic(entities, new float3(x, 0f, 0f));
                    entities.AddComponentData(floor, new PyBodyDefinition
                    {
                        Mode = PyBodyMode.Static, Pose = new Pose(Q.Identity, new V3(x, 0f, 0f)),
                        Center = new V3(0f, -0.5f, 0f), Size = new V3(4f, 0.5f, 4f),
                        Material = Material.Default, Filter = Filter.Default
                    });
                    return floor;
                }

                Entity Stationary(float x)
                {
                    var actor = Runner(entities, asset, x);
                    entities.SetComponentData(actor, LocalTransform.FromPosition(new float3(x, 0f, 0f)));
                    entities.SetComponentData(actor, new PyCharacterInput());
                    if (requests)
                        entities.AddComponentData(actor, new PyCharacterCapsuleRequest
                        {
                            Shape = CharacterConstants.None, Applied = CharacterConstants.None
                        });
                    return actor;
                }

                void Grounded(Entity actor, float x)
                {
                    var state = entities.GetComponentData<PyCharacterState>(actor);
                    var position = entities.GetComponentData<LocalTransform>(actor).Position;
                    Assert.IsTrue(state.IsGrounded, $"Expected ground at {position}; velocity {state.Velocity}.");
                    Assert.AreEqual(x, position.x, 0.0001f);
                    Assert.AreEqual(CharacterConstants.CollisionOffset, position.y, 0.0001f);
                    Assert.AreEqual(0f, position.z, 0.0001f);
                    Assert.AreEqual(0f, state.Velocity.y, 0.0001f);
                    Assert.Greater(state.GroundNormal.y, 0.99f);
                }
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void RemovingOnlyAStaticFloorRefreshesBeforeTheNextCharacterQuery()
        {
            var py = PyWorld.Create(32, 1);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py static floor removal");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var floor = Dynamic(entities, float3.zero);
                entities.AddComponentData(floor, new PyBodyDefinition
                {
                    Mode = PyBodyMode.Static, Pose = new Pose(Q.Identity, V3.Zero),
                    Center = new V3(0f, -0.5f, 0f), Size = new V3(4f, 0.5f, 4f),
                    Material = Material.Default, Filter = Filter.Default
                });
                var actor = Runner(entities, asset, 0f);
                entities.SetComponentData(actor, LocalTransform.FromPosition(float3.zero));
                entities.SetComponentData(actor, new PyCharacterInput());
                var spawn = ecs.CreateSystem<PyBodySpawnSystem>();
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                var systems = new[] { spawn, controller, step };
                double time = 0;
                Tick(ecs, systems, 2, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(actor).IsGrounded);

                entities.DestroyEntity(floor);
                ecs.SetTime(new global::Unity.Core.TimeData(time += Dt, Dt));
                spawn.Update(ecs.Unmanaged);
                Assert.IsTrue(py.Value->StaticTreeCurrent);
                controller.Update(ecs.Unmanaged);
                step.Update(ecs.Unmanaged);
                entities.CompleteAllTrackedJobs();

                var state = entities.GetComponentData<PyCharacterState>(actor);
                Assert.IsFalse(state.IsGrounded);
                Assert.Less(state.Velocity.y, 0f);
                Assert.Less(entities.GetComponentData<LocalTransform>(actor).Position.y, CharacterConstants.CollisionOffset);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void ExplicitSpawnOrderSurvivesReversedCreationAndMixedArchetypes(bool reverse)
        {
            var py = PyWorld.Create(96, 1);
            var person = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var vehicle = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py ordered spawn");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var actors = new Entity[12];
                for (int j = 0; j < actors.Length; j++)
                {
                    int index = reverse ? actors.Length - 1 - j : j;
                    var e = actors[index] = index < 4 ? Deck(entities, 20f * index) :
                        index < 8 ? Runner(entities, person, 20f * index) : Vehicle(entities, vehicle);
                    if (index >= 8) entities.SetComponentData(e, LocalTransform.FromPosition(new float3(20f * index, 1f, 0f)));
                    if ((index & 1) == 0) entities.AddComponent<OrderedTag>(e);
                    entities.AddComponentData(e, new PySpawnOrder { Value = index * 3 - 18 });
                }
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyCharacterSystem>(),
                    ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 3, ref time);
                for (int i = 0; i < actors.Length; i++)
                    Assert.AreEqual(i, entities.GetComponentData<PyBody>(actors[i]).Id);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(person);
                Object.DestroyImmediate(vehicle);
            }
        }

        public struct OrderedTag : IComponentData { }

        [TestCase(1)]
        [TestCase(4)]
        public void DrivenDeckIsReadOnceBeforeCharactersAndCarriesRiderUntilJump(int workers)
        {
            var py = PyWorld.Create(96, workers);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py driven deck");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var deck = Deck(entities, 0f);
                var rider = Rider(entities, asset);
                if (workers > 1)
                    for (int i = 0; i < 64; i++) Runner(entities, asset, 50f + 2f * i);
                var spawn = ecs.CreateSystem<PyBodySpawnSystem>();
                var characters = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                var systems = new[] { spawn, characters, step };
                double time = 0;
                Tick(ecs, systems, 20, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                int id = entities.GetComponentData<PyBody>(deck).Id;
                entities.SetComponentData(deck, LocalTransform.FromPosition(new float3(0.1f, 0f, 0f)));
                ecs.SetTime(new global::Unity.Core.TimeData(time += Dt, Dt));
                spawn.Update(ecs.Unmanaged);
                entities.SetComponentData(deck, LocalTransform.FromPosition(new float3(50f, 0f, 0f)));
                characters.Update(ecs.Unmanaged);
                step.Update(ecs.Unmanaged);
                entities.CompleteDependencyBeforeRW<PyWorld>();
                Assert.AreEqual(0.1f, py.Value->BodyRef(id).Pose.pos.x, 0.0001f);
                Assert.AreEqual(2.1f, entities.GetComponentData<LocalTransform>(rider).Position.x, 0.002f);
                for (int i = 1; i <= 60; i++)
                {
                    var target = new Pose(M.AxisAngle(V3.Up, i * (1.5707963f / 60f)), new V3(0.1f + i * 0.1f, 0f, 0f));
                    entities.SetComponentData(deck, LocalTransform.FromPositionRotation(target.pos.ToUnity(), target.rot.ToUnity()));
                    Tick(ecs, systems, 1, ref time);
                    var expected = target.Apply(new V3(2f, 0f, 0f));
                    var at = entities.GetComponentData<LocalTransform>(rider).Position;
                    Assert.AreEqual(expected.x, at.x, 0.002f);
                    Assert.AreEqual(expected.z, at.z, 0.002f);
                    Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                }
                var rotation = entities.GetComponentData<LocalTransform>(deck).Rotation;
                entities.SetComponentData(deck, LocalTransform.FromPositionRotation(new float3(6.2f, 0f, 0f), rotation));
                entities.SetComponentData(rider, new PyCharacterInput { Jump = true });
                Tick(ecs, systems, 1, ref time);
                var state = entities.GetComponentData<PyCharacterState>(rider);
                Assert.IsFalse(state.IsGrounded);
                Assert.AreEqual(6f, state.Velocity.x, 0.1f);
                entities.SetComponentData(deck, LocalTransform.FromPosition(new float3(-10f, 0f, 0f)));
                Tick(ecs, systems, 1, ref time);
                var airborne = entities.GetComponentData<LocalTransform>(rider).Position;
                Assert.Greater(airborne.x, 6.2f);
                Assert.Greater(airborne.y, 0.1f);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void ProfiledRiderCanJumpCatchAndReleaseARopeOnARecycledDeck(bool batch)
        {
            var py = PyWorld.Create(32);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var profile = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py attached rope");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var deck = Deck(entities, 0f);
                var extra = batch ? Deck(entities, 90f) : Entity.Null;
                var rider = Rider(entities, asset);
                var anchor = entities.CreateEntity();
                var local = new V3(1f, 7f, 0f);
                entities.AddComponentData(anchor, new PyRopeAnchor { Body = deck, Point = local, RequiresBody = true });
                entities.AddComponentData(rider, profile.ToDefinition(asset.ToDefinition(), asset.ToControl()));
                entities.AddComponentData(rider, new PyPlatformerInput());
                entities.AddComponentData(rider, new PyPlatformerState());
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 20, ref time);
                int id = entities.GetComponentData<PyBody>(deck).Id;
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                entities.SetComponentData(rider, new PyCharacterInput { Jump = true });
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(rider).Jump);
                entities.SetComponentData(rider, new PyPlatformerInput { Pressed = PlatformerButtons.Interact });
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(PlatformerButtons.None, entities.GetComponentData<PyPlatformerInput>(rider).Pressed);
                var target = new Pose(M.AxisAngle(V3.Up, 0.2f), V3.Right * 0.1f);
                entities.SetComponentData(deck, LocalTransform.FromPositionRotation(target.pos.ToUnity(), target.rot.ToUnity()));
                Tick(ecs, systems, 1, ref time);
                var state = entities.GetComponentData<PyPlatformerState>(rider).Value;
                Assert.AreEqual(PlatformerMode.Rope, state.Mode);
                Assert.AreEqual(id, state.AnchorBody);
                Assert.Less(M.Length(state.Anchor - target.Apply(local)), 0.0001f);

                entities.SetEnabled(deck, false);
                if (batch) entities.DestroyEntity(extra);
                var replacement = Deck(entities, 50f);
                var other = batch ? Deck(entities, 80f) : Entity.Null;
                Tick(ecs, systems, 1, ref time);
                Assert.IsTrue(entities.GetComponentData<PyBody>(replacement).Id == id || (batch && entities.GetComponentData<PyBody>(other).Id == id));
                state = entities.GetComponentData<PyPlatformerState>(rider).Value;
                Assert.AreEqual(PlatformerMode.Air, state.Mode);
                Assert.IsFalse(state.Anchored);
                Assert.AreEqual(2f, entities.GetComponentData<LocalTransform>(rider).Position.x, 1f);

                var zone = entities.CreateEntity();
                entities.AddComponentData(zone, new PyPlatformerZone
                {
                    Kind = PyPlatformerZoneKind.Water, Region = new Aabb(new V3(-10f), new V3(10f)), Filter = Filter.Default
                });
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(PlatformerMode.Swim, entities.GetComponentData<PyPlatformerState>(rider).Value.Mode);
                entities.DestroyEntity(zone);
                entities.SetEnabled(rider, false);
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.HasComponent<PyBody>(rider));
                entities.SetEnabled(rider, true);
                Tick(ecs, systems, 1, ref time);
                state = entities.GetComponentData<PyPlatformerState>(rider).Value;
                Assert.AreEqual(PlatformerMode.Air, state.Mode);
                Assert.IsFalse(state.Anchored);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
                Object.DestroyImmediate(profile);
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void RecycledDeckCannotCarryFormerRiderToReplacement(bool disabled)
        {
            var py = PyWorld.Create(16);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py recycled deck");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var deck = Deck(entities, 0f);
                var rider = Rider(entities, asset);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 20, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                int id = entities.GetComponentData<PyBody>(deck).Id;
                if (disabled) entities.SetEnabled(deck, false);
                else entities.DestroyEntity(deck);
                var other = Deck(entities, 50f);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyBody>(other).Id);
                Assert.IsFalse(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                Assert.AreEqual(2f, entities.GetComponentData<LocalTransform>(rider).Position.x, 0.001f);
                if (!disabled) return;
                entities.SetEnabled(deck, true);
                Tick(ecs, systems, 5, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                entities.SetComponentData(deck, LocalTransform.FromPosition(new float3(0.25f, 0f, 0f)));
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(2.25f, entities.GetComponentData<LocalTransform>(rider).Position.x, 0.002f);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void RecreatingOwnedWorldDropsDeckHistoryAndFreesTrackingBuffers()
        {
            long live = PyMemory.Live;
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py deck ownership");
                var entities = ecs.EntityManager;
                var owner = entities.CreateEntity();
                var settings = new PyWorldSettings { Capacity = 16, Gravity = new V3(0f, -9.81f, 0f), SolverIterations = 4, Substeps = 1 };
                entities.AddComponentData(owner, settings);
                var deck = Deck(entities, 0f);
                var rider = Rider(entities, asset);
                var systems = new[]
                {
                    ecs.CreateSystem<PyWorldBootstrapSystem>(), ecs.CreateSystem<PyBodySpawnSystem>(),
                    ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyStepSystem>()
                };
                double time = 0;
                Tick(ecs, systems, 20, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                entities.DestroyEntity(owner);
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.HasComponent<PyDriven>(deck));
                Assert.IsFalse(entities.HasComponent<PyBody>(rider));
                entities.SetComponentData(deck, LocalTransform.FromPosition(new float3(80f, 0f, 0f)));
                entities.AddComponentData(entities.CreateEntity(), settings);
                Tick(ecs, systems, 1, ref time);
                Assert.IsTrue(entities.HasComponent<PyDriven>(deck));
                Assert.IsFalse(entities.GetComponentData<PyCharacterState>(rider).IsGrounded);
                Assert.AreEqual(2f, entities.GetComponentData<LocalTransform>(rider).Position.x, 0.001f);
            }
            finally
            {
                Object.DestroyImmediate(asset);
            }
            Assert.AreEqual(live, PyMemory.Live);
        }

        [Test]
        public void ControllersPublishWorldWriteDependencies()
        {
            var py = PyWorld.Create(16, 1);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var car = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py controller chain");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var runner = Runner(entities, actor, -5f);
                var vehicle = Vehicle(entities, car);
                var systems = new[] { ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 2, ref time);
                using var worlds = entities.CreateEntityQuery(ComponentType.ReadOnly<PyWorld>());
                entities.SetComponentData(runner, new PyCharacterInput { Jump = true });
                var before = default(JobHandle);
                foreach (var system in systems)
                {
                    system.Update(ecs.Unmanaged);
                    var after = ecs.Unmanaged.ResolveSystemStateRef(system).Dependency;
                    Assert.AreNotEqual(default(JobHandle), after);
                    Assert.AreNotEqual(before, after);
                    Assert.AreEqual(after, worlds.GetDependency());
#if ENABLE_UNITY_COLLECTIONS_CHECKS && UNITY_7000_0_OR_NEWER
                    if (!before.Equals(default(JobHandle)) && global::Unity.Jobs.LowLevel.Unsafe.JobsUtility.JobDebuggerEnabled)
                        Assert.IsTrue(JobHandle.CheckFenceIsDependencyOrDidSyncFence(before, after));
#endif
                    before = after;
                }
                worlds.CompleteDependency();
                Assert.AreEqual(3, py.Value->Tick);
                Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(runner).Jump);
                Assert.Greater(entities.GetComponentData<PyVehicleState>(vehicle).State.Gear, 0);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(car);
            }
        }

        [Test]
        public void WorkerRangesReplayEveryTickIncludingSharedContacts()
        {
            CollectionAssert.AreEqual(ControllerTrace(1), ControllerTrace(4));
        }

        [Test]
        public void GrowingWorkerScratchBetweenUpdatesKeepsTheSameResult()
        {
            long live = PyMemory.Live;
            var serial = UpdateWithLimits(new[] { 1, 1, 1, 1, 1 });
            Assert.AreEqual(serial, UpdateWithLimits(new[] { 2, 4, 1, 3, 4 }));
            Assert.AreEqual(live, PyMemory.Live);
        }

        static ulong UpdateWithLimits(int[] limits)
        {
            var py = PyWorld.Create(200, limits[0]);
            var asset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py worker limit changes");
                var entities = ecs.EntityManager;
                var owner = entities.CreateEntity();
                entities.AddComponentData(owner, py);
                int floor = py.Value->Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(400f, 0.5f, 20f), Q.Identity);
                py.Value->AddStatic(floor, Pose.Identity, Filter.Default);
                for (int i = 0; i < 193; i++) Runner(entities, asset, i * 2f);
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                int tick = 0;
                foreach (int limit in limits)
                {
                    py.Workers = limit;
                    entities.SetComponentData(owner, py);
                    for (int i = 0; i < 12; i++)
                    {
                        ecs.SetTime(new global::Unity.Core.TimeData(++tick * Dt, Dt));
                        controller.Update(ecs.Unmanaged);
                        step.Update(ecs.Unmanaged);
                    }
                }
                entities.CompleteDependencyBeforeRW<PyWorld>();
                Assert.AreEqual(tick, py.Value->Tick);
                return py.Value->Digest();
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void CrossingRunnerAndCarReplayTheImpactAcrossWorkerCounts()
        {
            CollectionAssert.AreEqual(ControllerTrace(1, true), ControllerTrace(4, true));
        }

        static ulong[] ControllerTrace(int workers, bool crossing = false)
        {
            int players = crossing ? 65 : 193, cars = crossing ? 17 : 49, frames = crossing ? 420 : 120;
            var py = PyWorld.Create(320, workers);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var asset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py worker replay");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var world = py.Value;
                int floor = world->Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(350f, 0.5f, 350f), Q.Identity);
                world->AddStatic(floor, Pose.Identity, Filter.Default);
                int crate = world->Shapes.AddBox(V3.Zero, new V3(0.45f, 0.45f, 0.45f), Q.Identity);
                for (int i = 0; !crossing && i < 32; i++)
                    world->AddDynamic(crate, new Pose(Q.Identity, new V3(-50f, 0.46f, 2f * i)), 10f, Filter.Default);
                var runners = new Entity[players];
                var vehicles = new Entity[cars];
                for (int i = 0; i < players; i++)
                {
                    var e = runners[i] = Runner(entities, actor, 0f);
                    if (crossing)
                    {
                        entities.SetComponentData(e, LocalTransform.FromPosition(new float3(-60f, 0.05f, 2f * i)));
                        continue;
                    }
                    float side = i < 97 ? -1f : 1f;
                    entities.SetComponentData(e, LocalTransform.FromPosition(new float3(-50f + side * 2f, 0.05f, 2f * (i % 97))));
                    entities.SetComponentData(e, new PyCharacterInput { Move = new float3(-side, 0f, 0f) });
                }
                for (int i = 0; i < cars; i++)
                {
                    var e = vehicles[i] = Vehicle(entities, asset);
                    var position = crossing ? new float3(5f + 6f * i, 0.75f, 0f) : new float3(4f + 5f * i, 0.8f, 0f);
                    entities.SetComponentData(e, LocalTransform.FromPosition(position));
                }
                var systems = new[] { ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                var trace = new ulong[frames];
                double time = 0;
                int car = -1, pedestrian = -1;
                bool impact = false;
                for (int i = 0; i < frames; i++)
                {
                    if (!crossing && i == 47)
                        for (int j = 0; j < players; j += 7) entities.SetComponentData(runners[j], new PyCharacterInput { Jump = true });
                    if (!crossing && i == 68)
                        for (int j = 0; j < cars; j += 3) entities.SetComponentData(vehicles[j], new PyVehicleInput { Steering = 0.35f, Brake = 0.8f });
                    Tick(ecs, systems, 1, ref time);
                    if (crossing && i == 0)
                    {
                        car = entities.GetComponentData<PyBody>(vehicles[0]).Id;
                        pedestrian = entities.GetComponentData<PyBody>(runners[56]).Id;
                        world->BodyRef(car).Flags |= BodyFlags.ReportContacts;
                    }
                    for (int j = 0; j < world->Events.Length; j++)
                    {
                        var contact = world->Events.Ptr[j];
                        if ((contact.BodyA == car && contact.BodyB == pedestrian) || (contact.BodyB == car && contact.BodyA == pedestrian)) impact = true;
                    }
                    ulong hash = world->Digest();
                    for (int j = 0; j < players; j++)
                    {
                        var state = entities.GetComponentData<PyCharacterState>(runners[j]);
                        hash = PyHash.Mix(hash ^ math.asuint(state.Velocity.x) ^ ((ulong)math.asuint(state.Velocity.y) << 32));
                    }
                    for (int j = 0; j < cars; j++)
                    {
                        var wheels = entities.GetBuffer<PyWheel>(vehicles[j], true);
                        for (int w = 0; w < wheels.Length; w++) hash = PyHash.Mix(hash ^ math.asuint(wheels[w].State.AngularVelocity));
                    }
                    trace[i] = hash;
                }
                if (crossing) Assert.IsTrue(impact);
                Assert.AreEqual(frames, world->Tick);
                Assert.Greater(entities.GetComponentData<LocalTransform>(vehicles[1]).Position.z, 1f);
                return trace;
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(asset);
            }
        }

        [TestCase(1, 1, 1)]
        [TestCase(192, 48, 1)]
        [TestCase(192, 48, 4)]
        public void MixedControllerChunksKeepInputsAndWheelState(int players, int cars, int workers)
        {
            const int Frames = 120;
            var py = PyWorld.Create(players + cars + 4, workers);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var asset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py mixed controller chunks");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var world = py.Value;
                int floor = world->Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(600f, 0.5f, 600f), Q.Identity);
                world->AddStatic(floor, Pose.Identity, Filter.Default);
                var runners = new Entity[players];
                var vehicles = new Entity[cars];
                for (int i = 0; i < players; i++)
                {
                    var e = runners[i] = Runner(entities, actor, 0f);
                    entities.SetComponentData(e, LocalTransform.FromPosition(new float3(-60f, 0.05f, 2f * i)));
                    entities.SetComponentData(e, new PyCharacterInput { Move = new float3((i & 1) == 0 ? 1f : -1f, 0f, 0f) });
                    if ((i & 2) == 0) entities.AddComponent<PyWorldSettings>(e);
                }
                for (int i = 0; i < cars; i++)
                {
                    var e = vehicles[i] = Vehicle(entities, asset);
                    entities.SetComponentData(e, LocalTransform.FromPosition(new float3(5f + 6f * i, 0.75f, 0f)));
                    if ((i & 1) != 0) entities.SetComponentData(e, new PyVehicleInput { Brake = 1f });
                    if ((i & 2) == 0) entities.AddComponent<PyWorldSettings>(e);
                }
                var systems = new[] { ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 60, ref time);
                long[] submit = new long[Frames];
                long[] total = new long[Frames];
                long start = System.Diagnostics.Stopwatch.GetTimestamp();
                long allocated = System.GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < Frames; i++)
                {
                    time += Dt;
                    ecs.SetTime(new global::Unity.Core.TimeData(time, Dt));
                    start = System.Diagnostics.Stopwatch.GetTimestamp();
                    foreach (var system in systems) system.Update(ecs.Unmanaged);
                    submit[i] = System.Diagnostics.Stopwatch.GetTimestamp() - start;
                    entities.CompleteAllTrackedJobs();
                    total[i] = System.Diagnostics.Stopwatch.GetTimestamp() - start;
                }
                long bytes = System.GC.GetAllocatedBytesForCurrentThread() - allocated;
                System.Array.Sort(submit);
                System.Array.Sort(total);
                double micros = 1e6 / System.Diagnostics.Stopwatch.Frequency;
                Debug.Log($"PY_CONTROL players={players} cars={cars} workers={workers} submit_us={submit[Frames / 2] * micros:F2} wall_us={total[Frames / 2] * micros:F2} p95_us={total[Frames * 95 / 100] * micros:F2} gc={bytes} digest={world->Digest():X16}");
                Assert.AreEqual(0L, bytes);
                for (int i = 0; i < players; i++)
                {
                    var velocity = entities.GetComponentData<PyCharacterState>(runners[i]).Velocity.x;
                    Assert.Greater((i & 1) == 0 ? velocity : -velocity, 0f);
                }
                for (int i = 0; i < cars; i++)
                {
                    var position = entities.GetComponentData<LocalTransform>(vehicles[i]).Position;
                    var wheels = entities.GetBuffer<PyWheel>(vehicles[i], true);
                    Assert.AreEqual(asset.Wheels.Length, wheels.Length);
                    int direction = (i & 1) == 0 ? 1 : -1;
                    Assert.Greater(direction * position.z, 2f);
                    Assert.Greater(direction * entities.GetComponentData<PyVehicleState>(vehicles[i]).State.Gear, 0);
                    for (int w = 0; w < wheels.Length; w++) Assert.Greater(direction * wheels[w].State.AngularVelocity, 1f);
                }
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void AmbiguousCallerWorldsPauseSpawningControlsAndJobs()
        {
            var py = PyWorld.Create(16);
            var other = PyWorld.Create(16);
            var playerAsset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var carAsset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py world conflict");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var duplicate = entities.CreateEntity();
                entities.AddComponentData(duplicate, other);
                var crate = entities.CreateEntity();
                entities.AddComponentData(crate, new PyBodyDefinition { Pose = Pose.Identity, Size = V3.One, Material = Material.Default, Filter = Filter.Default });
                var player = Runner(entities, playerAsset, -10f);
                var car = Vehicle(entities, carAsset);
                var systems = new[]
                {
                    ecs.CreateSystem<PyBodySpawnSystem>(),
                    ecs.CreateSystem<PyCharacterSystem>(),
                    ecs.CreateSystem<PyVehicleSystem>(),
                    ecs.CreateSystem<PyStepSystem>()
                };
                double time = 0;
                Tick(ecs, systems, 2, ref time);
                Assert.IsFalse(entities.HasComponent<PyBody>(crate));
                Assert.IsFalse(entities.HasComponent<PyBody>(player));
                Assert.IsFalse(entities.HasComponent<PyBody>(car));
                Assert.AreEqual(0, py.Value->BodyCount);
                Assert.AreEqual(0, other.Value->BodyCount);
                Assert.AreEqual(0, py.Value->Tick);
                Assert.AreEqual(0, other.Value->Tick);

                entities.RemoveComponent<PyWorld>(duplicate);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(3, py.Value->BodyCount);
                Assert.AreEqual(1, py.Value->Tick);
                int body = entities.GetComponentData<PyBody>(player).Id;
                entities.SetComponentData(player, new PyCharacterInput { Jump = true });
                entities.AddComponentData(duplicate, other);
                Tick(ecs, systems, 2, ref time);
                Assert.IsTrue(entities.GetComponentData<PyCharacterInput>(player).Jump);
                Assert.AreEqual(1, py.Value->Tick);
                Assert.AreEqual(0, other.Value->Tick);
                entities.DestroyEntity(duplicate);
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(player).Jump);
                Assert.AreEqual(body, entities.GetComponentData<PyBody>(player).Id);
                Assert.AreEqual(2, py.Value->Tick);
            }
            finally
            {
                py.Dispose();
                other.Dispose();
                Object.DestroyImmediate(playerAsset);
                Object.DestroyImmediate(carAsset);
            }
        }

        static void ReusePreviousAddress(ref PyWorld previous, ref PyWorld replacement)
        {
            var address = previous.Value;
            var simulation = *address;
            *address = *replacement.Value;
            *replacement.Value = simulation;
            previous.Value = replacement.Value;
            replacement.Value = address;
        }

        [TestCase(false, false)]
        [TestCase(true, false)]
        [TestCase(true, true)]
        public void ReplacingACallerWorldRebindsBeforeAccessingTheNewSimulation(bool sameHolder, bool reuseAddress)
        {
            var first = PyWorld.Create(16);
            var second = PyWorld.Create(16);
            var playerAsset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var carAsset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py caller replacement");
                var entities = ecs.EntityManager;
                var holder = entities.CreateEntity();
                entities.AddComponentData(holder, first);
                var platform = Dynamic(entities, new float3(0f, 3f, 0f));
                var definition = new PyBodyDefinition { Mode = PyBodyMode.Kinematic, Size = V3.One, Material = Material.Default, Filter = Filter.Default };
                entities.AddComponentData(platform, definition);
                var retired = Dynamic(entities, new float3(0f, 6f, 0f));
                entities.AddComponentData(retired, definition);
                var player = Runner(entities, playerAsset, -10f);
                var car = Vehicle(entities, carAsset);
                var systems = new[]
                {
                    ecs.CreateSystem<PyBodySpawnSystem>(),
                    ecs.CreateSystem<PyCharacterSystem>(),
                    ecs.CreateSystem<PyVehicleSystem>(),
                    ecs.CreateSystem<PyStepSystem>()
                };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                int count = first.Value->BodyCount;
                Assert.AreEqual(4, count);
                int shape = second.Value->Shapes.AddSphere(V3.Zero, 0.5f);
                for (int i = 0; i < count; i++)
                    second.Value->AddStatic(shape, new Pose(Q.Identity, new V3(100f + i * 2f, 0f, 0f)), Filter.Default);
                if (reuseAddress) ReusePreviousAddress(ref first, ref second);
                if (sameHolder) entities.SetComponentData(holder, second);
                else
                {
                    entities.AddComponentData(entities.CreateEntity(), second);
                    Tick(ecs, systems, 1, ref time);
                    Assert.AreEqual(1, first.Value->Tick);
                    Assert.AreEqual(0, second.Value->Tick);
                    entities.DestroyEntity(holder);
                }
                first.Dispose();
                entities.DestroyEntity(retired);
                entities.SetComponentData(player, new PyCharacterInput { Jump = true });
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(1, second.Value->Tick);
                Assert.AreEqual(count + 3, second.Value->BodyCount);
                Assert.IsFalse(entities.Exists(retired));
                Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(player).Jump);
                Assert.IsTrue(entities.HasComponent<PyDriven>(platform));
                foreach (var e in new[] { platform, player, car })
                    Assert.GreaterOrEqual(entities.GetComponentData<PyBody>(e).Id, count);
                for (int i = 0; i < count; i++)
                {
                    Assert.IsTrue(second.Value->BodyRef(i).IsAlive);
                    Assert.AreEqual(new V3(100f + i * 2f, 0f, 0f), second.Value->BodyRef(i).Pose.pos);
                }
            }
            finally
            {
                first.Dispose();
                second.Dispose();
                Object.DestroyImmediate(playerAsset);
                Object.DestroyImmediate(carAsset);
            }
        }

        [Test]
        public void TemporarilyDisablingTheWorldPreservesCharacterBindings()
        {
            var py = PyWorld.Create(16);
            var playerAsset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py caller pause");
                var entities = ecs.EntityManager;
                var holder = entities.CreateEntity();
                entities.AddComponentData(holder, py);
                var player = Runner(entities, playerAsset, 0f);
                var systems = new[] { ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                int body = entities.GetComponentData<PyBody>(player).Id;
                entities.SetEnabled(holder, false);
                entities.SetComponentData(player, new PyCharacterInput { Jump = true });
                Tick(ecs, systems, 2, ref time);
                Assert.AreEqual(1, py.Value->Tick);
                Assert.IsTrue(entities.GetComponentData<PyCharacterInput>(player).Jump);
                entities.SetEnabled(holder, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(2, py.Value->Tick);
                Assert.AreEqual(1, py.Value->BodyCount);
                Assert.AreEqual(body, entities.GetComponentData<PyBody>(player).Id);
                Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(player).Jump);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(playerAsset);
            }
        }

        [Test]
        public void TruncatedVehicleBuffersOnlySuspendTheirOwnDrivetrain()
        {
            var py = PyWorld.Create(16, 2);
            var asset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py truncated tables");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                int floor = py.Value->Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
                py.Value->AddStatic(floor, Pose.Identity, Filter.Default);
                var first = Vehicle(entities, asset);
                var second = Vehicle(entities, asset);
                entities.SetComponentData(second, LocalTransform.FromPosition(new float3(-10f, 0.75f, 0f)));
                entities.GetBuffer<PyVehicleTable>(first).Clear();
                var systems = new[] { ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 3, ref time);
                Assert.AreEqual(0, entities.GetComponentData<PyVehicleState>(first).State.Gear);
                Assert.Greater(entities.GetComponentData<PyVehicleState>(second).State.Gear, 0);
                var table = entities.GetBuffer<PyVehicleTable>(first);
                for (int i = 0; i < asset.TableLength; i++) table.Add(new PyVehicleTable { Value = asset.TableValue(i) });
                var rear = entities.GetBuffer<PyWheel>(second);
                rear.RemoveAt(rear.Length - 1);
                Tick(ecs, systems, 3, ref time);
                Assert.Greater(entities.GetComponentData<PyVehicleState>(first).State.Gear, 0);
                Assert.AreEqual(0f, entities.GetComponentData<PyVehicleState>(second).Telemetry.EngineTorque);
                rear = entities.GetBuffer<PyWheel>(second);
                rear.Add(new PyWheel { Spec = asset.ToWheel(rear.Length) });
                Tick(ecs, systems, 120, ref time);
                Assert.Greater(entities.GetComponentData<LocalTransform>(first).Position.z, 1f);
                Assert.Greater(entities.GetComponentData<LocalTransform>(second).Position.z, 1f);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void IncompleteControllersRetireAndRebindWithoutReplayingOldInputs()
        {
            var py = PyWorld.Create(16, 4);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var asset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py incomplete controllers");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var moving = Runner(entities, actor, -10f);
                var other = Runner(entities, actor, -20f);
                var car = Vehicle(entities, asset);
                entities.RemoveComponent<PyCharacterControl>(moving);
                entities.RemoveComponent<PyVehicleInput>(car);
                var systems = new[] { ecs.CreateSystem<PyCharacterSystem>(), ecs.CreateSystem<PyVehicleSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Assert.IsFalse(entities.HasComponent<PyBody>(moving));
                Assert.IsFalse(entities.HasComponent<PyBody>(car));
                Assert.IsTrue(entities.HasComponent<PyBody>(other));
                entities.AddComponentData(moving, actor.ToControl());
                entities.AddComponentData(car, new PyVehicleInput { Throttle = 1f });
                Tick(ecs, systems, 3, ref time);
                int first = entities.GetComponentData<PyBody>(moving).Id;
                int second = entities.GetComponentData<PyBody>(car).Id;
                int shapes = py.Value->Shapes.Shapes.Length;
                entities.RemoveComponent<PyCharacterInput>(moving);
                entities.RemoveComponent<PyWheel>(car);
                Tick(ecs, systems, 4, ref time);
                Assert.IsFalse(py.Value->BodyRef(first).IsAlive);
                Assert.IsFalse(py.Value->BodyRef(second).IsAlive);
                Assert.IsFalse(entities.HasComponent<PyCharacterCleanup>(moving));
                Assert.IsFalse(entities.HasComponent<PyVehicleCleanup>(car));
                Assert.Greater(entities.GetComponentData<PyCharacterState>(other).Velocity.x, 0f);
                entities.AddComponentData(moving, new PyCharacterInput());
                var wheels = entities.AddBuffer<PyWheel>(car);
                for (int i = 0; i < asset.Wheels.Length; i++) wheels.Add(new PyWheel { Spec = asset.ToWheel(i) });
                Tick(ecs, systems, 2, ref time);
                Assert.IsTrue(entities.HasComponent<PyBody>(moving));
                Assert.IsTrue(entities.HasComponent<PyBody>(car));
                Assert.AreEqual(0f, entities.GetComponentData<PyCharacterState>(moving).Velocity.x);
                Assert.AreEqual(shapes, py.Value->Shapes.Shapes.Length);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void DisabledEntitiesLeaveSimulationAndReuseUnchangedShapesOnReturn()
        {
            var py = PyWorld.Create(16);
            var playerAsset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var carAsset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py pooled objects");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var platform = Dynamic(entities, new float3(0f, 2f, 0f));
                var definition = new PyBodyDefinition { Mode = PyBodyMode.Kinematic, Size = V3.One, Material = Material.Default, Filter = Filter.Default };
                entities.AddComponentData(platform, definition);
                var player = Runner(entities, playerAsset, -10f);
                var active = Runner(entities, playerAsset, -20f);
                var car = Vehicle(entities, carAsset);
                var systems = new[]
                {
                    ecs.CreateSystem<PyBodySpawnSystem>(),
                    ecs.CreateSystem<PyCharacterSystem>(),
                    ecs.CreateSystem<PyVehicleSystem>(),
                    ecs.CreateSystem<PyStepSystem>()
                };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                var pooled = new[] { platform, player, car };
                int shapes = py.Value->Shapes.Shapes.Length;
                for (int pass = 0; pass < 3; pass++)
                {
                    int platformId = entities.GetComponentData<PyBody>(platform).Id;
                    int playerId = entities.GetComponentData<PyBody>(player).Id;
                    int carId = entities.GetComponentData<PyBody>(car).Id;
                    var at = entities.GetComponentData<LocalTransform>(player).Position;
                    entities.SetComponentData(player, new PyCharacterInput { Jump = true });
                    foreach (var e in pooled) entities.SetEnabled(e, false);
                    Tick(ecs, systems, 3, ref time);
                    foreach (var e in pooled) Assert.IsFalse(entities.HasComponent<PyBody>(e));
                    Assert.IsFalse(entities.HasComponent<PyDriven>(platform));
                    Assert.IsFalse(entities.HasComponent<PyBodyCleanup>(platform));
                    Assert.IsFalse(entities.HasComponent<PyCharacterCleanup>(player));
                    Assert.IsFalse(entities.HasComponent<PyVehicleCleanup>(car));
                    Assert.IsFalse(py.Value->BodyRef(platformId).IsAlive);
                    Assert.IsFalse(py.Value->BodyRef(playerId).IsAlive);
                    Assert.IsFalse(py.Value->BodyRef(carId).IsAlive);
                    Assert.IsTrue(entities.HasComponent<PyBody>(active));
                    Assert.IsTrue(entities.GetComponentData<PyCharacterInput>(player).Jump);
                    Assert.AreEqual(at, entities.GetComponentData<LocalTransform>(player).Position);
                    foreach (var e in pooled) entities.SetEnabled(e, true);
                    Tick(ecs, systems, 1, ref time);
                    foreach (var e in pooled) Assert.IsTrue(py.Value->BodyRef(entities.GetComponentData<PyBody>(e).Id).IsAlive);
                    Assert.IsTrue(entities.HasComponent<PyDriven>(platform));
                    Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(player).Jump);
                    Assert.AreEqual(shapes, py.Value->Shapes.Shapes.Length);
                }

                entities.SetEnabled(platform, false);
                Tick(ecs, systems, 1, ref time);
                definition.Size = new V3(2f, 1f, 1f);
                entities.SetComponentData(platform, definition);
                entities.SetEnabled(platform, true);
                Tick(ecs, systems, 1, ref time);
                int shape = py.Value->BodyRef(entities.GetComponentData<PyBody>(platform).Id).Shape;
                Assert.AreEqual(definition.Size, py.Value->Shapes[shape].BoxHalfExtents);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(playerAsset);
                Object.DestroyImmediate(carAsset);
            }
        }

        [Test]
        public void PoolingMidColliderChangeKeepsTheAuthoredShapeWithoutGrowingTheStore()
        {
            var py = PyWorld.Create(16);
            try
            {
                using var ecs = new global::Unity.Entities.World("py temporary collider pool");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var deck = Deck(entities, 0f);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                int id = entities.GetComponentData<PyBody>(deck).Id;
                int original = py.Value->Bodies[id].Shape;
                int sphere = py.Value->Shapes.AddSphere(default, 1.25f);
                int count = py.Value->Shapes.Shapes.Length;
                for (int cycle = 0; cycle < 64; cycle++)
                {
                    Assert.IsTrue(py.Value->TrySetCollider(id, sphere, 0, Filter.Default));
                    entities.SetEnabled(deck, false);
                    Tick(ecs, systems, 1, ref time);
                    entities.SetEnabled(deck, true);
                    Tick(ecs, systems, 1, ref time);
                    id = entities.GetComponentData<PyBody>(deck).Id;
                    Assert.AreEqual(original, py.Value->Bodies[id].Shape);
                    Assert.AreEqual(count, py.Value->Shapes.Shapes.Length);
                }
            }
            finally
            {
                py.Dispose();
            }
        }

        static Entity JointBody(EntityManager entities, bool moving)
        {
            var entity = moving ? Dynamic(entities, default) : entities.CreateEntity();
            entities.AddComponentData(entity, new PyBodyDefinition
            {
                Mode = moving ? PyBodyMode.Dynamic : PyBodyMode.Static,
                Shape = PyShapeKind.Sphere,
                Size = new V3(0.5f, 0f, 0f),
                Pose = Pose.Identity,
                Filter = Filter.Zero,
                Material = Material.Default,
                Mass = 1f
            });
            return entity;
        }

        static void AssertUnbound(EntityManager entities, Entity owner)
        {
            var constraint = entities.GetComponentData<PyJoint>(owner).Constraint;
            Assert.AreEqual(Joint.World, constraint.BodyA);
            Assert.AreEqual(Joint.World, constraint.BodyB);
            Assert.AreEqual(0f, constraint.MotorImpulse);
            Assert.AreEqual(0f, constraint.StepImpulse);
            Assert.AreEqual(V3.Zero, constraint.LinearImpulse);
        }

#if UNITY_EDITOR
        static GameObject Child(GameObject root)
        {
            var go = new GameObject("Joint");
            go.transform.SetParent(root.transform, false);
            return go;
        }

        static SystemHandle BakeJoints(global::Unity.Entities.World world, System.IDisposable blobs, params GameObject[] roots)
        {
            var utility = System.Type.GetType("Unity.Entities.BakingUtility, Unity.Entities.Hybrid", true)!;
            const System.Reflection.BindingFlags hidden = System.Reflection.BindingFlags.NonPublic;
            var flags = System.Enum.Parse(utility.GetNestedType("BakingFlags", hidden | System.Reflection.BindingFlags.Public)!, "AssignName");
            var settings = System.Activator.CreateInstance(utility.Assembly.GetType("Unity.Entities.BakingSettings", true)!, flags, blobs)!;
            utility.GetMethod("BakeGameObjects", hidden | System.Reflection.BindingFlags.Static)!.Invoke(null, new object[] { world, roots, settings });
            var system = System.Type.GetType("Py.Unity.PyJointOrderBakingSystem, Py.Unity.Bakers", true)!;
            return world.GetExistingSystem(TypeManager.GetSystemTypeIndex(system));
        }

        static System.IDisposable JointBlobs() => (System.IDisposable)System.Activator.CreateInstance(
            System.Type.GetType("Unity.Entities.BlobAssetStore, Unity.Entities.Hybrid", true)!, 128)!;

        static ulong JointHierarchyRank(PyJointAuthoring owner)
        {
            var root = owner.transform.root;
            var ordered = root.GetComponentsInChildren<PyJointAuthoring>(true);
            return ((ulong)(uint)root.GetSiblingIndex() << 32) | (uint)(System.Array.IndexOf(ordered, owner) + 1);
        }

        [TestCase(1)]
        [TestCase(16)]
        [TestCase(256)]
        public void JointBakeTracksHierarchyWithoutRebakingEachOwner(int count)
        {
            var left = new GameObject("Root");
            var right = new GameObject("Root");
            var asset = ScriptableObject.CreateInstance<PyBodyAsset>();
            try
            {
                var first = Child(left).AddComponent<PyBodyAuthoring>();
                var second = Child(left).AddComponent<PyBodyAuthoring>();
                first.Body = second.Body = asset;
                var group = Child(left);
                var owners = new PyJointAuthoring[count];
                for (int i = 0; i < count; i++)
                {
                    var owner = Child(i % 2 == 0 ? group : left).AddComponent<PyJointAuthoring>();
                    owner.BodyA = first;
                    owner.BodyB = second;
                    owner.Order = i % 3 == 0 ? -8 : 0;
                    owner.BreakImpulse = i + 1;
                    owners[i] = owner;
                }
                group.SetActive(false);
                using var blobs = JointBlobs();
                using var world = new global::Unity.Entities.World("py joint ordering", WorldFlags.Editor);
                long start = System.Diagnostics.Stopwatch.GetTimestamp();
                long allocated = System.GC.GetAllocatedBytesForCurrentThread();
                var handle = BakeJoints(world, blobs, right, left);
                long bytes = System.GC.GetAllocatedBytesForCurrentThread() - allocated;
                double ms = (System.Diagnostics.Stopwatch.GetTimestamp() - start) * 1000d / System.Diagnostics.Stopwatch.Frequency;
                var manager = world.EntityManager;
                using var query = manager.CreateEntityQuery(new EntityQueryDesc
                {
                    All = new[] { ComponentType.ReadOnly<PyJoint>() },
                    Options = EntityQueryOptions.IncludeDisabledEntities | EntityQueryOptions.IncludePrefab
                });
                void CheckRanks()
                {
                    using var links = query.ToComponentDataArray<PyJoint>(global::Unity.Collections.Allocator.Temp);
                    Assert.AreEqual(count, links.Length);
                    var seen = new bool[count];
                    for (int i = 0; i < links.Length; i++)
                    {
                        var joint = links[i];
                        int index = (int)joint.Constraint.BreakImpulse - 1;
                        Assert.IsFalse(seen[index]);
                        seen[index] = true;
                        Assert.AreEqual(owners[index].Order, joint.Order);
                        Assert.AreEqual(JointHierarchyRank(owners[index]), joint.StableId);
                        Assert.AreNotEqual(joint.BodyA, joint.BodyB);
                    }
                }
                CheckRanks();
                void Refresh() => handle.Update(world.Unmanaged);
                void Previous()
                {
                    ulong sum = 0;
                    foreach (var owner in owners) sum += JointHierarchyRank(owner);
                    if (sum == 0) Assert.Fail();
                }
                var previous = PassCost(Previous);
                var unchanged = PassCost(Refresh);
                Debug.Log($"PY_JOINT_ORDER count={count} initial_full_bake={ms:F2}ms/{bytes}B previous_scan={previous} unchanged_system={unchanged}");
                CheckRanks();
                group.transform.SetAsLastSibling();
                if (count > 1) owners[count - 1].transform.SetAsFirstSibling();
                Refresh();
                CheckRanks();
                group.transform.SetParent(right.transform, false);
                Refresh();
                CheckRanks();
                right.transform.SetSiblingIndex(left.transform.GetSiblingIndex());
                Refresh();
                CheckRanks();
            }
            finally
            {
                Object.DestroyImmediate(right);
                Object.DestroyImmediate(left);
                Object.DestroyImmediate(asset);
            }
        }

        static string PassCost(System.Action pass)
        {
            pass();
            const int samples = 9;
            var ticks = new long[samples];
            long start = System.GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < samples; i++)
            {
                long before = System.Diagnostics.Stopwatch.GetTimestamp();
                pass();
                ticks[i] = System.Diagnostics.Stopwatch.GetTimestamp() - before;
            }
            long bytes = (System.GC.GetAllocatedBytesForCurrentThread() - start) / samples;
            System.Array.Sort(ticks);
            return $"{ticks[samples / 2] * 1000000d / System.Diagnostics.Stopwatch.Frequency:F1}us/{bytes}B";
        }
#endif

        [TestCase(1)]
        [TestCase(4)]
        public void ServoReplaysAcrossDetachedTicks(int workers)
        {
            var py = PyWorld.Create(16, workers);
            try
            {
                using var ecs = new global::Unity.Entities.World("py servo rollback");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var world = py.Value;
                world->Gravity = default;
                world->SolverIterations = 1;
                var axis = new V3(1f, 0f, 0f);
                int shape = world->Shapes.AddBox(default, new V3(0.25f), Q.Identity);
                int pivot = world->AddStatic(shape, Pose.Identity, Filter.Zero);
                int bar = world->AddDynamic(shape, new Pose(M.AxisAngle(axis, 3.12f), default), 2f, Filter.Zero);
                world->MotionRef(bar).Angular = axis * 500f;
                var a = entities.CreateEntity();
                var b = entities.CreateEntity();
                entities.AddComponentData(a, new PyBody { Id = pivot });
                entities.AddComponentData(b, new PyBody { Id = bar });
                var servo = Joint.Servo(pivot, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
                servo.EnableLimit = 1;
                servo.LowerAngle = -3f;
                servo.UpperAngle = 3f;
                var owner = entities.CreateEntity();
                entities.AddComponentData(owner, new PyJoint { BodyA = a, BodyB = b, Constraint = servo });
                var systems = new[] { ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                Assert.Less(world->BodyRef(bar).Pose.rot.w, 0f);
                Assert.AreEqual(0, world->Joints.Length);
                var link = entities.GetComponentData<PyJoint>(owner);
                var savedTime = time;
                byte* snapshot = stackalloc byte[world->SnapshotSize];
                world->Capture(snapshot);
                ulong captured = world->Digest();
                Tick(ecs, systems, 5, ref time);
                ulong expected = world->Digest();
                world->Restore(snapshot);
                entities.SetComponentData(owner, link);
                Assert.AreEqual(captured, world->Digest());
                Tick(ecs, systems, 5, ref savedTime);
                Assert.AreEqual(expected, world->Digest());
            }
            finally { py.Dispose(); }
        }

        [TestCase(1)]
        [TestCase(4)]
        public void MotorsRespectActorAndJointLifetimesWithoutOwningNativeSlots(int workers)
        {
            var py = PyWorld.Create(16, workers);
            var host = new GameObject("py hinge");
            try
            {
                using var ecs = new global::Unity.Entities.World("py joint lifecycle");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var a = JointBody(entities, false);
                var b = JointBody(entities, true);
                var owner = entities.CreateEntity();
                var settings = host.AddComponent<PyJointAuthoring>();
                settings.Kind = PyJointKind.Hinge;
                settings.Drive = PyJointDrive.Speed;
                settings.Speed = 180f;
                entities.AddComponentData(owner, settings.ToDefinition(a, b, Vector3.one, Vector3.one));
                int shape = py.Value->Shapes.AddSphere(default, 0.25f);
                int native = py.Value->AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
                int slot = py.Value->AddJoint(Joint.Fixed(Joint.World, Pose.Identity, native, Pose.Identity));
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 3, ref time);
                int id = entities.GetComponentData<PyBody>(b).Id;
                Assert.AreEqual(M.Pi, py.Value->MotionRef(id).Angular.y, 0.02f);
                Assert.AreEqual(id, entities.GetComponentData<PyJoint>(owner).Constraint.BodyB);
                Assert.AreEqual(1, py.Value->Joints.Length);

                entities.SetEnabled(b, false);
                Tick(ecs, systems, 1, ref time);
                AssertUnbound(entities, owner);
                Assert.IsFalse(py.Value->BodyRef(id).IsAlive);
                entities.SetEnabled(b, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyBody>(b).Id);
                Assert.AreEqual(M.Pi, py.Value->MotionRef(id).Angular.y, 0.02f);

                entities.SetEnabled(owner, false);
                Tick(ecs, systems, 1, ref time);
                AssertUnbound(entities, owner);
                entities.SetEnabled(owner, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyJoint>(owner).Constraint.BodyB);
                ecs.Unmanaged.ResolveSystemStateRef(systems[1]).Enabled = false;
                Tick(ecs, systems, 1, ref time);
                AssertUnbound(entities, owner);
                ecs.Unmanaged.ResolveSystemStateRef(systems[1]).Enabled = true;
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyJoint>(owner).Constraint.BodyB);

                entities.DestroyEntity(b);
                var replacement = JointBody(entities, true);
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(id, entities.GetComponentData<PyBody>(replacement).Id);
                Assert.AreEqual(0f, py.Value->MotionRef(id).Angular.y);
                AssertUnbound(entities, owner);
                var link = entities.GetComponentData<PyJoint>(owner);
                link.BodyB = replacement;
                entities.SetComponentData(owner, link);
                Tick(ecs, systems, 2, ref time);
                Assert.AreEqual(M.Pi, py.Value->MotionRef(id).Angular.y, 0.02f);
                entities.DestroyEntity(owner);
                py.Value->MotionRef(id).Angular = default;
                Tick(ecs, systems, 1, ref time);
                Assert.AreEqual(0f, py.Value->MotionRef(id).Angular.y);
                Assert.AreEqual(1, py.Value->Joints.Length);
                Assert.AreEqual(native, py.Value->Joints[slot].BodyB);
                Assert.AreEqual(JointType.Fixed, py.Value->Joints[slot].Type);
                Assert.AreEqual(0f, py.Value->BodyRef(native).Pose.pos.y, 0.01f);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(host);
            }
        }

        [Test]
        public void BrokenAuthoredLinksStayBrokenAndOtherLinksRemainActive()
        {
            var py = PyWorld.Create(16, 1);
            try
            {
                using var ecs = new global::Unity.Entities.World("py joint breaks");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                var a = JointBody(entities, false);
                var b = JointBody(entities, true);
                var c = JointBody(entities, true);
                var weak = entities.CreateEntity();
                var strong = entities.CreateEntity();
                var joint = Joint.Fixed(Joint.World, Pose.Identity, Joint.World, Pose.Identity);
                entities.AddComponentData(strong, new PyJoint { BodyA = a, BodyB = c, Constraint = joint });
                joint.BreakImpulse = 0.001f;
                entities.AddComponentData(weak, new PyJoint { BodyA = a, BodyB = b, Constraint = joint, Order = -1 });
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 30, ref time);
                var broken = entities.GetComponentData<PyJoint>(weak).Constraint;
                Assert.AreEqual(1, broken.Broken);
                Assert.AreEqual(0, broken.Enabled);
                Assert.AreEqual(0, entities.GetComponentData<PyJoint>(strong).Constraint.Broken);
                Assert.Less(entities.GetComponentData<LocalTransform>(b).Position.y, -0.5f);
                Assert.AreEqual(0f, entities.GetComponentData<LocalTransform>(c).Position.y, 0.01f);
                Assert.AreEqual(0, py.Value->Joints.Length);
                int capacity = py.Value->Joints.Capacity;
                long before = System.GC.GetAllocatedBytesForCurrentThread();
                Tick(ecs, systems, 60, ref time);
                long bytes = System.GC.GetAllocatedBytesForCurrentThread() - before;
                Assert.AreEqual(0L, bytes);
                Assert.AreEqual(capacity, py.Value->Joints.Capacity);
            }
            finally
            {
                py.Dispose();
            }
        }

        [Test]
        public void LegacyBodySettingsKeepShapeIdsAndPhysicalDefaults()
        {
            var asset = ScriptableObject.CreateInstance<PyBodyAsset>();
            try
            {
                JsonUtility.FromJsonOverwrite("{\"Mode\":1,\"Shape\":2,\"Mass\":3,\"Radius\":0.25,\"Height\":2,\"Friction\":0.8,\"Restitution\":0.3}", asset);
                var body = asset.ToDefinition(Vector3.zero, Quaternion.identity, Vector3.one);
                Assert.AreEqual(PyShapeKind.Capsule, body.Shape);
                Assert.AreEqual(PyBodyMode.Dynamic, body.Mode);
                Assert.AreEqual(new V3(0.25f, 0.75f, 0f), body.Size);
                Assert.AreEqual(3f, body.Mass);
                Assert.AreEqual(0.8f, body.Material.Friction);
                Assert.AreEqual(0.3f, body.Material.Restitution);
                Assert.AreEqual(CollisionResponse.Collide, body.Material.Response);
                Assert.AreEqual(Material.Default.FrictionCombine, body.Material.FrictionCombine);
                Assert.AreEqual(Material.Default.RestitutionCombine, body.Material.RestitutionCombine);
                var defaults = Motion.FromMass(default, body.Mass);
                Assert.AreEqual(defaults.GravityFactor, body.GravityFactor);
                Assert.AreEqual(defaults.LinearDamping, body.LinearDamping);
                Assert.AreEqual(defaults.AngularDamping, body.AngularDamping);
            }
            finally
            {
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void CylinderSpawnReusesOnlyMatchingGeometryAndAppliesMotion()
        {
            var py = PyWorld.Create(16);
            var asset = ScriptableObject.CreateInstance<PyBodyAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py pooled cylinder");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                asset.Shape = PyShapeKind.Cylinder;
                asset.Radius = 0.5f;
                asset.Height = 2f;
                asset.InitialLinearVelocity = new Vector3(2f, 0f, 1f);
                asset.InitialAngularVelocity = new Vector3(0f, 180f, 0f);
                asset.LinearDamping = 0f;
                asset.AngularDamping = 0.25f;
                asset.GravityFactor = 0f;
                asset.GroupIndex = 9;
                asset.Response = CollisionResponse.CollideRaiseEvents;
                var cylinder = Dynamic(entities, new float3(5f, 4f, 0f));
                var definition = asset.ToDefinition(Vector3.zero, Quaternion.identity, new Vector3(1f, 3f, 2f));
                entities.AddComponentData(cylinder, definition);
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                int id = entities.GetComponentData<PyBody>(cylinder).Id;
                int shape = py.Value->BodyRef(id).Shape;
                Assert.AreEqual(ShapeType.Cylinder, py.Value->Shapes[shape].Type);
                Assert.AreEqual(new V3(1f, 3f, 20f), py.Value->Shapes[shape].C);
                Assert.AreEqual(9, py.Value->BodyRef(id).Filter.GroupIndex);
                Assert.IsTrue((py.Value->BodyRef(id).Flags & BodyFlags.ReportContacts) != 0);
                var motion = py.Value->MotionRef(id);
                Assert.AreEqual(new V3(2f, 0f, 1f), motion.Linear);
                Assert.AreEqual(M.Pi, motion.Angular.y, 1e-5f);
                Assert.AreEqual(0f, motion.LinearDamping);
                Assert.AreEqual(0.25f, motion.AngularDamping);
                Assert.AreEqual(0f, motion.GravityFactor);
                int shapes = py.Value->Shapes.Shapes.Length;
                for (int pass = 0; pass < 3; pass++)
                {
                    entities.SetEnabled(cylinder, false);
                    Tick(ecs, systems, 1, ref time);
                    Assert.IsFalse(py.Value->BodyRef(id).IsAlive);
                    entities.SetEnabled(cylinder, true);
                    Tick(ecs, systems, 1, ref time);
                    Assert.AreEqual(id, entities.GetComponentData<PyBody>(cylinder).Id);
                    Assert.AreEqual(shape, py.Value->BodyRef(id).Shape);
                    Assert.AreEqual(shapes, py.Value->Shapes.Shapes.Length);
                }
                entities.SetEnabled(cylinder, false);
                Tick(ecs, systems, 1, ref time);
                definition.Size.x = 2f;
                definition.Size.y = 4f;
                entities.SetComponentData(cylinder, definition);
                entities.SetEnabled(cylinder, true);
                Tick(ecs, systems, 1, ref time);
                int changed = py.Value->BodyRef(entities.GetComponentData<PyBody>(cylinder).Id).Shape;
                Assert.AreNotEqual(shape, changed);
                Assert.AreEqual(new V3(2f, 4f, 20f), py.Value->Shapes[changed].C);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(asset);
            }
        }

        [Test]
        public void StaticTriggerReportsARealOverlapWithAnAuthoredDynamicBody()
        {
            var py = PyWorld.Create(16);
            var trigger = ScriptableObject.CreateInstance<PyBodyAsset>();
            var actor = ScriptableObject.CreateInstance<PyBodyAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py trigger settings");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                trigger.Shape = PyShapeKind.Cylinder;
                trigger.Mode = PyBodyMode.Static;
                trigger.Response = CollisionResponse.RaiseTriggerEvents;
                trigger.CollidesWith = 0;
                trigger.GroupIndex = 11;
                actor.Shape = PyShapeKind.Sphere;
                actor.GroupIndex = 11;
                actor.GravityFactor = 0f;
                var triggerEntity = entities.CreateEntity();
                var actorEntity = Dynamic(entities, new float3(0.75f, 0f, 0f));
                entities.AddComponentData(triggerEntity, trigger.ToDefinition(Vector3.zero, Quaternion.identity, Vector3.one));
                entities.AddComponentData(actorEntity, actor.ToDefinition(Vector3.zero, Quaternion.identity, Vector3.one));
                var systems = new[] { ecs.CreateSystem<PyBodySpawnSystem>(), ecs.CreateSystem<PyStepSystem>() };
                double time = 0;
                Tick(ecs, systems, 1, ref time);
                var world = py.Value;
                Assert.AreEqual(1, world->Events.Length);
                int a = entities.GetComponentData<PyBody>(triggerEntity).Id;
                int b = entities.GetComponentData<PyBody>(actorEntity).Id;
                var hit = world->Events[0];
                Assert.AreEqual(ContactKind.Enter, hit.Kind);
                Assert.AreEqual(1, hit.IsTrigger);
                Assert.IsTrue((hit.BodyA == a && hit.BodyB == b) || (hit.BodyA == b && hit.BodyB == a));
                Assert.AreEqual(0.75f, world->BodyRef(b).Pose.pos.x);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(trigger);
                Object.DestroyImmediate(actor);
            }
        }

        [Test]
        public void AuthoredBodiesCharactersAndVehiclesStep()
        {
            var worldAsset = ScriptableObject.CreateInstance<PyWorldAsset>();
            var groundAsset = ScriptableObject.CreateInstance<PyBodyAsset>();
            groundAsset.Mode = PyBodyMode.Static;
            var crateAsset = ScriptableObject.CreateInstance<PyBodyAsset>();
            var characterAsset = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var vehicleAsset = ScriptableObject.CreateInstance<PyVehicleAsset>();
            using var ecs = new global::Unity.Entities.World("py setup");
            var entities = ecs.EntityManager;

            var settings = entities.CreateEntity();
            entities.AddComponentData(settings, worldAsset.ToSettings());
            var ground = entities.CreateEntity();
            entities.AddComponentData(ground, groundAsset.ToDefinition(new Vector3(0f, -0.5f, 0f), Quaternion.identity, new Vector3(80f, 1f, 80f)));
            var crate = Dynamic(entities, new float3(0f, 3f, 0f));
            entities.AddComponentData(crate, crateAsset.ToDefinition(new Vector3(0f, 3f, 0f), Quaternion.identity, Vector3.one));
            var character = Runner(entities, characterAsset, -10f);
            var car = Vehicle(entities, vehicleAsset);

            var systems = new[]
            {
                ecs.CreateSystem<PyWorldBootstrapSystem>(),
                ecs.CreateSystem<PyBodySpawnSystem>(),
                ecs.CreateSystem<PyCharacterSystem>(),
                ecs.CreateSystem<PyVehicleSystem>(),
                ecs.CreateSystem<PyStepSystem>()
            };
            double time = 0;
            Tick(ecs, systems, 120, ref time);

            var worldQuery = entities.CreateEntityQuery(ComponentType.ReadOnly<PyWorld>());
            var py = worldQuery.GetSingleton<PyWorld>().Value;
            Assert.AreEqual(Dt, py->FixedDelta);
            Assert.AreEqual(0.5f, entities.GetComponentData<LocalTransform>(crate).Position.y, 0.02f);
            Assert.Greater(entities.GetComponentData<LocalTransform>(character).Position.x, -5f);
            Assert.IsTrue(entities.GetComponentData<PyCharacterState>(character).IsGrounded);
            Assert.Greater(entities.GetComponentData<LocalTransform>(car).Position.z, 2f);
            Assert.Greater(entities.GetComponentData<PyVehicleState>(car).State.Gear, 0);

            int characterBeforePause = entities.GetComponentData<PyBody>(character).Id;
            int carBeforePause = entities.GetComponentData<PyBody>(car).Id;
            var input = entities.GetComponentData<PyCharacterInput>(character);
            input.Jump = true;
            entities.SetComponentData(character, input);
            ecs.Unmanaged.ResolveSystemStateRef(systems[2]).Enabled = false;
            ecs.Unmanaged.ResolveSystemStateRef(systems[3]).Enabled = false;
            Tick(ecs, systems, 1, ref time);
            Assert.IsTrue(entities.GetComponentData<PyCharacterInput>(character).Jump);

            ecs.Unmanaged.ResolveSystemStateRef(systems[2]).Enabled = true;
            ecs.Unmanaged.ResolveSystemStateRef(systems[3]).Enabled = true;
            Tick(ecs, systems, 1, ref time);
            Assert.IsFalse(entities.GetComponentData<PyCharacterInput>(character).Jump);
            Assert.AreEqual(characterBeforePause, entities.GetComponentData<PyBody>(character).Id);
            Assert.AreEqual(carBeforePause, entities.GetComponentData<PyBody>(car).Id);

            int oldCrate = entities.GetComponentData<PyBody>(crate).Id;
            int oldCharacter = entities.GetComponentData<PyBody>(character).Id;
            int oldCar = entities.GetComponentData<PyBody>(car).Id;
            var crateDefinition = entities.GetComponentData<PyBodyDefinition>(crate);
            var characterDefinition = entities.GetComponentData<PyCharacterDefinition>(character);
            var carDefinition = entities.GetComponentData<PyVehicleDefinition>(car);
            entities.RemoveComponent<PyBodyDefinition>(crate);
            entities.RemoveComponent<PyCharacterDefinition>(character);
            entities.RemoveComponent<PyVehicleDefinition>(car);
            Tick(ecs, systems, 1, ref time);
            Assert.IsTrue(entities.Exists(crate));
            Assert.IsFalse(entities.HasComponent<PyBody>(crate));
            Assert.IsFalse(entities.HasComponent<PyBodyCleanup>(crate));
            Assert.IsFalse(entities.HasComponent<PyBody>(character));
            Assert.IsFalse(entities.HasComponent<PyCharacterCleanup>(character));
            Assert.IsFalse(entities.HasComponent<PyBody>(car));
            Assert.IsFalse(entities.HasComponent<PyVehicleCleanup>(car));
            Assert.IsFalse(py->BodyRef(oldCrate).IsAlive);
            Assert.IsFalse(py->BodyRef(oldCharacter).IsAlive);
            Assert.IsFalse(py->BodyRef(oldCar).IsAlive);

            entities.AddComponentData(crate, crateDefinition);
            entities.AddComponentData(character, characterDefinition);
            entities.AddComponentData(car, carDefinition);
            Tick(ecs, systems, 1, ref time);

            var bootstrap = new[] { systems[0] };
            var duplicate = entities.CreateEntity();
            entities.AddComponentData(duplicate, worldAsset.ToSettings());
            LogAssert.Expect(LogType.Error, "py: more than one py World Authoring is loaded. Keep one per Entities world; py uses none of them until the others are removed.");
            Tick(ecs, bootstrap, 2, ref time);
            Assert.AreEqual(0, worldQuery.CalculateEntityCount());
            Assert.IsFalse(entities.HasComponent<PyBody>(crate));
            Assert.IsFalse(entities.HasComponent<PyCharacterCleanup>(character));
            Assert.IsFalse(entities.HasComponent<PyVehicleCleanup>(car));

            entities.DestroyEntity(duplicate);
            Tick(ecs, systems, 1, ref time);
            Assert.AreEqual(1, worldQuery.CalculateEntityCount());
            Assert.IsTrue(entities.HasComponent<PyBody>(crate));
            Assert.IsTrue(entities.HasComponent<PyCharacterCleanup>(character));
            Assert.IsTrue(entities.HasComponent<PyVehicleCleanup>(car));

            entities.DestroyEntity(settings);
            Tick(ecs, bootstrap, 1, ref time);
            Assert.AreEqual(0, worldQuery.CalculateEntityCount());
            Assert.IsFalse(entities.HasComponent<PyBody>(crate));
            Assert.IsFalse(entities.HasComponent<PyBody>(character));
            Assert.IsFalse(entities.HasComponent<PyBody>(car));

            entities.AddComponentData(entities.CreateEntity(), worldAsset.ToSettings());
            Tick(ecs, systems, 1, ref time);
            py = worldQuery.GetSingleton<PyWorld>().Value;
            int crateBody = entities.GetComponentData<PyBody>(crate).Id;
            Assert.IsTrue(py->BodyRef(crateBody).IsAlive);
            int characterBody = entities.GetComponentData<PyBody>(character).Id;
            int carBody = entities.GetComponentData<PyBody>(car).Id;
            entities.DestroyEntity(crate);
            entities.DestroyEntity(character);
            entities.DestroyEntity(car);
            Tick(ecs, systems, 1, ref time);
            Assert.IsFalse(py->BodyRef(crateBody).IsAlive);
            Assert.IsFalse(py->BodyRef(characterBody).IsAlive);
            Assert.IsFalse(py->BodyRef(carBody).IsAlive);
            Assert.IsFalse(entities.Exists(crate));
            Assert.IsFalse(entities.Exists(character));
            Assert.IsFalse(entities.Exists(car));
            using var cleanup = entities.CreateEntityQuery(ComponentType.ReadOnly<PyBodyCleanup>());
            Assert.AreEqual(ground, cleanup.GetSingletonEntity());
            int groundBody = entities.GetComponentData<PyBody>(ground).Id;
            Assert.IsTrue(py->BodyRef(groundBody).IsAlive);
            entities.DestroyEntity(ground);
            Tick(ecs, systems, 1, ref time);
            Assert.IsFalse(py->BodyRef(groundBody).IsAlive);
            Assert.IsFalse(entities.Exists(ground));
            Assert.AreEqual(0, cleanup.CalculateEntityCount());

            Object.DestroyImmediate(worldAsset);
            Object.DestroyImmediate(groundAsset);
            Object.DestroyImmediate(crateAsset);
            Object.DestroyImmediate(characterAsset);
            Object.DestroyImmediate(vehicleAsset);
        }
    }
}
#endif
