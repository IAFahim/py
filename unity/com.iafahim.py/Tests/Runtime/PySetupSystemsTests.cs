#if PY_ENTITIES && UNITY_5_3_OR_NEWER
using NUnit.Framework;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;
using UnityEngine.TestTools;

namespace Py.Unity
{
    public unsafe class PySetupSystemsTests
    {
        const float Dt = 1f / 60f;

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
