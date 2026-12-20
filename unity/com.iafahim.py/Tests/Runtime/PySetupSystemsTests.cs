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
            var character = Dynamic(entities, new float3(-10f, 0.05f, 0f));
            entities.AddComponentData(character, characterAsset.ToDefinition());
            entities.AddComponentData(character, characterAsset.ToControl());
            entities.AddComponentData(character, new PyCharacterInput { Move = new float3(1f, 0f, 0f) });
            entities.AddComponentData(character, new PyCharacterState());
            var car = Dynamic(entities, new float3(10f, 0.75f, 0f));
            entities.AddComponentData(car, vehicleAsset.ToDefinition());
            entities.AddComponentData(car, new PyVehicleInput { Throttle = 1f });
            entities.AddComponentData(car, new PyVehicleState());
            var wheels = entities.AddBuffer<PyWheel>(car);
            for (int i = 0; i < vehicleAsset.Wheels.Length; i++) wheels.Add(new PyWheel { Spec = vehicleAsset.ToWheel(i) });
            var table = entities.AddBuffer<PyVehicleTable>(car);
            for (int i = 0; i < vehicleAsset.TableLength; i++) table.Add(new PyVehicleTable { Value = vehicleAsset.TableValue(i) });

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
