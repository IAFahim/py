#if PY_ENTITIES && UNITY_5_3_OR_NEWER
using NUnit.Framework;
using Py.Character;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;

namespace Py.Unity
{
    public unsafe class PyPlatformerSystemsTests
    {
        [Test]
        public void MixedControllersReplayAcrossWorkerCountsAndProfileChanges()
        {
            CollectionAssert.AreEqual(Trace(1), Trace(4));
        }

        [Test]
        public void CapsuleRequestRunsOnSpawnAndRetriesBlockedExit()
        {
            var py = PyWorld.Create(16, 1);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var profile = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py capsule request");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                int low = py.Value->Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 0.6f, 0.4f);
                int floor = py.Value->Shapes.AddBox(-V3.Up * 0.5f, new V3(5f, 0.5f, 5f), Q.Identity);
                py.Value->AddStatic(floor, Pose.Identity, Filter.Default);
                actor.Radius = 0.4f;
                actor.Height = 2f;
                var definition = actor.ToDefinition();
                var control = actor.ToControl();
                var e = entities.CreateEntity();
                entities.AddComponentData(e, LocalTransform.FromPositionRotation(new float3(0f, 0.01f, 0f), quaternion.identity));
                entities.AddComponentData(e, definition);
                entities.AddComponentData(e, control);
                entities.AddComponentData(e, new PyCharacterInput());
                entities.AddComponentData(e, new PyCharacterState());
                entities.AddComponentData(e, profile.ToDefinition(definition, control));
                entities.AddComponentData(e, new PyPlatformerInput());
                entities.AddComponentData(e, new PyPlatformerState());
                entities.AddComponentData(e, new PyCharacterCapsuleRequest { Shape = low, Applied = -1 });
                var controller = ecs.CreateSystem<PyCharacterSystem>();

                int Move(int tick)
                {
                    ecs.SetTime(new global::Unity.Core.TimeData(tick / 60d, 1f / 60f));
                    controller.Update(ecs.Unmanaged);
                    entities.CompleteAllTrackedJobs();
                    return entities.GetComponentData<PyCharacterCapsuleRequest>(e).Applied;
                }

                Assert.AreEqual(low, Move(1));
                int body = entities.GetComponentData<PyBody>(e).Id;
                Assert.AreEqual(low, py.Value->Bodies[body].Shape);
                int stamp = py.Value->BroadphaseStamp;
                Assert.AreEqual(low, Move(2));
                Assert.AreEqual(stamp, py.Value->BroadphaseStamp);
                int box = py.Value->Shapes.AddBox(V3.Up * 1.6f, new V3(2f, 0.1f, 2f), Q.Identity);
                int roof = py.Value->AddStatic(box, Pose.Identity, Filter.Default);
                entities.SetComponentData(e, new PyCharacterCapsuleRequest { Shape = -1 });
                Assert.AreEqual(low, Move(3));
                Assert.AreEqual(low, py.Value->Bodies[body].Shape);
                py.Value->Remove(roof);
                Assert.AreEqual(-1, Move(4));
                int restored = py.Value->Bodies[body].Shape;
                Assert.AreEqual(2f, py.Value->Shapes.Shapes[restored].B.y + actor.Radius);
                int count = py.Value->Shapes.Shapes.Length;
                entities.SetComponentData(e, new PyCharacterCapsuleRequest { Shape = low });
                Assert.AreEqual(low, Move(5));
                entities.SetEnabled(e, false);
                Move(6);
                entities.SetComponentData(e, new PyCharacterCapsuleRequest { Shape = -1 });
                entities.SetEnabled(e, true);
                Assert.AreEqual(-1, Move(7));
                body = entities.GetComponentData<PyBody>(e).Id;
                Assert.AreEqual(restored, py.Value->Bodies[body].Shape);
                Assert.AreEqual(count, py.Value->Shapes.Shapes.Length);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(profile);
            }
        }

        public struct Cohort : IComponentData { }

        [TestCase(false)]
        [TestCase(true)]
        public void CompetingExpansionsUseBodyOrderAcrossArchetypes(bool reverse)
        {
            var py = PyWorld.Create(16, 1);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("ordered capsule requests");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                int wide = py.Value->Shapes.AddCapsule(V3.Up * 0.8f, V3.Up * 1.2f, 0.8f);
                actor.Radius = 0.4f;
                actor.Height = 2f;
                var pair = new Entity[2];
                for (int j = 0; j < 2; j++)
                {
                    int i = reverse ? 1 - j : j;
                    var e = pair[i] = entities.CreateEntity();
                    if (j == 0) entities.AddComponent<Cohort>(e);
                    entities.AddComponentData(e, new PySpawnOrder { Value = i });
                    entities.AddComponentData(e, LocalTransform.FromPositionRotation(new float3(i * 1.4f, 0f, 0f), quaternion.identity));
                    entities.AddComponentData(e, actor.ToDefinition());
                    entities.AddComponentData(e, actor.ToControl());
                    entities.AddComponentData(e, new PyCharacterInput());
                    entities.AddComponentData(e, new PyCharacterState());
                    entities.AddComponentData(e, new PyCharacterCapsuleRequest { Shape = wide, Applied = -1 });
                }
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                controller.Update(ecs.Unmanaged);
                entities.CompleteAllTrackedJobs();
                Assert.Less(entities.GetComponentData<PyBody>(pair[0]).Id, entities.GetComponentData<PyBody>(pair[1]).Id);
                Assert.AreEqual(wide, entities.GetComponentData<PyCharacterCapsuleRequest>(pair[0]).Applied);
                Assert.AreEqual(-1, entities.GetComponentData<PyCharacterCapsuleRequest>(pair[1]).Applied);
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
            }
        }

        [Test]
        public void CrouchingShapeIdsAndDigestsIgnoreProfileArchetypeOrder()
        {
            CollectionAssert.AreEqual(CrouchTrace(false, 1), CrouchTrace(true, 2));
        }

        static ulong[] CrouchTrace(bool reverse, int workers)
        {
            const int count = 68;
            var py = PyWorld.Create(96, workers);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var profile = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py crouch order");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                int floor = py.Value->Shapes.AddBox(-V3.Up * 0.5f, new V3(30f, 0.5f, 30f), Q.Identity);
                py.Value->AddStatic(floor, Pose.Identity, Filter.Default);
                int firstBody = py.Value->Bodies.Length;
                var actors = new Entity[count];
                var profiles = new PyPlatformerDefinition[count];
                for (int j = 0; j < count; j++)
                {
                    int i = reverse ? count - 1 - j : j;
                    var e = actors[i] = entities.CreateEntity();
                    if (j % 2 == 0) entities.AddComponent<Cohort>(e);
                    actor.Radius = i % 2 == 0 ? 0.375f : 0.5f;
                    profile.CrouchHeight = 1.125f + i / 128f;
                    var definition = actor.ToDefinition();
                    var control = actor.ToControl();
                    var position = new float3(i % 8 * 3, 0.01f, i / 8 * 3);
                    entities.AddComponentData(e, new PySpawnOrder { Value = i });
                    entities.AddComponentData(e, LocalTransform.FromPositionRotation(position, quaternion.identity));
                    entities.AddComponentData(e, definition);
                    entities.AddComponentData(e, control);
                    entities.AddComponentData(e, new PyCharacterInput());
                    entities.AddComponentData(e, new PyCharacterState());
                    profiles[i] = profile.ToDefinition(definition, control);
                }
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                int firstShape = -1;
                var trace = new ulong[16];
                for (int tick = 0; tick < trace.Length; tick++)
                {
                    if (tick == 8)
                    {
                        firstShape = py.Value->Shapes.Shapes.Length;
                        for (int j = 0; j < count; j++)
                        {
                            int i = reverse ? count - 1 - j : j;
                            entities.AddComponentData(actors[i], profiles[i]);
                            entities.AddComponentData(actors[i], new PyPlatformerInput { Held = PlatformerButtons.Crouch });
                            entities.AddComponentData(actors[i], new PyPlatformerState());
                        }
                    }
                    ecs.SetTime(new global::Unity.Core.TimeData((tick + 1) / 60d, 1f / 60f));
                    controller.Update(ecs.Unmanaged);
                    step.Update(ecs.Unmanaged);
                    entities.CompleteAllTrackedJobs();
                    trace[tick] = py.Value->Digest();
                }
                Assert.AreEqual(firstShape + count, py.Value->Shapes.Shapes.Length);
                for (int i = 0; i < count; i++)
                {
                    int body = entities.GetComponentData<PyBody>(actors[i]).Id;
                    Assert.AreEqual(firstBody + i, body);
                    int shape = py.Value->Bodies[body].Shape;
                    Assert.AreEqual(firstShape + i, shape);
                    var capsule = py.Value->Shapes.Shapes[shape];
                    Assert.AreEqual(profiles[i].Settings.Radius, capsule.Radius);
                    Assert.AreEqual(profiles[i].CrouchHeight, capsule.B.y + capsule.Radius);
                }
                return trace;
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(profile);
            }
        }

        static ulong[] Trace(int workers)
        {
            var py = PyWorld.Create(160, workers);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var profile = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            try
            {
                using var ecs = new global::Unity.Entities.World("py mixed controllers");
                var entities = ecs.EntityManager;
                entities.AddComponentData(entities.CreateEntity(), py);
                int floor = py.Value->Shapes.AddBox(-V3.Up * 0.5f, new V3(5f, 0.5f, 220f), Q.Identity);
                py.Value->AddStatic(floor, Pose.Identity, Filter.Default);
                var definition = actor.ToDefinition();
                var control = actor.ToControl();
                var abilities = profile.ToDefinition(definition, control);
                var focus = Entity.Null;
                for (int i = 0; i < 132; i++)
                {
                    var e = entities.CreateEntity();
                    var pos = new float3(i % 2 == 0 ? -0.8f : 0.8f, 0.01f, i / 2 * 3f);
                    entities.AddComponentData(e, LocalTransform.FromPositionRotation(pos, quaternion.identity));
                    entities.AddComponentData(e, definition);
                    entities.AddComponentData(e, control);
                    entities.AddComponentData(e, new PyCharacterInput { Move = i < 2 ? default : new float3(i % 2 == 0 ? 1f : -1f, 0f, 0f) });
                    entities.AddComponentData(e, new PyCharacterState());
                    if (i % 2 != 0) continue;
                    entities.AddComponentData(e, abilities);
                    entities.AddComponentData(e, new PyPlatformerInput());
                    entities.AddComponentData(e, new PyPlatformerState());
                    if (i == 0) focus = e;
                }
                var anchor = entities.CreateEntity();
                entities.AddComponentData(anchor, new PyRopeAnchor { Point = V3.Up * 5f });
                var zone = entities.CreateEntity();
                var controller = ecs.CreateSystem<PyCharacterSystem>();
                var step = ecs.CreateSystem<PyStepSystem>();
                int standing = -1;
                int shapes = 0;
                var trace = new ulong[44];
                for (int tick = 0; tick < trace.Length; tick++)
                {
                    if (tick == 10) entities.SetComponentData(focus, new PyPlatformerInput { Held = PlatformerButtons.Crouch });
                    if (tick == 12) entities.RemoveComponent<PyPlatformerInput>(focus);
                    if (tick == 14) entities.AddComponentData(focus, new PyPlatformerInput { Held = PlatformerButtons.Crouch });
                    if (tick == 15) entities.AddComponent<Disabled>(focus);
                    if (tick == 17) entities.RemoveComponent<Disabled>(focus);
                    if (tick == 20) entities.SetComponentData(focus, new PyPlatformerInput { Pressed = PlatformerButtons.Jump });
                    if (tick == 24) entities.SetComponentData(focus, new PyPlatformerInput { Pressed = PlatformerButtons.Interact });
                    if (tick == 28) entities.AddComponentData(zone, new PyPlatformerZone
                    {
                        Kind = PyPlatformerZoneKind.Water,
                        Region = new Aabb(new V3(-4f, -2f, -2f), new V3(0f, 10f, 2f)),
                        Filter = Filter.Default
                    });
                    if (tick == 32) entities.RemoveComponent<PyPlatformerZone>(zone);
                    ecs.SetTime(new global::Unity.Core.TimeData((tick + 1) / 60d, 1f / 60f));
                    controller.Update(ecs.Unmanaged);
                    step.Update(ecs.Unmanaged);
                    entities.CompleteAllTrackedJobs();
                    trace[tick] = py.Value->Digest();
                    if (tick == 15 || tick == 16)
                    {
                        Assert.IsFalse(entities.HasComponent<PyBody>(focus));
                        continue;
                    }
                    int body = entities.GetComponentData<PyBody>(focus).Id;
                    int shape = py.Value->Bodies[body].Shape;
                    var output = entities.GetComponentData<PyPlatformerState>(focus);
                    Assert.AreEqual(tick != 12 && tick != 13, output.IsActive);
                    var state = output.Value;
                    if (tick == 9)
                    {
                        standing = shape;
                        shapes = py.Value->Shapes.Shapes.Length;
                    }
                    if (tick == 10 || tick == 14) Assert.AreNotEqual(standing, shape);
                    if (tick == 12) Assert.AreEqual(standing, shape);
                    if (tick == 18) Assert.AreEqual(shapes, py.Value->Shapes.Shapes.Length);
                    if (tick == 20)
                    {
                        Assert.AreEqual(PlatformerButtons.None, entities.GetComponentData<PyPlatformerInput>(focus).Pressed);
                        Assert.Greater(entities.GetComponentData<PyCharacterState>(focus).Velocity.y, 0f);
                    }
                    if (tick == 24) Assert.AreEqual(PlatformerMode.Rope, state.Mode);
                    if (tick == 28) Assert.AreEqual(PlatformerMode.Swim, state.Mode);
                    if (tick == 32) Assert.AreNotEqual(PlatformerMode.Swim, state.Mode);
                }
                return trace;
            }
            finally
            {
                py.Dispose();
                Object.DestroyImmediate(actor);
                Object.DestroyImmediate(profile);
            }
        }
    }
}
#endif
