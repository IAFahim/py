#if PY_ENTITIES && UNITY_5_3_OR_NEWER
using System;
using NUnit.Framework;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace Py.Unity
{
    public unsafe class PyStepSystemTests
    {
        const int Cubes = 32;

        static Entity Spawn(EntityManager entities, int body, float3 position)
        {
            var e = entities.CreateEntity();
            entities.AddComponentData(e, new PyBody { Id = body });
            entities.AddComponentData(e, LocalTransform.FromPositionRotationScale(position, quaternion.identity, 2f));
            return e;
        }

        static void Tick(global::Unity.Entities.World ecs, SystemHandle system, int count)
        {
            for (int i = 0; i < count; i++)
            {
                system.Update(ecs.Unmanaged);
                ecs.EntityManager.CompleteAllTrackedJobs();
            }
        }

        [Test]
        public void CubesFallAndRestWithoutGarbage()
        {
            var ecs = new global::Unity.Entities.World("py");
            var entities = ecs.EntityManager;
            var py = PyWorld.Create(64);
            var w = py.Value;
            w->AddStatic(w->Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity), Pose.Identity, Filter.Default);
            int box = w->Shapes.AddBox(V3.Zero, new V3(0.5f, 0.5f, 0.5f), Q.Identity);
            entities.AddComponentData(entities.CreateEntity(), py);

            var cubes = new Entity[Cubes];
            for (int i = 0; i < Cubes; i++)
            {
                var at = new float3(2f * i - Cubes, 2f, 0f);
                cubes[i] = Spawn(entities, w->AddDynamic(box, new Pose(Q.Identity, new V3(at.x, at.y, at.z)), 1f, Filter.Default), at);
            }
            int platform = w->AddKinematic(box, Pose.Identity, Filter.Default);
            var driven = Spawn(entities, platform, new float3(0f, 40f, 30f));
            entities.AddComponent<PyDriven>(driven);

            var system = ecs.CreateSystem<PyStepSystem>();
            Tick(ecs, system, 30);
            Assert.Less(entities.GetComponentData<LocalTransform>(cubes[0]).Position.y, 1.9f);
            Tick(ecs, system, 270);
            for (int i = 0; i < Cubes; i++)
            {
                var t = entities.GetComponentData<LocalTransform>(cubes[i]);
                Assert.AreEqual(0.5f, t.Position.y, 0.02f);
                Assert.AreEqual(2f * i - Cubes, t.Position.x, 0.02f);
                Assert.AreEqual(2f, t.Scale);
            }
            Assert.AreEqual(new V3(0f, 40f, 30f), w->BodyRef(platform).Pose.pos);

            long before = GC.GetAllocatedBytesForCurrentThread();
            Tick(ecs, system, 60);
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;

            ecs.Dispose();
            py.Dispose();
            Assert.AreEqual(0L, bytes);
        }
    }
}
#endif
