#if PY_UNITY_PHYSICS && UNITY_5_3_OR_NEWER
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using UCollider = Unity.Physics.Collider;

namespace Py.Unity
{
    public unsafe class PyBurstTests
    {
        struct Answer
        {
            public int Overlaps;
            public int RayBody;
            public float RayFraction;
            public int Managed;
        }

        struct BodyCounter : IBodyCollector
        {
            public int Count;

            public bool Add(int body)
            {
                Count++;
                return true;
            }
        }

        [BurstCompile(CompileSynchronously = true)]
        struct QueryJob : IJob
        {
            public UnityPhysicsQueries Queries;
            public NativeReference<Answer> Result;

            [BurstDiscard]
            static void MarkManaged(ref Answer answer) => answer.Managed = 1;

            public void Execute()
            {
                var answer = new Answer { RayBody = -1 };
                MarkManaged(ref answer);
                var bodies = new BodyCounter();
                Queries.OverlapAabb(new Aabb(new V3(-1f, -1f, -1f), new V3(1f, 1f, 1f)), Filter.Default, ref bodies);
                answer.Overlaps = bodies.Count;
                var ray = new ClosestCollector<RayHit>(1f);
                if (Queries.CastRay(new RayInput(new V3(0.3f, 3f, 0.2f), new V3(0.3f, -3f, 0.2f), Filter.Default), ref ray))
                {
                    answer.RayBody = ray.Hit.Body;
                    answer.RayFraction = ray.Hit.Fraction;
                }
                Result.Value = answer;
            }
        }

        [Test]
        public void UnityPhysicsQueriesRunInABurstJob()
        {
            var box = global::Unity.Physics.BoxCollider.Create(new global::Unity.Physics.BoxGeometry { Center = new float3(0f, -0.5f, 0f), Orientation = quaternion.identity, Size = new float3(10f, 1f, 10f), BevelRadius = 0f });
            var shapes = new NativeArray<BlobAssetReference<UCollider>>(1, Allocator.TempJob);
            var overlaps = new NativeList<int>(8, Allocator.TempJob);
            var result = new NativeReference<Answer>(Allocator.TempJob);
            var world = new global::Unity.Physics.PhysicsWorld(1, 0, 0);
            var statics = world.StaticBodies;
            statics[0] = new global::Unity.Physics.RigidBody { Collider = box, WorldFromBody = RigidTransform.identity, Entity = Entity.Null, Scale = 1f };
            world.CollisionWorld.BuildBroadphase(ref world, 1f / 60f, float3.zero, true);

            new QueryJob { Queries = new UnityPhysicsQueries(world.CollisionWorld, shapes, overlaps), Result = result }.Schedule().Complete();
            var answer = result.Value;

            world.Dispose();
            result.Dispose();
            overlaps.Dispose();
            shapes.Dispose();
            box.Dispose();

            Assert.AreEqual(1, answer.Overlaps);
            Assert.AreEqual(0, answer.RayBody);
            Assert.AreEqual(0.5f, answer.RayFraction, 1e-5f);
            Assert.AreEqual(0, answer.Managed);
        }
    }
}
#endif
