using NUnit.Framework;
using Unity.Mathematics;

namespace Py.Unity
{
    public unsafe class PyUnityTests
    {
        [Test]
        public void LayoutMatchesUnityMathematics() => Assert.AreEqual(0, PyUnityLayout.Check());

        [Test]
        public void ConversionsKeepBits()
        {
            var p = new Pose(new Q(0.1f, -0.2f, 0.3f, 0.9f), new V3(1.5f, -2.25f, 1e-7f));
            var t = p.ToUnity();
            Assert.AreEqual(p.rot.x, t.rot.value.x);
            Assert.AreEqual(p.rot.w, t.rot.value.w);
            Assert.AreEqual(p.pos.z, t.pos.z);
            var back = t.ToPy();
            Assert.IsTrue(back.Equals(p));
            Assert.AreEqual(new float3(1f, 2f, 3f), new V3(1f, 2f, 3f).ToUnity());
        }

        [Test]
        public void WorldStepsInUnity()
        {
            var w = World.Create(64);
            int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(10f, 0.5f, 10f), Q.Identity);
            w.AddStatic(ground, Pose.Identity, Filter.Default);
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.5f), new Pose(Q.Identity, new V3(0f, 2f, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 120; i++) w.Step();
            float y = w.BodyRef(ball).Pose.pos.y;
            w.Dispose();
            Assert.That(y, Is.InRange(0.4f, 0.6f));
        }

#if PY_ENTITIES
        [Test]
        public void TransformsCopyBothWays()
        {
            var w = World.Create(64);
            int a = w.AddKinematic(w.Shapes.AddSphere(V3.Zero, 0.5f), Pose.Identity, Filter.Default);
            var id = new PyBody { Id = a };
            var t = global::Unity.Transforms.LocalTransform.FromPositionRotation(new float3(1f, 2f, 3f), quaternion.RotateY(0.5f));
            PyTransforms.CopyIn(w.Bodies.Ptr, &id, &t, 1);
            Assert.AreEqual(new V3(1f, 2f, 3f), w.BodyRef(a).Pose.pos);
            w.BodyRef(a).Pose.pos = new V3(4f, 5f, 6f);
            PyTransforms.CopyOut(w.Bodies.Ptr, &id, &t, 1);
            Assert.AreEqual(new float3(4f, 5f, 6f), t.Position);
            Assert.AreEqual(1f, t.Scale);
            w.Dispose();
        }
#endif

#if PY_UNITY_PHYSICS
        [Test]
        public void UnityPhysicsBackendMatchesPyQueries()
        {
            var py = World.Create(64);
            int box = py.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(5f, 0.5f, 5f), Q.Identity);
            int sphere = py.Shapes.AddSphere(V3.Zero, 0.5f);
            py.AddStatic(box, Pose.Identity, Filter.Default);
            py.UpdateBroadphase();

            var boxCollider = global::Unity.Physics.BoxCollider.Create(new global::Unity.Physics.BoxGeometry { Center = new float3(0f, -0.5f, 0f), Orientation = quaternion.identity, Size = new float3(10f, 1f, 10f), BevelRadius = 0f });
            var sphereCollider = global::Unity.Physics.SphereCollider.Create(new global::Unity.Physics.SphereGeometry { Center = float3.zero, Radius = 0.5f });
            var shapes = new global::Unity.Collections.NativeArray<global::Unity.Entities.BlobAssetReference<global::Unity.Physics.Collider>>(2, global::Unity.Collections.Allocator.Temp);
            shapes[sphere] = sphereCollider;
            var world = new global::Unity.Physics.PhysicsWorld(1, 0, 0);
            var statics = world.StaticBodies;
            statics[0] = new global::Unity.Physics.RigidBody { Collider = boxCollider, WorldFromBody = RigidTransform.identity, Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            world.CollisionWorld.BuildBroadphase(ref world, 1f / 60f, float3.zero, true);
            var queries = new UnityPhysicsQueries(world.CollisionWorld, shapes);

            var ray = new RayInput(new V3(0.3f, 3f, 0.2f), new V3(0.3f, -3f, 0.2f), Filter.Default);
            Assert.IsTrue(py.CastRay(ray, out var pyRay));
            Assert.IsTrue(queries.CastRay(ray, out var unityRay));
            Assert.AreEqual(pyRay.Fraction, unityRay.Fraction, 1e-5f);
            Assert.AreEqual(pyRay.Normal.y, unityRay.Normal.y, 1e-5f);

            var cast = new CastInput(sphere, new Pose(Q.Identity, new V3(0.3f, 3f, 0.2f)), new V3(0f, -6f, 0f), Filter.Default);
            Assert.IsTrue(py.CastShape(cast, out var pyCast));
            Assert.IsTrue(queries.CastShape(cast, out var unityCast));
            Assert.AreEqual(pyCast.Fraction, unityCast.Fraction, 1e-4f);
            Assert.AreEqual(pyCast.Normal.y, unityCast.Normal.y, 1e-4f);

            var dist = new DistanceInput(sphere, new Pose(Q.Identity, new V3(0.3f, 1f, 0.2f)), 2f, Filter.Default);
            Assert.IsTrue(py.Distance(dist, out var pyDist));
            Assert.IsTrue(queries.Distance(dist, out var unityDist));
            Assert.AreEqual(pyDist.Distance, unityDist.Distance, 1e-4f);

            var miss = new RayInput(new V3(0.3f, 3f, 0.2f), new V3(0.3f, 3f, 0.2f) + new V3(0f, 1f, 0f), Filter.Default);
            Assert.IsFalse(queries.CastRay(miss, out _));
            var blocked = new RayInput(ray.Start, ray.End, new Filter(1u, 0u));
            Assert.IsFalse(queries.CastRay(blocked, out _));

            world.Dispose();
            shapes.Dispose();
            boxCollider.Dispose();
            sphereCollider.Dispose();
            py.Dispose();
        }
#endif
    }
}
