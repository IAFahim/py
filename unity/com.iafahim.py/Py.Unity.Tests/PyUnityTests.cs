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
        public void PhysicsLayoutMatchesUnityPhysics() => Assert.AreEqual(0, PyPhysicsLayout.Check());

        static int Gather<Q>(ref Q q, ref Buf<int> bodies, in Aabb box, in Filter filter) where Q : struct, IQueries
        {
            var c = new BodyListCollector(bodies);
            q.OverlapAabb(box, filter, ref c);
            bodies = c.Bodies;
            return bodies.Length;
        }

        static int CastAll<Q>(ref Q q, ref Buf<CastHit> hits, in CastInput input) where Q : struct, IQueries
        {
            var c = new AllCollector<CastHit>(1f, hits);
            q.CastShape(input, ref c);
            hits = c.Hits;
            return hits.Length;
        }

        [Test]
        public void UnityPhysicsQuerySurfaceMatchesPy()
        {
            var py = World.Create(64);
            int box = py.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(5f, 0.5f, 5f), Q.Identity);
            int sphere = py.Shapes.AddSphere(V3.Zero, 0.5f);
            int pyGround = py.AddStatic(box, Pose.Identity, Filter.Default);
            int pyBall = py.AddDynamic(sphere, new Pose(Q.Identity, new V3(2f, 0.5f, 0f)), 1f, new Filter(2u, ~0u));
            py.UpdateBroadphase();

            var boxCollider = global::Unity.Physics.BoxCollider.Create(new global::Unity.Physics.BoxGeometry { Center = new float3(0f, -0.5f, 0f), Orientation = quaternion.identity, Size = new float3(10f, 1f, 10f), BevelRadius = 0f });
            var ballCollider = global::Unity.Physics.SphereCollider.Create(new global::Unity.Physics.SphereGeometry { Center = float3.zero, Radius = 0.5f }, new global::Unity.Physics.CollisionFilter { BelongsTo = 2u, CollidesWith = ~0u });
            var shapes = new global::Unity.Collections.NativeArray<global::Unity.Entities.BlobAssetReference<global::Unity.Physics.Collider>>(2, global::Unity.Collections.Allocator.Temp);
            shapes[sphere] = global::Unity.Physics.SphereCollider.Create(new global::Unity.Physics.SphereGeometry { Center = float3.zero, Radius = 0.5f });
            var world = new global::Unity.Physics.PhysicsWorld(1, 1, 0);
            var dynamics = world.DynamicBodies;
            dynamics[0] = new global::Unity.Physics.RigidBody { Collider = ballCollider, WorldFromBody = new RigidTransform(quaternion.identity, new float3(2f, 0.5f, 0f)), Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            var datas = world.MotionDatas;
            datas[0] = new global::Unity.Physics.MotionData { BodyFromMotion = RigidTransform.identity };
            var motions = world.MotionVelocities;
            motions[0] = new global::Unity.Physics.MotionVelocity { InverseInertia = new float3(1f, 1f, 1f), InverseMass = 1f };
            var statics = world.StaticBodies;
            statics[0] = new global::Unity.Physics.RigidBody { Collider = boxCollider, WorldFromBody = RigidTransform.identity, Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            world.CollisionWorld.BuildBroadphase(ref world, 1f / 60f, float3.zero, true);
            var overlaps = new global::Unity.Collections.NativeList<int>(8, global::Unity.Collections.Allocator.Temp);
            var queries = new UnityPhysicsQueries(world.CollisionWorld, shapes, overlaps);

            Assert.IsTrue(queries.IsDynamic(0));
            Assert.IsFalse(queries.IsDynamic(1));
            var bounds = queries.BodyBounds(0);
            Assert.AreEqual(1.5f, bounds.min.x, 1e-4f);
            Assert.AreEqual(2.5f, bounds.max.x, 1e-4f);

            var pyBodies = new Buf<int>(8);
            var unityBodies = new Buf<int>(8);
            var region = new Aabb(new V3(-1f, -1f, -1f), new V3(3f, 2f, 1f));
            Assert.AreEqual(2, Gather(ref py, ref pyBodies, region, Filter.Default));
            Assert.AreEqual(2, Gather(ref queries, ref unityBodies, region, Filter.Default));
            Assert.AreEqual(1, Gather(ref py, ref pyBodies, region, new Filter(1u, 1u)));
            Assert.AreEqual(pyGround, pyBodies[0]);
            Assert.AreEqual(1, Gather(ref queries, ref unityBodies, region, new Filter(1u, 1u)));
            Assert.AreEqual(1, unityBodies[0]);

            var pyHits = new Buf<CastHit>(8);
            var unityHits = new Buf<CastHit>(8);
            var cast = new CastInput(sphere, new Pose(Q.Identity, new V3(-2f, 0.6f, 0f)), new V3(6f, 0f, 0f), Filter.Default);
            Assert.AreEqual(1, CastAll(ref py, ref pyHits, cast));
            Assert.AreEqual(1, CastAll(ref queries, ref unityHits, cast));
            for (int i = 0; i < pyHits.Length; i++)
            {
                bool ball = pyHits[i].Body == pyBall;
                int j = 0;
                while (j < unityHits.Length && (unityHits[j].Body == 0) != ball) j++;
                Assert.Less(j, unityHits.Length);
                Assert.AreEqual(pyHits[i].Fraction, unityHits[j].Fraction, 1e-3f);
                Assert.AreEqual(pyHits[i].Normal.x, unityHits[j].Normal.x, 1e-3f);
                Assert.AreEqual(pyHits[i].Normal.y, unityHits[j].Normal.y, 1e-3f);
                Assert.AreEqual(pyHits[i].Position.x, unityHits[j].Position.x, 1e-3f);
            }

            pyBodies.Dispose();
            unityBodies.Dispose();
            pyHits.Dispose();
            unityHits.Dispose();
            overlaps.Dispose();
            world.Dispose();
            shapes[sphere].Dispose();
            shapes.Dispose();
            boxCollider.Dispose();
            ballCollider.Dispose();
            py.Dispose();
        }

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

        [Test]
        public void UnityCharacterBodiesReadMotionData()
        {
            var shapes = new global::Unity.Collections.NativeArray<global::Unity.Entities.BlobAssetReference<global::Unity.Physics.Collider>>(1, global::Unity.Collections.Allocator.Temp);
            var world = new global::Unity.Physics.PhysicsWorld(1, 2, 0);
            var bodies = world.Bodies;
            bodies[0] = new global::Unity.Physics.RigidBody { WorldFromBody = new RigidTransform(quaternion.identity, new float3(1f, 2f, 3f)), Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            bodies[1] = new global::Unity.Physics.RigidBody { WorldFromBody = new RigidTransform(quaternion.identity, new float3(4f, 0f, 0f)), Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            bodies[2] = new global::Unity.Physics.RigidBody { WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, -1f, 0f)), Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            var motions = world.MotionVelocities;
            motions[0] = new global::Unity.Physics.MotionVelocity { LinearVelocity = new float3(1f, 0f, 0f), AngularVelocity = new float3(0f, 2f, 0f), InverseInertia = new float3(0.5f, 0.5f, 0.5f), InverseMass = 0.25f };
            motions[1] = new global::Unity.Physics.MotionVelocity { LinearVelocity = new float3(0f, 3f, 0f), InverseMass = 0f };
            var datas = world.MotionDatas;
            datas[0] = new global::Unity.Physics.MotionData { BodyFromMotion = new RigidTransform(quaternion.identity, new float3(0f, 0.5f, 0f)) };
            var queries = new UnityCharacterBodies(world, new UnityPhysicsQueries(world.CollisionWorld, shapes));

            Assert.IsTrue(queries.IsDynamic(0));
            Assert.IsFalse(queries.IsDynamic(1));
            Assert.IsFalse(queries.IsDynamic(2));
            Assert.IsFalse(queries.IsDynamic(-1));

            Assert.IsTrue(queries.BodyComponents(0, out var pose, out var velocity, out var mass));
            Assert.AreEqual(2f, pose.pos.y);
            Assert.AreEqual(1f, velocity.Linear.x);
            Assert.AreEqual(2f, velocity.Angular.y);
            Assert.AreEqual(0.25f, mass.InvMass);
            Assert.AreEqual(0.5f, mass.InvInertia.z);
            Assert.AreEqual(0.5f, mass.Frame.pos.y);
            Assert.IsTrue(queries.BodyComponents(1, out _, out velocity, out mass));
            Assert.AreEqual(3f, velocity.Linear.y);
            Assert.AreEqual(0f, mass.InvMass);
            Assert.IsFalse(queries.BodyComponents(2, out pose, out _, out _));
            Assert.AreEqual(0f, pose.pos.y);

            Assert.IsTrue(queries.BodyPose(2, out pose));
            Assert.AreEqual(-1f, pose.pos.y);
            Assert.IsFalse(queries.BodyPose(3, out _));

            var characterOfBody = stackalloc int[3] { -1, 7, -1 };
            var env = new Py.Character.QueriesCharacterWorld<UnityCharacterBodies>(queries) { CharacterOfBody = characterOfBody, CharacterOfBodyCount = 3 };
            Assert.AreEqual(7, env.CharacterOf(1));
            Assert.AreEqual(-1, env.CharacterOf(0));
            Assert.IsTrue(env.IsDynamic(0));

            world.Dispose();
            shapes.Dispose();
        }

        [Test]
        public void CharacterControllerLandsOnUnityPhysics()
        {
            var groundCollider = global::Unity.Physics.BoxCollider.Create(new global::Unity.Physics.BoxGeometry { Center = new float3(0f, -0.5f, 0f), Orientation = quaternion.identity, Size = new float3(20f, 1f, 20f), BevelRadius = 0f });
            var ballCollider = global::Unity.Physics.SphereCollider.Create(new global::Unity.Physics.SphereGeometry { Center = new float3(0f, 0.5f, 0f), Radius = 0.5f });
            var shapes = new global::Unity.Collections.NativeArray<global::Unity.Entities.BlobAssetReference<global::Unity.Physics.Collider>>(1, global::Unity.Collections.Allocator.Temp);
            shapes[0] = ballCollider;
            var world = new global::Unity.Physics.PhysicsWorld(1, 1, 0);
            var dynamics = world.DynamicBodies;
            dynamics[0] = new global::Unity.Physics.RigidBody { Collider = ballCollider, WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, 1f, 0f)), Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            var statics = world.StaticBodies;
            statics[0] = new global::Unity.Physics.RigidBody { Collider = groundCollider, WorldFromBody = RigidTransform.identity, Entity = global::Unity.Entities.Entity.Null, Scale = 1f };
            var motions = world.MotionVelocities;
            motions[0] = new global::Unity.Physics.MotionVelocity { InverseMass = 0f };
            world.CollisionWorld.BuildBroadphase(ref world, 1f / 60f, float3.zero, true);

            var characters = Py.Character.CharacterSystem.Create(4);
            characters.Attach(0, new Pose(Q.Identity, new V3(0f, 1f, 0f)), new Py.Character.CharacterCollider { Shape = 0, Filter = Filter.Default }, Py.Character.CharacterProperties.Default);
            var ctx = Py.Character.CharacterContext.Create();
            var inputs = new Buf<Py.Character.BasicInput>(1);
            inputs.Add(default);
            var rules = Py.Character.BasicRules.Create(inputs);
            var bodies = new UnityCharacterBodies(world, new UnityPhysicsQueries(world.CollisionWorld, shapes));
            var env = new Py.Character.QueriesCharacterWorld<UnityCharacterBodies>(bodies, &characters);
            var materials = default(Buf<Material>);
            for (int i = 0; i < 90; i++) characters.Tick(ref rules, ref env, ref bodies, ref ctx, materials, 1f / 60f);

            Assert.IsTrue(characters.States.Ptr[0].IsGrounded);
            Assert.AreEqual(1, characters.States.Ptr[0].GroundHit.Body);
            Assert.AreEqual(0f, characters.States.Ptr[0].Pose.pos.y, 0.05f);
            Assert.AreEqual(characters.States.Ptr[0].Pose.pos.y, world.DynamicBodies[0].WorldFromBody.pos.y);

            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
            shapes.Dispose();
            ballCollider.Dispose();
            groundCollider.Dispose();
        }
#endif
    }
}
