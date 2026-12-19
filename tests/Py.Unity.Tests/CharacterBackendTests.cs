using Py.Character;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Xunit;
using UCollider = Unity.Physics.Collider;

namespace Py.Unity.Tests;

public unsafe class CharacterBackendTests
{
    sealed class Scene : IDisposable
    {
        public BlobAssetReference<UCollider> Ball = SphereCollider.Create(new SphereGeometry { Center = new float3(0f, 0.5f, 0f), Radius = 0.5f });
        public BlobAssetReference<UCollider> Small = SphereCollider.Create(new SphereGeometry { Center = new float3(0f, 0.3f, 0f), Radius = 0.3f });
        public BlobAssetReference<UCollider> Ground = BoxCollider.Create(new BoxGeometry { Center = float3.zero, Orientation = quaternion.identity, Size = new float3(20f, 1f, 20f) });
        public NativeArray<BlobAssetReference<UCollider>> Shapes;
        public PhysicsWorld World = new PhysicsWorld(1, 2, 0);
        public CharacterSystem System = CharacterSystem.Create(4);
        public CharacterContext Context = CharacterContext.Create();
        public Buf<BasicInput> Inputs = new Buf<BasicInput>(4);
        public BasicRules Rules;

        public Scene()
        {
            Shapes = new NativeArray<BlobAssetReference<UCollider>>(2, Allocator.Temp);
            Shapes[0] = Ball;
            Shapes[1] = Small;
            var bodies = World.Bodies;
            bodies[0] = new RigidBody { Collider = Ball, WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, 2f, 0f)), Scale = 1f };
            bodies[1] = new RigidBody { Collider = Ball, WorldFromBody = new RigidTransform(quaternion.identity, new float3(4f, 0.5f, 0f)), Scale = 1f };
            bodies[2] = new RigidBody { Collider = Ground, WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, -0.5f, 0f)), Scale = 1f };
            var motions = World.MotionVelocities;
            motions[1] = new MotionVelocity { InverseMass = 0.5f, InverseInertia = new float3(1f, 1f, 1f) };
            System.Attach(0, new Pose(Q.Identity, new V3(0f, 2f, 0f)), new CharacterCollider { Shape = 0, Filter = Filter.Default }, CharacterProperties.Default);
            Inputs.Add(default);
            Rules = BasicRules.Create(Inputs);
        }

        public UnityCharacterBodies Bodies => new UnityCharacterBodies(World, new UnityPhysicsQueries(World.CollisionWorld, Shapes));

        public void Tick(int ticks)
        {
            var bodies = Bodies;
            fixed (CharacterSystem* sys = &System)
            {
                var env = new QueriesCharacterWorld<UnityCharacterBodies>(bodies, sys);
                var materials = default(Buf<Material>);
                for (int i = 0; i < ticks; i++) System.Tick(ref Rules, ref env, ref bodies, ref Context, materials, 1f / 60f);
            }
        }

        public void Dispose()
        {
            Inputs.Dispose();
            Context.Dispose();
            System.Dispose();
            World.Dispose();
            Shapes.Dispose();
            Ball.Dispose();
            Small.Dispose();
            Ground.Dispose();
        }
    }

    [Fact]
    public void CharacterFallsThroughEmptyUnityQueriesAndWritesItsPoseBack()
    {
        using var s = new Scene();
        s.Tick(30);
        ref var st = ref s.System.States.Ptr[0];
        Assert.False(st.IsGrounded);
        Assert.True(st.Pose.pos.y < 2f - 3f, $"y {st.Pose.pos.y}");
        Assert.True(st.RelativeVelocity.y < -10f);
        Assert.Equal(st.Pose.pos.y, s.World.Bodies[0].WorldFromBody.pos.y);
    }

    [Fact]
    public void CharacterStandsOnAPlantedUnityGroundHit()
    {
        using var s = new Scene();
        var casts = new NativeArray<ColliderCastHit>(1, Allocator.Temp);
        casts[0] = new ColliderCastHit { Fraction = 0f, RigidBodyIndex = 2, ColliderKey = ColliderKey.Empty, Position = new float3(0f, 2f, 0f), SurfaceNormal = new float3(0f, 1f, 0f) };
        var cw = s.World.CollisionWorld;
        cw.PlantedCasts = casts;
        s.World.CollisionWorld = cw;
        for (int i = 1; i <= 30; i++)
        {
            s.Tick(1);
            Assert.True(s.System.States.Ptr[0].IsGrounded);
            Assert.Equal(2f + i * CharacterConstants.CollisionOffset, s.System.States.Ptr[0].Pose.pos.y, 4);
        }
        ref var st = ref s.System.States.Ptr[0];
        Assert.Equal(2, st.GroundHit.Body);
        Assert.Equal(1f, st.GroundHit.Normal.y);
        Assert.True(MathF.Abs(st.RelativeVelocity.y) < 1e-3f);
        Assert.Equal(st.Pose.pos.y, s.World.Bodies[0].WorldFromBody.pos.y);
        casts.Dispose();
    }

    [Fact]
    public void UnityCharacterBodiesWritePushesPosesAndShapes()
    {
        using var s = new Scene();
        var w = s.Bodies;
        w.ApplyImpulse(new DeferredImpulse { Body = 1, LinearVelocityChange = new V3(1f, 0f, 0f), AngularVelocityChange = new V3(0f, 2f, 0f), Displacement = new V3(0f, 0.25f, 0f) });
        Assert.Equal(1f, s.World.MotionVelocities[1].LinearVelocity.x);
        Assert.Equal(2f, s.World.MotionVelocities[1].AngularVelocity.y);
        Assert.Equal(0.75f, s.World.Bodies[1].WorldFromBody.pos.y);
        w.ApplyImpulse(new DeferredImpulse { Body = 0, LinearVelocityChange = new V3(1f, 0f, 0f) });
        Assert.Equal(0f, s.World.MotionVelocities[0].LinearVelocity.x);
        w.ApplyImpulse(new DeferredImpulse { Body = 2, LinearVelocityChange = new V3(1f, 0f, 0f), Displacement = new V3(1f, 0f, 0f) });
        Assert.Equal(1f, s.World.Bodies[2].WorldFromBody.pos.x);
        w.ApplyImpulse(new DeferredImpulse { Body = 9, Displacement = new V3(1f, 0f, 0f) });
        w.SetPose(1, new Pose(Q.Identity, new V3(5f, 1f, 0f)));
        Assert.Equal(5f, s.World.Bodies[1].WorldFromBody.pos.x);
        w.SetPose(9, Pose.Identity);
        w.SetShape(0, 1);
        Assert.Equal(0.3f, s.World.Bodies[0].Collider.Value.Radius);
        w.SetShape(0, 7);
        Assert.Equal(0.3f, s.World.Bodies[0].Collider.Value.Radius);
    }
}
