using Py.Character;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Xunit;
using UCollider = Unity.Physics.Collider;

namespace Py.Unity.Tests;

public unsafe class CharacterBodiesTests
{
    [Fact]
    public void MeasuresDistanceToOneBody()
    {
        var ball = SphereCollider.Create(new SphereGeometry { Center = float3.zero, Radius = 0.5f });
        var shapes = new NativeArray<BlobAssetReference<UCollider>>(1, Allocator.Temp);
        shapes[0] = ball;
        var world = new PhysicsWorld(2, 0, 0);
        var bodies = world.Bodies;
        bodies[0] = new RigidBody { Collider = ball, WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, 0f, 0f)), Scale = 1f };
        bodies[1] = new RigidBody { Collider = ball, WorldFromBody = new RigidTransform(quaternion.identity, new float3(10f, 0f, 0f)), Scale = 1f };
        var q = new UnityCharacterBodies(world, new UnityPhysicsQueries(world.CollisionWorld, shapes));

        Assert.True(q.BodyDistance(0, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), 0, 1f, out float d, out var n));
        Assert.Equal(0.5f, d, 5);
        Assert.Equal(new V3(0f, 1f, 0f), n);
        Assert.False(q.BodyDistance(0, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), 1, 1f, out _, out _));
        Assert.False(q.BodyDistance(0, Pose.Identity, 2, 1f, out _, out _));
        Assert.False(q.BodyDistance(3, Pose.Identity, 0, 1f, out _, out _));

        world.Dispose();
        shapes.Dispose();
        ball.Dispose();
    }

    [Fact]
    public void ReadsPoseVelocityAndMassFromMotionData()
    {
        var shapes = new NativeArray<BlobAssetReference<UCollider>>(1, Allocator.Temp);
        var world = new PhysicsWorld(1, 2, 0);
        var bodies = world.Bodies;
        bodies[0] = new RigidBody { WorldFromBody = new RigidTransform(quaternion.RotateY(0.5f), new float3(1f, 2f, 3f)), Scale = 1f };
        bodies[1] = new RigidBody { WorldFromBody = new RigidTransform(quaternion.identity, new float3(4f, 0f, 0f)), Scale = 1f };
        bodies[2] = new RigidBody { WorldFromBody = new RigidTransform(quaternion.identity, new float3(0f, -1f, 0f)), Scale = 1f };
        var motions = world.MotionVelocities;
        motions[0] = new MotionVelocity { LinearVelocity = new float3(1f, 0f, 0f), AngularVelocity = new float3(0f, 2f, 0f), InverseInertia = new float3(0.5f, 0.25f, 0.5f), InverseMass = 0.25f };
        motions[1] = new MotionVelocity { LinearVelocity = new float3(0f, 3f, 0f), InverseMass = 0f };
        var datas = world.MotionDatas;
        datas[0] = new MotionData { BodyFromMotion = new RigidTransform(quaternion.identity, new float3(0f, 0.5f, 0f)) };
        var q = new UnityCharacterBodies(world, new UnityPhysicsQueries(world.CollisionWorld, shapes));

        Assert.True(q.IsDynamic(0));
        Assert.False(q.IsDynamic(1));
        Assert.False(q.IsDynamic(2));
        Assert.False(q.IsDynamic(-1));

        Assert.True(q.BodyComponents(0, out var pose, out var velocity, out var mass));
        Assert.Equal(new V3(1f, 2f, 3f), pose.pos);
        Assert.Equal(quaternion.RotateY(0.5f).value.y, pose.rot.y);
        Assert.Equal(new V3(1f, 0f, 0f), velocity.Linear);
        Assert.Equal(new V3(0f, 2f, 0f), velocity.Angular);
        Assert.Equal(0.25f, mass.InvMass);
        Assert.Equal(new V3(0.5f, 0.25f, 0.5f), mass.InvInertia);
        Assert.Equal(new V3(0f, 0.5f, 0f), mass.Frame.pos);
        var point = BodyMath.PointVelocity(velocity, mass, pose, pose.pos + new V3(0f, 0.5f, 1f));
        Assert.Equal(1f + 2f, point.x, 5);

        Assert.True(q.BodyComponents(1, out _, out velocity, out mass));
        Assert.Equal(3f, velocity.Linear.y);
        Assert.Equal(0f, mass.InvMass);
        Assert.False(q.BodyComponents(2, out pose, out velocity, out mass));
        Assert.Equal(Pose.Identity, pose);
        Assert.Equal(Pose.Identity, mass.Frame);

        Assert.True(q.BodyPose(2, out pose));
        Assert.Equal(-1f, pose.pos.y);
        Assert.False(q.BodyPose(3, out _));
        Assert.False(q.BodyPose(-1, out _));

        var characterOfBody = stackalloc int[3] { -1, 7, -1 };
        var env = new QueriesCharacterWorld<UnityCharacterBodies>(q) { CharacterOfBody = characterOfBody, CharacterOfBodyCount = 3 };
        Assert.Equal(7, env.CharacterOf(1));
        Assert.Equal(CharacterConstants.None, env.CharacterOf(0));
        Assert.Equal(CharacterConstants.None, env.CharacterOf(9));
        Assert.True(env.IsDynamic(0));
        Assert.True(env.BodyPose(1, out pose));
        Assert.Equal(4f, pose.pos.x);

        world.Dispose();
        shapes.Dispose();
    }
}
