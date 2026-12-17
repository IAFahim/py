using Py.Vehicles;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Transforms;
using Xunit;
using UCollider = Unity.Physics.Collider;
using UMaterial = Unity.Physics.Material;
using URayHit = Unity.Physics.RaycastHit;
using UCastHit = Unity.Physics.ColliderCastHit;
using UDistanceHit = Unity.Physics.DistanceHit;

namespace Py.Unity.Tests;

public unsafe class AdapterTests : IDisposable
{
    readonly PhysicsWorld world;
    readonly NativeArray<BlobAssetReference<UCollider>> shapes;
    readonly BlobAssetReference<UCollider> open;
    readonly BlobAssetReference<UCollider> layer2;
    readonly BlobAssetReference<UCollider> sphere;

    public AdapterTests()
    {
        world = new PhysicsWorld(2, 2, 0);
        open = BlobAssetReference<UCollider>.Create(new UCollider { Filter = CollisionFilter.Default });
        layer2 = BlobAssetReference<UCollider>.Create(new UCollider { Filter = new CollisionFilter { BelongsTo = 2u, CollidesWith = 2u } });
        sphere = SphereCollider.Create(new SphereGeometry { Center = float3.zero, Radius = 0.5f });
        var bodies = world.Bodies;
        bodies[0] = new RigidBody { Collider = open, WorldFromBody = RigidTransform.identity, Scale = 1f };
        bodies[1] = new RigidBody { Collider = layer2, WorldFromBody = RigidTransform.identity, Scale = 1f };
        bodies[2] = new RigidBody { Collider = open, WorldFromBody = RigidTransform.identity, Scale = 1f };
        bodies[3] = new RigidBody { Collider = open, WorldFromBody = RigidTransform.identity, Scale = 1f };
        var velocities = world.LinearVelocities;
        velocities[0] = new float3(1f, 0f, 0f);
        shapes = new NativeArray<BlobAssetReference<UCollider>>(3, Allocator.Persistent);
        shapes[2] = sphere;
    }

    public void Dispose()
    {
        world.Dispose();
        shapes.Dispose();
        open.Dispose();
        layer2.Dispose();
        sphere.Dispose();
    }

    static UMaterial Mat(CollisionResponse r, byte tags = 0)
    {
        var m = new Material { Friction = 0.5f, Response = r, CustomTags = tags }.ToUnity();
        return m;
    }

    static URayHit Ray(int body, float f, CollisionResponse r = CollisionResponse.Collide, byte tags = 0) => new URayHit
    {
        RigidBodyIndex = body,
        Fraction = f,
        Position = new float3(0f, 10f - 20f * f, 0f),
        SurfaceNormal = new float3(0f, 1f, 0f),
        ColliderKey = ColliderKey.Of(7u),
        Material = Mat(r, tags)
    };

    static UCastHit Cast(int body, float f, CollisionResponse r = CollisionResponse.Collide) => new UCastHit
    {
        RigidBodyIndex = body,
        Fraction = f,
        Position = new float3(0f, -f, 0f),
        SurfaceNormal = new float3(0f, 1f, 0f),
        ColliderKey = ColliderKey.Of(3u),
        Material = Mat(r)
    };

    static UDistanceHit Dist(int body, float d) => new UDistanceHit
    {
        RigidBodyIndex = body,
        Fraction = d,
        Position = new float3(d, 0f, 0f),
        SurfaceNormal = new float3(1f, 0f, 0f),
        ColliderKey = ColliderKey.Of(1u),
        Material = Mat(CollisionResponse.Collide)
    };

    PhysicsWorld With(URayHit[]? rays = null, UCastHit[]? casts = null, UDistanceHit[]? dists = null)
    {
        var w = world;
        w.CollisionWorld.PlantedRays = new NativeArray<URayHit>(rays ?? Array.Empty<URayHit>(), Allocator.Temp);
        w.CollisionWorld.PlantedCasts = new NativeArray<UCastHit>(casts ?? Array.Empty<UCastHit>(), Allocator.Temp);
        w.CollisionWorld.PlantedDistances = new NativeArray<UDistanceHit>(dists ?? Array.Empty<UDistanceHit>(), Allocator.Temp);
        return w;
    }

    static void Free(PhysicsWorld w)
    {
        w.CollisionWorld.PlantedRays.Dispose();
        w.CollisionWorld.PlantedCasts.Dispose();
        w.CollisionWorld.PlantedDistances.Dispose();
    }

    [Fact]
    public void RayKeepsClosestAndSkipsIgnoredBody()
    {
        var w = With(rays: new[] { Ray(3, 0.6f), Ray(2, 0.2f), Ray(0, 0.4f) });
        var q = new UnityPhysicsQueries(w.CollisionWorld, shapes);
        var input = new RayInput(new V3(0f, 10f, 0f), new V3(0f, -10f, 0f), Filter.Default, 2);
        Assert.True(q.CastRay(input, out var hit));
        Assert.Equal(0, hit.Body);
        Assert.Equal(0.4f, hit.Fraction);
        Assert.Equal(7, hit.SubKey);
        Assert.Equal(new V3(0f, 1f, 0f), hit.Normal);
        var all = new AllCollector<RayHit>(1f, new Buf<RayHit>(8));
        q.CastRay(input, ref all);
        Assert.Equal(2, all.Count);
        all.Hits.Dispose();
        Free(w);
    }

    [Fact]
    public void RayUsesFilterAndMaterialMap()
    {
        var w = With(rays: new[] { Ray(1, 0.1f), Ray(3, 0.5f) });
        var q = new UnityPhysicsQueries(w.CollisionWorld, shapes);
        ushort* map = stackalloc ushort[4] { 0, 0, 0, 9 };
        q.BodyMaterials = map;
        q.BodyMaterialCount = 4;
        Assert.True(q.CastRay(new RayInput(V3.Zero, V3.Down, new Filter(1u, 1u)), out var hit));
        Assert.Equal(3, hit.Body);
        Assert.Equal(9, hit.Material);
        Assert.True(q.CastRay(new RayInput(V3.Zero, V3.Down, new Filter(2u, 2u)), out hit));
        Assert.Equal(1, hit.Body);
        Assert.Equal(0, hit.Material);
        Free(w);
    }

    [Fact]
    public void CastAppliesPyFilterThroughBodyColliders()
    {
        var w = With(casts: new[] { Cast(1, 0.1f), Cast(3, 0.3f), Cast(0, 0.2f) });
        var q = new UnityPhysicsQueries(w.CollisionWorld, shapes);
        var input = new CastInput(2, Pose.Identity, new V3(0f, -1f, 0f), new Filter(1u, 1u));
        Assert.True(q.CastShape(input, out var hit));
        Assert.Equal(0, hit.Body);
        Assert.Equal(0.2f, hit.Fraction);
        Assert.Equal(3, hit.SubKey);
        Assert.False(q.CastShape(new CastInput(1, Pose.Identity, V3.Down, Filter.Default), out _));
        Assert.False(q.CastShape(new CastInput(9, Pose.Identity, V3.Down, Filter.Default), out _));
        Free(w);
    }

    [Fact]
    public void DistanceRespectsMaxAndIgnore()
    {
        var w = With(dists: new[] { Dist(0, 0.5f), Dist(2, 0.1f), Dist(3, 3f) });
        var q = new UnityPhysicsQueries(w.CollisionWorld, shapes);
        Assert.True(q.Distance(new DistanceInput(2, Pose.Identity, 1f, Filter.Default, 2), out var hit));
        Assert.Equal(0, hit.Body);
        Assert.Equal(0.5f, hit.Distance);
        var any = new AnyCollector<DistanceHit>(1f);
        Assert.True(q.PointDistance(new PointInput(V3.Zero, 1f, Filter.Default), ref any));
        Assert.Equal(1, any.Count);
        Free(w);
    }

    [Fact]
    public void WheelGroundSkipsTriggersAndMeasuresFromTyre()
    {
        var w = With(rays: new[] { Ray(2, 0.1f, CollisionResponse.RaiseTriggerEvents), Ray(0, 0.5f, CollisionResponse.Collide, 2) });
        float* grip = stackalloc float[4] { 1f, 1f, 0.25f, 1f };
        var g = new UnityWheelGround(w, shapes) { SurfaceGrip = grip, SurfaceCount = 4 };
        var cast = new WheelCast { Origin = new V3(0f, 10f, 0f), Direction = V3.Down, Rotation = Q.Identity, Length = 1.5f, Radius = 0.5f, Filter = Filter.Default, Shape = WheelShapes.Ray, IgnoreBody = -1 };
        Assert.True(g.CastWheel(cast, out var hit));
        Assert.Equal(0, hit.Body);
        Assert.Equal(0.5f * 2f - 0.5f, hit.Distance);
        Assert.Equal(2u, hit.Surface);
        Assert.Equal(0.75f, hit.GripLoss);
        Assert.Equal(new V3(1f, 0f, 0f), hit.BodyVelocity);
        Free(w);
    }

    [Fact]
    public void WheelShapeCastUsesTable()
    {
        var w = With(casts: new[] { Cast(3, 0.25f) });
        var g = new UnityWheelGround(w, shapes);
        var cast = new WheelCast { Origin = V3.Zero, Direction = V3.Down, Rotation = Q.Identity, Length = 2f, Radius = 0.5f, Filter = Filter.Default, Shape = 2, IgnoreBody = -1 };
        Assert.True(g.CastWheel(cast, out var hit));
        Assert.Equal(3, hit.Body);
        Assert.Equal(0.5f, hit.Distance);
        Assert.Equal(V3.Zero, hit.BodyVelocity);
        Free(w);
    }

    [Fact]
    public void ImpulseSinkReachesDynamicBodiesOnly()
    {
        var sink = new UnityImpulseSink(world);
        sink.ApplyImpulse(1, new V3(0f, 2f, 0f), V3.Zero);
        sink.ApplyImpulse(3, new V3(5f, 5f, 5f), V3.Zero);
        Assert.Equal(new float3(0f, 2f, 0f), world.LinearVelocities[1]);
    }

    [Fact]
    public void TransformsCopyBothWaysWithoutAllocating()
    {
        var w = World.Create(64);
        int a = w.AddKinematic(w.Shapes.AddSphere(V3.Zero, 0.5f), Pose.Identity, Filter.Default);
        int b = w.AddKinematic(w.Shapes.AddSphere(V3.Zero, 0.5f), Pose.Identity, Filter.Default);
        var ids = stackalloc PyBody[2] { new PyBody { Id = b }, new PyBody { Id = a } };
        var t = stackalloc LocalTransform[2];
        t[0] = LocalTransform.FromPositionRotation(new float3(1f, 2f, 3f), quaternion.RotateY(0.5f));
        t[1] = LocalTransform.FromPositionRotation(new float3(4f, 5f, 6f), quaternion.identity);
        PyTransforms.CopyIn(w.Bodies.Ptr, ids, t, 2);
        long before = GC.GetAllocatedBytesForCurrentThread();
        PyTransforms.CopyIn(w.Bodies.Ptr, ids, t, 2);
        PyTransforms.CopyOut(w.Bodies.Ptr, ids, t, 2);
        Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        Assert.Equal(new V3(1f, 2f, 3f), w.BodyRef(b).Pose.pos);
        Assert.Equal(t[0].Rotation.value.y, w.BodyRef(b).Pose.rot.y);
        w.BodyRef(a).Pose.pos = new V3(7f, 8f, 9f);
        PyTransforms.CopyOut(w.Bodies.Ptr, ids, t, 2);
        Assert.Equal(new float3(7f, 8f, 9f), t[1].Position);
        Assert.Equal(1f, t[1].Scale);
        w.Dispose();
    }

    [Fact]
    public void QueriesDoNotAllocate()
    {
        var w = With(rays: new[] { Ray(0, 0.4f) }, casts: new[] { Cast(0, 0.2f) }, dists: new[] { Dist(0, 0.5f) });
        var q = new UnityPhysicsQueries(w.CollisionWorld, shapes);
        var ray = new RayInput(V3.Zero, V3.Down, Filter.Default);
        var cast = new CastInput(2, Pose.Identity, V3.Down, Filter.Default);
        var dist = new DistanceInput(2, Pose.Identity, 1f, Filter.Default);
        q.CastRay(ray, out _);
        q.CastShape(cast, out _);
        q.Distance(dist, out _);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
        {
            q.CastRay(ray, out _);
            q.CastShape(cast, out _);
            q.Distance(dist, out _);
        }
        Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        Free(w);
    }

    [Fact]
    public void WorldSingletonStepsThroughJob()
    {
        var pw = PyWorld.Create(64);
        int ball = pw.Value->AddDynamic(pw.Value->Shapes.AddSphere(V3.Zero, 0.5f), new Pose(Q.Identity, new V3(0f, 5f, 0f)), 1f, Filter.Default);
        global::Unity.Jobs.IJobExtensions.Schedule(new PyStepJob { World = pw.Value });
        Assert.True(pw.Value->BodyRef(ball).Pose.pos.y < 5f);
        Assert.Equal(1L, pw.Value->Tick);
        pw.Dispose();
        Assert.True(pw.Value == null);
    }
}
