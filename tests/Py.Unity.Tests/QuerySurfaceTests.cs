using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Xunit;
using UAabb = Unity.Physics.Aabb;
using UCollider = Unity.Physics.Collider;
using URayHit = Unity.Physics.RaycastHit;
using UCastHit = Unity.Physics.ColliderCastHit;
using UDistanceHit = Unity.Physics.DistanceHit;

namespace Py.Unity.Tests;

public unsafe class QuerySurfaceTests : IDisposable
{
    readonly PhysicsWorld world;
    readonly NativeArray<BlobAssetReference<UCollider>> shapes;
    readonly BlobAssetReference<UCollider> open;
    readonly BlobAssetReference<UCollider> layer2;
    readonly BlobAssetReference<UCollider> ball;
    NativeList<int> overlaps;

    public QuerySurfaceTests()
    {
        world = new PhysicsWorld(2, 2, 0);
        open = BlobAssetReference<UCollider>.Create(new UCollider { Filter = CollisionFilter.Default, Size = new float3(1f, 1f, 1f) });
        layer2 = BlobAssetReference<UCollider>.Create(new UCollider { Filter = new CollisionFilter { BelongsTo = 2u, CollidesWith = 2u }, Size = new float3(1f, 1f, 1f) });
        ball = SphereCollider.Create(new SphereGeometry { Center = float3.zero, Radius = 0.5f });
        var bodies = world.Bodies;
        bodies[0] = Body(open, new float3(0f, 0f, 0f));
        bodies[1] = Body(layer2, new float3(0.5f, 0f, 0f));
        bodies[2] = Body(open, new float3(0f, -1f, 0f));
        bodies[3] = Body(open, new float3(30f, 0f, 0f));
        shapes = new NativeArray<BlobAssetReference<UCollider>>(2, Allocator.Persistent);
        shapes[1] = ball;
        overlaps = new NativeList<int>(4, Allocator.Persistent);
    }

    static RigidBody Body(BlobAssetReference<UCollider> c, float3 pos) => new RigidBody { Collider = c, WorldFromBody = new RigidTransform(quaternion.identity, pos), Scale = 1f };

    public void Dispose()
    {
        world.Dispose();
        shapes.Dispose();
        open.Dispose();
        layer2.Dispose();
        ball.Dispose();
        overlaps.Dispose();
    }

    static int CastAll<Q>(ref Q q, ref Buf<CastHit> hits, in CastInput input) where Q : struct, IQueries
    {
        var c = new AllCollector<CastHit>(1f, hits);
        q.CastShape(input, ref c);
        hits = c.Hits;
        return hits.Length;
    }

    static int RayAll<Q>(ref Q q, ref Buf<RayHit> hits, in RayInput input) where Q : struct, IQueries
    {
        var c = new AllCollector<RayHit>(1f, hits);
        q.CastRay(input, ref c);
        hits = c.Hits;
        return hits.Length;
    }

    static int DistanceAll<Q>(ref Q q, ref Buf<DistanceHit> hits, in DistanceInput input) where Q : struct, IQueries
    {
        var c = new AllCollector<DistanceHit>(input.MaxDistance, hits);
        q.Distance(input, ref c);
        hits = c.Hits;
        return hits.Length;
    }

    static int Gather<Q>(ref Q q, ref Buf<int> bodies, in Py.Aabb box, in Filter filter) where Q : struct, IQueries
    {
        var c = new BodyListCollector(bodies);
        q.OverlapAabb(box, filter, ref c);
        bodies = c.Bodies;
        return bodies.Length;
    }

    struct FirstOnly : IBodyCollector
    {
        public int Seen;
        public bool Add(int body)
        {
            Seen++;
            return false;
        }
    }

    [Fact]
    public void MappedTypesShareLayout()
    {
        Assert.Equal(0, PyPhysicsLayout.Check());
        Assert.Equal(sizeof(Filter), sizeof(CollisionFilter));
        Assert.Equal(sizeof(Py.Aabb), sizeof(UAabb));
        Assert.Equal(sizeof(UAabb) + sizeof(CollisionFilter), sizeof(OverlapAabbInput));
    }

    [Fact]
    public void InputsMapWithTheirBits()
    {
        var box = new Py.Aabb(new V3(-1.5f, 1e-7f, 2f), new V3(3f, float.MaxValue, -0f));
        var u = box.ToUnity();
        Assert.Equal(BitConverter.SingleToInt32Bits(box.min.y), BitConverter.SingleToInt32Bits(u.Min.y));
        Assert.Equal(BitConverter.SingleToInt32Bits(box.max.z), BitConverter.SingleToInt32Bits(u.Max.z));
        Assert.Equal(box.max, u.ToPy().max);
        var filter = new Filter(5u, 9u, -3);
        var o = PyPhysics.ToUnity(box, filter);
        Assert.Equal(u.Min, o.Aabb.Min);
        Assert.Equal(filter.ToUnity(), o.Filter);
        var point = new PointInput(new V3(1f, -2f, 3.5f), 0.25f, filter, 4);
        var p = PyPhysics.ToUnity(point);
        Assert.Equal(new float3(1f, -2f, 3.5f), p.Position);
        Assert.Equal(0.25f, p.MaxDistance);
        Assert.Equal(filter.ToUnity(), p.Filter);
        var ray = new RayInput(new V3(1f, 2f, 3f), new V3(-4f, 5f, -6f), filter);
        var r = PyPhysics.ToUnity(ray);
        Assert.Equal(new float3(1f, 2f, 3f), r.Start);
        Assert.Equal(new float3(-4f, 5f, -6f), r.End);
        Assert.Equal(filter.ToUnity(), r.Filter);
    }

    [Fact]
    public void OverlapGathersStaticsThenDynamicsThroughTheFilter()
    {
        var q = new UnityPhysicsQueries(world.CollisionWorld, shapes, overlaps);
        var bodies = new Buf<int>(8);
        var box = new Py.Aabb(new V3(-1f, -2f, -1f), new V3(1f, 1f, 1f));
        Assert.Equal(2, Gather(ref q, ref bodies, box, new Filter(1u, 1u)));
        Assert.Equal(2, bodies[0]);
        Assert.Equal(0, bodies[1]);
        Assert.Equal(3, Gather(ref q, ref bodies, box, Filter.Default));
        Assert.Equal(new[] { 2, 0, 1 }, new[] { bodies[0], bodies[1], bodies[2] });
        var first = new FirstOnly();
        q.OverlapAabb(box, Filter.Default, ref first);
        Assert.Equal(1, first.Seen);
        var none = new UnityPhysicsQueries(world.CollisionWorld, shapes);
        Assert.Equal(0, Gather(ref none, ref bodies, box, Filter.Default));
        bodies.Dispose();
    }

    [Fact]
    public void BodyFactsComeFromTheCollisionWorld()
    {
        var q = new UnityPhysicsQueries(world.CollisionWorld, shapes, overlaps);
        Assert.True(q.IsDynamic(0));
        Assert.True(q.IsDynamic(1));
        Assert.False(q.IsDynamic(2));
        Assert.False(q.IsDynamic(-1));
        var b = q.BodyBounds(3);
        Assert.Equal(new V3(29.5f, -0.5f, -0.5f), b.min);
        Assert.Equal(new V3(30.5f, 0.5f, 0.5f), b.max);
    }

    [Fact]
    public void CharacterStyleQueriesRunOnBothBackends()
    {
        var py = World.Create(16);
        int ground = py.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(5f, 0.5f, 5f), Q.Identity);
        int sphere = py.Shapes.AddSphere(V3.Zero, 0.5f);
        py.AddStatic(ground, Pose.Identity, Filter.Default);
        int self = py.AddKinematic(sphere, new Pose(Q.Identity, new V3(0f, 2f, 0f)), Filter.Default);
        py.UpdateBroadphase();
        var w = world;
        w.CollisionWorld.PlantedCasts = new NativeArray<UCastHit>(new[]
        {
            new UCastHit { RigidBodyIndex = 2, Fraction = 0.25f, Position = new float3(0f, 0f, 0f), SurfaceNormal = new float3(0f, 1f, 0f), ColliderKey = ColliderKey.Of(0u) },
            new UCastHit { RigidBodyIndex = 0, Fraction = 0.5f, Position = new float3(0f, 1f, 0f), SurfaceNormal = new float3(0f, 1f, 0f), ColliderKey = ColliderKey.Of(0u) }
        }, Allocator.Temp);
        w.CollisionWorld.PlantedRays = new NativeArray<URayHit>(new[] { new URayHit { RigidBodyIndex = 2, Fraction = 0.5f, SurfaceNormal = new float3(0f, 1f, 0f) } }, Allocator.Temp);
        w.CollisionWorld.PlantedDistances = new NativeArray<UDistanceHit>(new[] { new UDistanceHit { RigidBodyIndex = 2, Fraction = 0.3f, SurfaceNormal = new float3(0f, 1f, 0f) } }, Allocator.Temp);
        var u = new UnityPhysicsQueries(w.CollisionWorld, shapes, overlaps);
        var casts = new Buf<CastHit>(8);
        var rays = new Buf<RayHit>(8);
        var dists = new Buf<DistanceHit>(8);
        var cast = new CastInput(sphere, new Pose(Q.Identity, new V3(0f, 2f, 0f)), new V3(0f, -4f, 0f), Filter.Default, self);
        var ray = new RayInput(new V3(0f, 2f, 0f), new V3(0f, -2f, 0f), Filter.Default, self);
        var dist = new DistanceInput(sphere, new Pose(Q.Identity, new V3(0f, 0.8f, 0f)), 1f, Filter.Default, self);

        Assert.Equal(1, CastAll(ref py, ref casts, cast));
        Assert.Equal(ground, casts[0].Body);
        Assert.Equal(0.375f, casts[0].Fraction, 4);
        Assert.Equal(1, RayAll(ref py, ref rays, ray));
        Assert.Equal(0.5f, rays[0].Fraction, 5);
        Assert.Equal(1, DistanceAll(ref py, ref dists, dist));
        Assert.Equal(0.3f, dists[0].Distance, 4);

        Assert.Equal(2, CastAll(ref u, ref casts, cast));
        Assert.Equal(0.25f, casts[0].Fraction);
        Assert.Equal(1, RayAll(ref u, ref rays, ray));
        Assert.Equal(2, rays[0].Body);
        Assert.Equal(1, DistanceAll(ref u, ref dists, dist));
        Assert.Equal(0.3f, dists[0].Distance);

        var pyBodies = new Buf<int>(8);
        Assert.Equal(2, Gather(ref py, ref pyBodies, new Py.Aabb(new V3(-1f, -1f, -1f), new V3(1f, 3f, 1f)), Filter.Default));

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 50; i++)
        {
            CastAll(ref u, ref casts, cast);
            RayAll(ref u, ref rays, ray);
            DistanceAll(ref u, ref dists, dist);
            Gather(ref u, ref pyBodies, new Py.Aabb(new V3(-1f, -2f, -1f), new V3(1f, 1f, 1f)), Filter.Default);
            u.IsDynamic(i & 3);
        }
        Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());

        casts.Dispose();
        rays.Dispose();
        dists.Dispose();
        pyBodies.Dispose();
        w.CollisionWorld.PlantedCasts.Dispose();
        w.CollisionWorld.PlantedRays.Dispose();
        w.CollisionWorld.PlantedDistances.Dispose();
        py.Dispose();
    }
}
