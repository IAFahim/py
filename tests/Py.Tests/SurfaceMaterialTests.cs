using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SurfaceMaterialTests
{
    static Material CapacityMaterial(int index)
    {
        var m = Material.Default;
        int n = index == 2 ? 1 : index;
        m.Friction = n / 65536f;
        m.Restitution = (n & 255) / 255f;
        m.CustomTags = (byte)(n >> 8);
        return m;
    }

    static (RayHit Single, RayCastHit Batch) CapacityRay(in World world, int body, ushort material)
    {
        var filter = new Filter(1, 1);
        Assert.True(world.CastRay(new RayInput(new V3(0, 2, 0), new V3(0, -2, 0), filter), out var hit));
        Assert.Equal(body, hit.Body);
        Assert.Equal(material, hit.Material);
        var rays = stackalloc RayCastInput[3];
        var hits = stackalloc RayCastHit[3];
        for (int i = 0; i < 3; i++)
        {
            rays[i] = new RayCastInput { Origin = new V3(0, 2, 0), Direction = V3.Down,
                MaxDistance = 4f, Filter = filter, IgnoreBody = -1 };
            hits[i] = new RayCastHit { Body = -123 };
        }
        world.CastRays(rays, hits, 1, 1);
        Assert.Equal(-123, hits[0].Body);
        Assert.Equal(-123, hits[2].Body);
        Assert.Equal(body, hits[1].Body);
        Assert.Equal(material, hits[1].Material);
        return (hit, hits[1]);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void MaterialIdExhaustionRejectsBeforeChangingStorage(bool spare, bool duplicate)
    {
        const int full = ushort.MaxValue + 1;
        var world = World.Create(64);
        try
        {
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
            var filter = new Filter(1, 1);
            int body = world.AddStatic(sphere, Pose.Identity, filter);
            Assert.False(world.TrySetCollider(body, sphere, ushort.MaxValue, filter));
            world.UpdateBroadphase();
            CapacityRay(world, body, 0);
            Assert.Equal(Material.Default, world.Materials[0]);

            for (int i = 1; i < full; i++)
            {
                var material = CapacityMaterial(i);
                ushort id = world.AddMaterial(material);
                if (id != i || world.Materials.Length != i + 1 || !world.Materials[id].Equals(material))
                    Assert.Fail($"Valid material registration failed at {i}: id {id}, length {world.Materials.Length}.");
            }
            Assert.Equal(world.Materials[1], world.Materials[2]);
            Assert.Equal(CapacityMaterial(ushort.MaxValue), world.Materials[ushort.MaxValue]);
            if (spare) world.Materials.Reserve(full + 1);
            if (spare) Assert.True(world.Materials.Capacity > full);
            else Assert.Equal(full, world.Materials.Capacity);
            Assert.True(world.TrySetCollider(body, sphere, ushort.MaxValue, filter));
            world.UpdateBroadphase();
            var before = CapacityRay(world, body, ushort.MaxValue);
            world.SetMaterialPair(ushort.MaxValue, 0, 0.125f, 0.375f);

            var request = duplicate ? world.Materials[1] : Material.Default;
            if (!duplicate)
            {
                request.Friction = 0.1234567f;
                request.Restitution = 0.54321f;
                request.CustomTags = 247;
                Assert.DoesNotContain(request, world.Materials.AsSpan().ToArray());
            }
            var initial = world.Materials.AsSpan().ToArray();
            int capacity = world.Materials.Capacity;
            nint pointer = (nint)world.Materials.Ptr;
            for (int i = 0; i < 2; i++)
            {
                Assert.Throws<InvalidOperationException>(() => { _ = world.AddMaterial(request); });
                Assert.Equal(full, world.Materials.Length);
                Assert.Equal(capacity, world.Materials.Capacity);
                Assert.Equal(pointer, (nint)world.Materials.Ptr);
                Assert.True(world.Materials.AsSpan().SequenceEqual(initial));
                Assert.True(world.TryGetMaterialPair(0, ushort.MaxValue, out float friction, out float restitution));
                Assert.Equal(0.125f, friction);
                Assert.Equal(0.375f, restitution);
                Assert.True(world.TryGetMaterialPair(ushort.MaxValue, 0, out friction, out restitution));
                Assert.Equal(0.125f, friction);
                Assert.Equal(0.375f, restitution);
                var after = CapacityRay(world, body, ushort.MaxValue);
                Assert.Equal(before.Single, after.Single);
                Assert.Equal(before.Batch, after.Batch);
            }
        }
        finally
        {
            world.Dispose();
        }
    }

    static int Terrain(ref World world, ushort first, ushort second)
    {
        ReadOnlySpan<V3> vertices = [new(-12, 0, -12), new(-12, 0, 12), new(12, 0, -12), new(12, 0, 12)];
        return world.Shapes.AddMesh(vertices, [0, 1, 2, 2, 1, 3], [first, second]);
    }

    static int HeightTerrain(ref World world, ushort first, ushort second) =>
        world.Shapes.AddHeightfield([0, 0, 0, 0, 0, 0], 2, 3, new V3(24, 1, 12), [first, second]);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TwoSurfacesOfTheSameRampHaveDifferentGrip(bool heightfield)
    {
        var world = World.Create();
        try
        {
            var surface = Material.Default;
            surface.Friction = 0f;
            ushort ice = world.AddMaterial(surface);
            surface.Friction = 1f;
            ushort grass = world.AddMaterial(surface);
            int terrain = heightfield ? HeightTerrain(ref world, ice, grass) : Terrain(ref world, ice, grass);
            var rotation = M.EulerXyz(new V3(0f, 0f, 0.24f));
            var ramp = new Pose(rotation, V3.Zero);
            var terrainPose = heightfield ? new Pose(rotation, ramp.Apply(new V3(-12, 0, -12))) : ramp;
            world.AddStatic(terrain, terrainPose, Filter.Default, grass);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
            int slider = world.AddDynamic(box, new Pose(rotation, ramp.Apply(new V3(0, 0.4f, -6))), 1f, Filter.Default, grass);
            int grip = world.AddDynamic(box, new Pose(rotation, ramp.Apply(new V3(0, 0.4f, 6))), 1f, Filter.Default, grass);
            for (int i = 0; i < 100; i++) world.Step();
            var slid = ramp.InverseApply(world.BodyRef(slider).Pose.pos);
            var held = ramp.InverseApply(world.BodyRef(grip).Pose.pos);
            Assert.InRange(slid.x, -5f, -1f);
            Assert.InRange(held.x, -0.08f, 0.08f);
            Assert.InRange(slid.y, 0.32f, 0.48f);
            world.SetMaterialPair(grass, grass, 0f, 0f);
            world.Wake(grip);
            for (int i = 0; i < 72; i++) world.Step();
            Assert.InRange(ramp.InverseApply(world.BodyRef(grip).Pose.pos).x, -3f, -0.7f);
        }
        finally
        {
            world.Dispose();
        }
    }

    static int PaintedFloor(ref World world, ShapeType shapeType, ushort material, out Pose pose)
    {
        pose = Pose.Identity;
        if (shapeType == ShapeType.Heightfield)
        {
            pose.pos = new V3(-12, 0, -12);
            return HeightTerrain(ref world, material, 0);
        }
        if (shapeType == ShapeType.Compound)
        {
            int box = world.Shapes.AddBox(new V3(0, -0.25f, 0), new V3(10, 0.25f, 5), Q.Identity);
            return world.Shapes.AddCompound(
                [new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(0, 0, -6)) },
                 new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(0, 0, 6)) }], [material, 0]);
        }
        return Terrain(ref world, material, 0);
    }

    [Theory]
    [InlineData(ShapeType.Mesh, false)]
    [InlineData(ShapeType.Mesh, true)]
    [InlineData(ShapeType.Heightfield, false)]
    [InlineData(ShapeType.Heightfield, true)]
    [InlineData(ShapeType.Compound, false)]
    [InlineData(ShapeType.Compound, true)]
    public void RestitutionOverrideBeatsCombineForEitherBodyOrder(ShapeType shapeType, bool reverse)
    {
        var world = World.Create();
        try
        {
            world.Gravity = V3.Zero;
            ushort ballMaterial = world.AddMaterial(Material.Default);
            ushort floorMaterial = world.AddMaterial(Material.Default);
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int floor = PaintedFloor(ref world, shapeType, floorMaterial, out var floorPose);
            Assert.Equal(floorMaterial, world.Shapes.HitMaterial(floor, 0, 0));
            var pose = new Pose(Q.Identity, new V3(0, 0.7f, -6));
            int body;
            if (reverse)
            {
                body = world.AddDynamic(sphere, pose, 1f, Filter.Default, ballMaterial);
                world.AddStatic(floor, floorPose, Filter.Default);
            }
            else
            {
                world.AddStatic(floor, floorPose, Filter.Default);
                body = world.AddDynamic(sphere, pose, 1f, Filter.Default, ballMaterial);
            }
            world.MotionRef(body).Linear = new V3(0, -8, 0);
            var initial = new byte[world.SnapshotSize];
            fixed (byte* snapshot = initial)
            {
                world.Capture(snapshot);
                float defaultPeak = 0f;
                for (int i = 0; i < 8; i++)
                {
                    world.Step();
                    defaultPeak = MathF.Max(defaultPeak, world.MotionRef(body).Linear.y);
                }
                Assert.InRange(defaultPeak, 0f, 0.1f);
                world.Restore(snapshot);
                world.SetMaterialPair(ballMaterial, floorMaterial, 0.2f, 0.75f);
                Assert.True(world.TryGetMaterialPair(floorMaterial, ballMaterial, out float friction, out float restitution));
                Assert.Equal(0.2f, friction);
                Assert.Equal(0.75f, restitution);
                float overridePeak = 0f;
                for (int i = 0; i < 8; i++)
                {
                    world.Step();
                    overridePeak = MathF.Max(overridePeak, world.MotionRef(body).Linear.y);
                }
                Assert.InRange(overridePeak, 5.5f, 6.5f);
            }
        }
        finally
        {
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(ShapeType.Mesh)]
    [InlineData(ShapeType.Heightfield)]
    [InlineData(ShapeType.Compound)]
    public void RaysCastsAndDistancesUseTheWinningSurfaceAndInheritZero(ShapeType shapeType)
    {
        var world = World.Create();
        var history = PoseHistory.Create(4, 4);
        var found = new Buf<RayHit>(4);
        try
        {
            ushort bodyMaterial = world.AddMaterial(Material.Default);
            ushort triangleMaterial = world.AddMaterial(Material.Default);
            int shape = PaintedFloor(ref world, shapeType, triangleMaterial, out var pose);
            int body = world.AddStatic(shape, pose, Filter.Default, bodyMaterial);
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.25f);
            world.UpdateBroadphase();
            Assert.True(history.Track(body));
            history.Record(world);
            var rays = stackalloc RayCastInput[8];
            var rayHits = stackalloc RayCastHit[8];
            var lagInputs = stackalloc RayInput[8];
            var lagHits = stackalloc RayHit[8];
            for (int i = 0; i < 8; i++)
            {
                var start = new V3(0, 3, (i & 1) == 0 ? -6 : 6);
                var ray = new RayInput(start, start - V3.Up * 5f, Filter.Default);
                ushort material = (i & 1) == 0 ? triangleMaterial : bodyMaterial;
                Assert.True(world.CastRay(ray, out var hit));
                Assert.Equal(shapeType == ShapeType.Heightfield ? (i & 1) * 2 : i & 1, hit.SubKey);
                Assert.Equal(material, hit.Material);
                found.Clear();
                var all = new AllCollector<RayHit>(1f, found);
                Assert.True(world.CastRay(ray, ref all));
                Assert.Equal(material, all.Hits[0].Material);
                Assert.True(history.CastRay(world, 0, 0f, ray, out hit));
                Assert.Equal(material, hit.Material);
                var cast = new CastInput(sphere, new Pose(Q.Identity, start), -V3.Up * 5f, Filter.Default);
                Assert.True(world.CastShape(cast, out var castHit));
                Assert.Equal(material, castHit.Material);
                var closest = new ClosestCollector<CastHit>(1f);
                Assert.True(history.CastShape(world, 0, 0f, cast, ref closest));
                Assert.Equal(material, closest.Hit.Material);
                Assert.True(world.PointDistance(new PointInput(start, 4f, Filter.Default), out var point));
                Assert.Equal(material, point.Material);
                Assert.True(world.Distance(new DistanceInput(sphere, cast.Start, 4f, Filter.Default), out var distance));
                Assert.Equal(material, distance.Material);
                rays[i] = new RayCastInput { Origin = start, Direction = -V3.Up, MaxDistance = 5f, Filter = Filter.Default, IgnoreBody = -1 };
                lagInputs[i] = ray;
            }
            world.CastRays(rays, rayHits, 0, 8);
            Assert.Equal(8, history.CastRays(world, 0, 0f, lagInputs, lagHits, 8));
            for (int i = 0; i < 8; i++)
            {
                ushort material = (i & 1) == 0 ? triangleMaterial : bodyMaterial;
                Assert.Equal(body, rayHits[i].Body);
                Assert.Equal(material, rayHits[i].Material);
                Assert.Equal(material, lagHits[i].Material);
            }
        }
        finally
        {
            found.Dispose();
            history.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void HeightfieldCellsFollowRowsAndBothTrianglesShareTheCellMaterial()
    {
        using var store = ShapeStore.Create();
        int plain = store.AddHeightfield(new float[12], 4, 3, new V3(1f));
        int painted = store.AddHeightfield(new float[12], 4, 3, new V3(1f), [1, 2, 0, 3, 4, 5]);
        int second = store.AddHeightfield(new float[4], 2, 2, new V3(1f), [6]);
        int zero = store.AddHeightfield(new float[4], 2, 2, new V3(1f), [0]);
        ushort[] materials = [1, 2, 9, 3, 4, 5];
        for (int i = 0; i < materials.Length; i++)
        {
            Assert.Equal(materials[i], store.HitMaterial(painted, i * 2, 9));
            Assert.Equal(materials[i], store.HitMaterial(painted, i * 2 + 1, 9));
        }
        Assert.Equal((ushort)6, store.HitMaterial(second, 1, 9));
        Assert.Equal((ushort)9, store.HitMaterial(plain, 0, 9));
        Assert.Equal((ushort)9, store.HitMaterial(zero, 0, 9));
        Assert.Equal((ushort)9, store.HitMaterial(painted, -1, 9));
        Assert.Equal((ushort)9, store.HitMaterial(painted, 12, 9));
    }

    [Fact]
    public void MeshContactsClusterSeparatelyAcrossACellMaterialBoundary()
    {
        var world = World.Create();
        var manifolds = default(Buf<Manifold>);
        var scratch = default(Buf<V3>);
        try
        {
            ushort ice = world.AddMaterial(Material.Default);
            ushort grass = world.AddMaterial(Material.Default);
            int terrain = world.Shapes.AddHeightfield([0, 0, 0, 0, 0, 0], 3, 2, new V3(1f), [ice, grass]);
            int mesh = world.Shapes.AddMesh([new(0.1f, 0, 0.1f), new(1.9f, 0, 0.1f), new(1.0f, 0, 0.9f)], [0, 1, 2]);
            Contacts.MeshPair(world.Shapes, terrain, Pose.Identity, mesh, Pose.Identity, 0.01f, ref manifolds, ref scratch);
            Assert.Equal(2, manifolds.Length);
            Assert.Equal(ice, world.Shapes.HitMaterial(terrain, manifolds[0].KeyA, 0));
            Assert.Equal(grass, world.Shapes.HitMaterial(terrain, manifolds[1].KeyA, 0));
        }
        finally
        {
            manifolds.Dispose();
            scratch.Dispose();
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundMetalChildBouncesWhileTheWoodChildInherits(bool reverse)
    {
        var world = World.Create();
        try
        {
            world.Gravity = V3.Zero;
            ushort wood = world.AddMaterial(Material.Default);
            var elastic = Material.Default;
            elastic.Restitution = 0.75f;
            elastic.RestitutionCombine = CombinePolicy.Maximum;
            ushort metal = world.AddMaterial(elastic);
            int box = world.Shapes.AddBox(new V3(0, -0.5f, 0), new V3(1, 0.5f, 1), Q.Identity);
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
            ChildShape[] children =
            [
                new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(-2, 0, 0)) },
                new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(2, 0, 0)) }
            ];
            int plain = world.Shapes.AddCompound(children);
            int compound = world.Shapes.AddCompound(children, [0, metal]);
            int zero = world.Shapes.AddCompound(children, [0, 0]);
            Assert.Equal(wood, world.Shapes.HitMaterial(plain, 1, wood));
            Assert.Equal(wood, world.Shapes.HitMaterial(zero, 1, wood));
            Assert.Equal(wood, world.Shapes.HitMaterial(compound, 2, wood));
            if (!reverse) world.AddStatic(compound, Pose.Identity, Filter.Default, wood);
            int left = world.AddDynamic(sphere, new Pose(Q.Identity, new V3(-2, 0.7f, 0)), 1f, Filter.Default, wood);
            int right = world.AddDynamic(sphere, new Pose(Q.Identity, new V3(2, 0.7f, 0)), 1f, Filter.Default, wood);
            if (reverse) world.AddStatic(compound, Pose.Identity, Filter.Default, wood);
            world.MotionRef(left).Linear = world.MotionRef(right).Linear = new V3(0, -8, 0);
            for (int i = 0; i < 8; i++) world.Step();
            Assert.InRange(world.MotionRef(left).Linear.y, -0.1f, 0.1f);
            Assert.InRange(world.MotionRef(right).Linear.y, 5.5f, 6.5f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void PaintedHeightfieldAndCompoundsReplayAcrossWorkersWithoutAllocating()
    {
        var world = World.Create(256);
        try
        {
            ushort ice = world.AddMaterial(Material.Default);
            ushort grass = world.AddMaterial(Material.Default);
            int floor = HeightTerrain(ref world, ice, grass);
            world.AddStatic(floor, new Pose(Q.Identity, new V3(-12, 0, -12)), Filter.Default);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int compound = world.Shapes.AddCompound([new ChildShape { Shape = box, Local = Pose.Identity }], [grass]);
            world.SetMaterialPair(ice, grass, 0.05f, 0.1f);
            for (int i = 0; i < 128; i++)
            {
                int body = world.AddDynamic(i % 2 == 0 ? box : compound,
                    new Pose(Q.Identity, new V3(i % 16 - 8, 0.22f, i / 16 - 4)), 1f, Filter.Default);
                world.MotionRef(body).Linear = new V3(0.5f, 0, 0);
            }
            world.Step(4);
            var snapshot = new byte[world.SnapshotSize];
            var digests = new ulong[24];
            fixed (byte* saved = snapshot)
            {
                world.Capture(saved, 4);
                for (int i = 0; i < digests.Length; i++)
                {
                    world.Step(1);
                    digests[i] = world.Digest();
                }
                world.Restore(saved, 4);
                for (int i = 0; i < digests.Length; i++)
                {
                    world.Step(4);
                    Assert.Equal(digests[i], world.Digest(4));
                }
                foreach (int workers in new[] { 1, 4 })
                {
                    world.Restore(saved, workers);
                    for (int i = 0; i < digests.Length; i++) world.Step(workers);
                    var ray = new RayInput(new V3(0, 2, -10), new V3(0, -2, -10), Filter.Default);
                    world.CastRay(ray, out _);
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    for (int i = 0; i < digests.Length; i++)
                    {
                        world.Step(workers);
                        world.CastRay(ray, out _);
                    }
                    Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
                }
            }
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void SortedPairsRoundTripAndReplayAcrossWorkerCountsWithoutAllocating()
    {
        var world = World.Create(80);
        try
        {
            ushort ice = world.AddMaterial(Material.Default);
            ushort rubber = world.AddMaterial(Material.Default);
            int terrain = Terrain(ref world, ice, ice);
            world.AddStatic(terrain, Pose.Identity, Filter.Default);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            for (int i = 0; i < 64; i++)
                world.AddDynamic(box, new Pose(Q.Identity, new V3(i % 8 - 4, 0.28f, i / 8 - 4)), 1f, Filter.Default, rubber);
            world.Step(4);
            var empty = new byte[world.SnapshotSize];
            fixed (byte* emptyImage = empty)
            {
                world.Capture(emptyImage);
                ulong emptyDigest = world.Digest();
                world.SetMaterialPair(rubber, rubber, 0.4f, 0.1f);
                world.SetMaterialPair(rubber, ice, 0.2f, 0.3f);
                world.SetMaterialPair(0, rubber, 0.5f, 0.6f);
                ulong start = world.Digest();
                Assert.NotEqual(emptyDigest, start);
                Assert.Equal(empty.Length + 64, world.SnapshotSize);
                var image = new byte[world.SnapshotSize];
                fixed (byte* saved = image)
                {
                    world.Capture(saved, 4);
                    world.Restore(emptyImage);
                    world.SetMaterialPair(rubber, 0, 0.5f, 0.6f);
                    world.SetMaterialPair(ice, rubber, 0.2f, 0.3f);
                    world.SetMaterialPair(rubber, rubber, 0.4f, 0.1f);
                    Assert.Equal(start, world.Digest());
                    Assert.True(world.RemoveMaterialPair(ice, rubber));
                    Assert.False(world.RemoveMaterialPair(rubber, ice));
                    world.SetMaterialPair(rubber, 0, 0.8f, 0f);
                    world.Restore(saved);
                    Assert.Equal(start, world.Digest(4));
                    Assert.True(world.TryGetMaterialPair(rubber, 0, out float friction, out _));
                    Assert.Equal(0.5f, friction);
                    for (int i = 0; i < 24; i++) world.Step(1);
                    ulong result = world.Digest();
                    world.Restore(saved, 4);
                    for (int i = 0; i < 24; i++) world.Step(4);
                    Assert.Equal(result, world.Digest(4));
                    world.Restore(saved);
                    for (int i = 0; i < 32; i++) world.Step(1);
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    for (int i = 0; i < 32; i++)
                    {
                        world.SetMaterialPair(ice, rubber, 0.2f, 0.3f);
                        world.TryGetMaterialPair(rubber, ice, out _, out _);
                        world.Step(1);
                        world.Digest();
                    }
                    Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
                }
                world.Restore(emptyImage, 4);
                Assert.False(world.TryGetMaterialPair(ice, rubber, out _, out _));
                Assert.Equal(empty.Length, world.SnapshotSize);
                Assert.Equal(emptyDigest, world.Digest());
            }
        }
        finally
        {
            world.Dispose();
        }
    }
}
