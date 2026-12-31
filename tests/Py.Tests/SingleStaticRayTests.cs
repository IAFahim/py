using Xunit;

namespace Py.Tests;

public unsafe class SingleStaticRayTests
{
    static readonly Filter Ground = new Filter(1, 1);

    static void Same(V3 expected, V3 actual)
    {
        Assert.Equal(BitConverter.SingleToInt32Bits(expected.x), BitConverter.SingleToInt32Bits(actual.x));
        Assert.Equal(BitConverter.SingleToInt32Bits(expected.y), BitConverter.SingleToInt32Bits(actual.y));
        Assert.Equal(BitConverter.SingleToInt32Bits(expected.z), BitConverter.SingleToInt32Bits(actual.z));
    }

    static void Same(in RayCastHit expected, in RayCastHit actual)
    {
        Assert.Equal(expected.Body, actual.Body);
        Assert.Equal(expected.SubKey, actual.SubKey);
        Assert.Equal(expected.Material, actual.Material);
        Assert.Equal(BitConverter.SingleToInt32Bits(expected.Distance), BitConverter.SingleToInt32Bits(actual.Distance));
        Same(expected.Point, actual.Point);
        Same(expected.Normal, actual.Normal);
        Same(expected.PointVelocity, actual.PointVelocity);
    }

    static int Compare(in World world, RayCastInput* inputs, int count)
    {
        RayCastHit* hits = stackalloc RayCastHit[count + 2];
        hits[0].Body = hits[count + 1].Body = 12345;
        world.CastRays(inputs, hits, 1, count);
        Assert.Equal(12345, hits[0].Body);
        Assert.Equal(12345, hits[count + 1].Body);
        var plain = world;
        plain.DynamicTree.Layered = false;
        int found = 0;
        for (int i = 1; i <= count; i++)
        {
            RayCastHit single;
            plain.CastRays(inputs + i, &single, 0, 1);
            if (single.Body >= 0) found++;
            Same(single, hits[i]);
        }
        return found;
    }

    [Theory]
    [InlineData(ShapeType.Box)]
    [InlineData(ShapeType.Sphere)]
    [InlineData(ShapeType.Capsule)]
    [InlineData(ShapeType.Cylinder)]
    [InlineData(ShapeType.Triangle)]
    public void FilteredStaticBatchesMatchIndividualTreeSweepsBitForBit(ShapeType kind)
    {
        var world = World.Create(64);
        try
        {
            var rng = new FuzzRng(87236);
            int shape = kind switch
            {
                ShapeType.Sphere => world.Shapes.AddSphere(default, 1f),
                ShapeType.Capsule => world.Shapes.AddCapsule(V3.Down, V3.Up, 0.7f),
                ShapeType.Cylinder => world.Shapes.AddCylinder(default, rng.Rot(), 1f, 1f),
                ShapeType.Triangle => world.Shapes.AddTriangle(-V3.Right, V3.Right, V3.Forward),
                _ => world.Shapes.AddBox(default, new V3(1f), rng.Rot())
            };
            ushort solid = world.AddMaterial(new Material { Response = CollisionResponse.CollideRaiseEvents });
            ushort trigger = world.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents });
            var pose = new Pose(rng.Rot(), new V3(4f, 2f, -8f));
            int target = world.AddStatic(shape, pose, Ground, solid);
            world.AddStatic(shape, pose, Ground, trigger);
            world.AddStatic(shape, pose, new Filter(2, 2));
            int hidden = world.AddStatic(shape, pose, Ground);
            world.BodyRef(hidden).Mode = Modes.NoQuery;
            world.DynamicTree.Layered = true;
            for (int i = 0; i < 40; i++) world.AddDynamic(shape, pose, 1f, new Filter(2, uint.MaxValue));
            world.UpdateBroadphase();
            Assert.True(world.LayeredRaysReady);
            const int n = 257;
            RayCastInput* inputs = stackalloc RayCastInput[n + 1];
            for (int i = 1; i <= n; i++)
            {
                var origin = pose.pos + rng.InBox(4f);
                inputs[i] = new RayCastInput
                {
                    Origin = origin,
                    Direction = i % 4 == 0 ? new V3(-0f, -1f, 0f) : pose.pos - origin + rng.InBox(0.3f),
                    MaxDistance = rng.R(0f, 2f), Filter = Ground, IgnoreBody = i % 7 == 0 ? target : -1
                };
            }
            Assert.InRange(Compare(world, inputs, n), 1, n - 1);
            inputs[n].Filter = new Filter(2, 2);
            Compare(world, inputs, n);
            inputs[n].Filter = Ground;
            world.BodyRef(hidden).Mode = 0;
            Compare(world, inputs, n);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(ShapeType.Box, true)]
    [InlineData(ShapeType.Mesh, false)]
    [InlineData(ShapeType.Heightfield, true)]
    public void SingleStaticAndMovingBodiesMatchTreeAcrossBlocks(ShapeType type, bool layered)
    {
        var world = World.Create(16);
        try
        {
            world.DynamicTree.Layered = layered;
            int box = world.Shapes.AddBox(default, new V3(0.25f), Q.Identity);
            int shape = type switch
            {
                ShapeType.Mesh => world.Shapes.AddMesh(new[] { V3.Zero, 2f * V3.Right, 2f * V3.Forward, new V3(2f, 0f, 2f) },
                    new[] { 0, 2, 1, 1, 2, 3 }),
                ShapeType.Heightfield => world.Shapes.AddHeightfield(new float[9], 3, 3, new V3(1f)),
                _ => world.Shapes.AddBox(new V3(1f, -0.25f, 1f), new V3(1f, 0.25f, 1f), Q.Identity)
            };
            int floor = world.AddStatic(shape, Pose.Identity, Ground);
            int platform = world.AddKinematic(box, new Pose(Q.Identity, new V3(0.5f)), new Filter(2, 2));
            world.MotionRef(platform).Linear = V3.Right;
            world.UpdateBroadphase();
            Assert.Equal(1, world.StaticTree.Items.Length);
            const int count = 35;
            RayCastInput* inputs = stackalloc RayCastInput[count + 1];
            RayCastHit* hits = stackalloc RayCastHit[count + 1];
            RayCastHit* expected = stackalloc RayCastHit[count + 1];
            for (int i = 1; i <= count; i++)
                inputs[i] = new RayCastInput
                {
                    Origin = new V3(i % 7 == 0 ? 3f : 0.5f, 2f, 0.5f),
                    Direction = V3.Down, MaxDistance = 3f, Filter = i % 3 == 0 ? Ground : Filter.Default,
                    IgnoreBody = i % 5 == 0 ? floor : i % 2 == 0 ? platform : -1
                };
            world.CastRays(inputs, hits, 1, count);
            Assert.Equal(platform, hits[1].Body);
            Same(V3.Right, hits[1].PointVelocity);
            Assert.Equal(floor, hits[2].Body);
            Assert.Equal(floor, hits[3].Body);
            Assert.Equal(-1, hits[7].Body);
            world.AddStatic(box, new Pose(Q.Identity, 100f * V3.Right), Ground);
            world.UpdateBroadphase();
            Assert.Equal(2, world.StaticTree.Items.Length);
            world.CastRays(inputs, expected, 1, count);
            for (int i = 1; i <= count; i++) Same(expected[i], hits[i]);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void DynamicLayerChangesAndPositiveGroupsPreventStaticOnlyHits()
    {
        var world = World.Create(32);
        try
        {
            int box = world.Shapes.AddBox(default, new V3(1f), Q.Identity);
            int floor = world.AddStatic(box, Pose.Identity, Ground);
            var filter = new Filter(1, 1, 7);
            world.DynamicTree.Layered = true;
            int platform = world.AddKinematic(box, new Pose(Q.Identity, 3f * V3.Up), new Filter(2, 2));
            for (int i = 0; i < 12; i++)
                world.AddKinematic(box, new Pose(Q.Identity, (i + 2) * V3.Right), new Filter(2, 2));
            world.UpdateBroadphase();
            RayCastInput* inputs = stackalloc RayCastInput[32];
            RayCastHit* hits = stackalloc RayCastHit[32];
            for (int i = 0; i < 32; i++)
                inputs[i] = new RayCastInput { Origin = 8f * V3.Up, Direction = V3.Down, MaxDistance = 12f, Filter = filter, IgnoreBody = -1 };
            world.CastRays(inputs, hits, 0, 32);
            Assert.Equal(floor, hits[0].Body);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 100; i++) world.CastRays(inputs, hits, 0, 32);
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0L, allocated);
            world.BodyRef(platform).Filter = new Filter(2, 2, 7);
            Assert.False(world.LayeredRaysReady);
            world.CastRays(inputs, hits, 0, 32);
            Assert.Equal(platform, hits[0].Body);
            world.UpdateBroadphase();
            Assert.True(world.LayeredRaysReady);
            world.CastRays(inputs, hits, 0, 32);
            Assert.Equal(platform, hits[31].Body);
        }
        finally
        {
            world.Dispose();
        }
    }
}
