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

    static int Compare(in World world, RayCastInput* inputs, int count)
    {
        RayCastHit* hits = stackalloc RayCastHit[count + 2];
        hits[0].Body = hits[count + 1].Body = 12345;
        world.CastRays(inputs, hits, 1, count);
        Assert.Equal(12345, hits[0].Body);
        Assert.Equal(12345, hits[count + 1].Body);
        int found = 0;
        for (int i = 1; i <= count; i++)
        {
            RayCastHit single;
            world.CastRays(inputs + i, &single, 0, 1);
            if (single.Body >= 0) found++;
            Assert.Equal(single.Body, hits[i].Body);
            Assert.Equal(single.SubKey, hits[i].SubKey);
            Assert.Equal(single.Material, hits[i].Material);
            Assert.Equal(BitConverter.SingleToInt32Bits(single.Distance), BitConverter.SingleToInt32Bits(hits[i].Distance));
            Same(single.Point, hits[i].Point);
            Same(single.Normal, hits[i].Normal);
            Same(single.PointVelocity, hits[i].PointVelocity);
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
