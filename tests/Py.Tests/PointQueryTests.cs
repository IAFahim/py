using Xunit;

namespace Py.Tests;

public class PointQueryTests
{
    [Fact]
    public void PointUsesSignedDistanceFiltersAndStableTies()
    {
        var w = World.Create(8);
        try
        {
            int sphere = w.Shapes.AddSphere(V3.Zero, 1f);
            int left = w.AddDynamic(sphere, new Pose(Q.Identity, new V3(-2, 0, 0)), 1f, new Filter(1, 4));
            int right = w.AddStatic(sphere, new Pose(Q.Identity, new V3(2, 0, 0)), new Filter(2, 4));
            w.UpdateBroadphase();
            var query = new PointInput(V3.Zero, 1f, new Filter(4, 3));
            Assert.True(w.PointDistance(query, out var hit));
            Assert.Equal(left, hit.Body);
            Assert.Equal(1f, hit.Distance);
            Assert.Equal(new V3(-1, 0, 0), hit.Position);
            Assert.Equal(new V3(1, 0, 0), hit.Normal);
            query.IgnoreBody = left;
            Assert.True(w.PointDistance(query, out hit));
            Assert.Equal(right, hit.Body);
            query.IgnoreBody = -1;
            query.Filter = new Filter(4, 2);
            query.MaxDistance = 0.999f;
            Assert.False(w.PointDistance(query, out _));
            query.MaxDistance = 0f;
            query.Position = new V3(1.5f, 0, 0);
            Assert.True(w.PointDistance(query, out hit));
            Assert.Equal(-0.5f, hit.Distance);
            query.Filter = new Filter(8, 3);
            Assert.False(w.PointDistance(query, out _));
            Assert.Equal(1, w.Shapes.Shapes.Length);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void MatchesZeroSphereAcrossRotatedConvexAndCompositeShapes()
    {
        var w = World.Create(8);
        try
        {
            int point = w.Shapes.AddSphere(V3.Zero, 0f);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int capsule = w.Shapes.AddCapsule(V3.Zero, V3.Up, 0.3f);
            int mesh = w.Shapes.AddMesh([new V3(-1, 0, -1), new V3(1, 0, -1), new V3(-1, 0, 1), new V3(1, 0, 1)], [0, 2, 1, 1, 2, 3]);
            int terrain = w.Shapes.AddHeightfield([0, 1, 1, 0], 2, 2, new V3(1f));
            int pair = w.Shapes.AddCompound([new ChildShape { Shape = box, Local = Pose.Identity }, new ChildShape { Shape = capsule, Local = new Pose(Q.Identity, V3.Up) }]);
            int i = 0;
            foreach (int shape in new[] { box, capsule, mesh, terrain, pair })
            {
                var pose = new Pose(M.EulerXyz(new V3(0.1f, 0.7f, 0.2f)), new V3(i++ * 10f, 0, 0));
                w.AddStatic(shape, pose, Filter.Default);
                w.UpdateBroadphase();
                for (int j = 0; j < 96; j++)
                {
                    var p = pose.pos + new V3(M.Sin(j), (j - 16) * 0.03f, M.Cos(j));
                    float radius = j % 4 == 0 ? 0.5f : 4f;
                    bool expected = w.Distance(new DistanceInput(point, new Pose(Q.Identity, p), radius, Filter.Default), out var sphereHit);
                    bool found = w.PointDistance(new PointInput(p, radius, Filter.Default), out var pointHit);
                    Assert.Equal(expected, found);
                    Assert.Equal(sphereHit, pointHit);
                }
            }
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AnyCollectorStopsAndWarmPathAllocatesNothing()
    {
        var w = World.Create(4);
        try
        {
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            w.AddStatic(shape, Pose.Identity, Filter.Default);
            w.AddDynamic(shape, new Pose(Q.Identity, V3.Up), 1f, Filter.Default);
            w.UpdateBroadphase();
            var input = new PointInput(V3.Up, 1f, Filter.Default);
            var c = new AnyCollector<DistanceHit>(1f);
            Assert.True(w.PointDistance(input, ref c));
            Assert.Equal(1, c.Count);
            Assert.True(w.PointDistance(input, out _));
            long before = GC.GetAllocatedBytesForCurrentThread();
            int hits = 0;
            for (int i = 0; i < 4096; i++)
                if (w.PointDistance(input, out _)) hits++;
            long used = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(4096, hits);
            Assert.Equal(0, used);
        }
        finally { w.Dispose(); }
    }
}
