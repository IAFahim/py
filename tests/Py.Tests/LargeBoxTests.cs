using Py;
using Xunit;

public class LargeBoxTests
{
    [Theory]
    [InlineData(5f)]
    [InlineData(500f)]
    [InlineData(2000f)]
    [InlineData(20000f)]
    public void ConvexCastsAndDistancesStayExactOnHugeGroundBoxes(float size)
    {
        var w = World.Create();
        try
        {
            int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(size, 0.5f, size), Q.Identity);
            w.AddStatic(ground, Pose.Identity, Filter.Default);
            w.UpdateBroadphase();
            int wheel = w.Shapes.AddCylinder(V3.Zero, M.AxisAngle(V3.Forward, M.HalfPi), 0.35f, 0.125f, 20, 0.05f);
            int puck = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.35f, 0.125f, 20, 0f);
            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.2f, 0.4f), M.AxisAngle(V3.Up, 0.3f));
            var at = new Pose(Q.Identity, new V3(-0.8f, 0.6f, 1.35f));
            AssertGap(ref w, wheel, at, 0.25f);
            AssertGap(ref w, puck, at, 0.475f);
            AssertGap(ref w, crate, at, 0.4f);
            Assert.True(w.Distance(new DistanceInput(crate, new Pose(Q.Identity, new V3(3f, 0.1f, -2f)), 10f, Filter.Default), out var sunk));
            Assert.InRange(sunk.Distance, -0.1f - 2e-3f, -0.1f + 2e-3f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static void AssertGap(ref World w, int shape, Pose at, float gap)
    {
        Assert.True(w.CastShape(new CastInput(shape, at, new V3(0f, -2f, 0f), Filter.Default), out var cast));
        Assert.InRange(cast.Fraction * 2f, gap - 2e-3f, gap + 2e-3f);
        Assert.True(w.Distance(new DistanceInput(shape, at, 10f, Filter.Default), out var near));
        Assert.InRange(near.Distance, gap - 1e-3f, gap + 1e-3f);
    }
}
