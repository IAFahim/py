using Py;
using Xunit;

public class CylinderFloorTests
{
    [Theory]
    [InlineData(0f, false)]
    [InlineData(0f, true)]
    [InlineData(0.025f, false)]
    [InlineData(0.025f, true)]
    public void HorizontalCylinderHasTwoSupportsInEitherOrder(float bevel, bool reversed)
    {
        var store = ShapeStore.Create();
        try
        {
            int floor = store.AddBox(V3.Zero, new V3(4.6f, 0.1f, 6.3f), Q.Identity);
            int pin = store.AddCylinder(V3.Zero, Q.Identity, 0.16f, 0.68f, 12, bevel);
            var ground = new Pose(Q.Identity, new V3(0, -0.1f, 0));
            var pose = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), new V3(0, 0.159f, 0));
            var hit = reversed
                ? Contacts.ConvexPair(store, store[pin], pose, store[floor], ground, 0.01f, out var manifold)
                : Contacts.ConvexPair(store, store[floor], ground, store[pin], pose, 0.01f, out manifold);
            Assert.True(hit);
            Assert.Equal(2, manifold.Count);
            Assert.InRange(manifold.Normal.y * (reversed ? 1 : -1), 0.999f, 1.001f);
            Assert.InRange(manifold.P0.Distance, -0.0011f, -0.0009f);
            Assert.InRange(manifold.P1.Distance, -0.0011f, -0.0009f);
            Assert.True(M.Distance(manifold.P0.Position, manifold.P1.Position) > 1.3f);
        }
        finally { store.Dispose(); }
    }

    [Theory]
    [InlineData(false, 0f, 6f)]
    [InlineData(true, 0f, 6f)]
    [InlineData(false, 0.1f, 0f)]
    [InlineData(true, 0.1f, 0f)]
    public void RollingPinStaysAboveTheLane(bool disableCache, float tilt, float spin)
    {
        var w = World.Create(16);
        try
        {
            w.Solver.DisablePersistentContacts = disableCache;
            int floor = w.Shapes.AddBox(V3.Zero, new V3(4.6f, 0.1f, 6.3f), Q.Identity);
            w.AddStatic(floor, new Pose(Q.Identity, new V3(0, -0.1f, -0.5f)), Filter.Default);
            int shape = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.16f, 0.68f, 12);
            var at = new Pose(M.AxisAngle(V3.Forward, tilt), new V3(0.2f, 0.82f, 0));
            int id = w.AddDynamic(shape, at, 0.65f, Filter.Default);
            w.MotionRef(id).Linear = new V3(4, 0, -2);
            w.MotionRef(id).Angular = new V3(spin, spin * 0.35f, spin * 0.8f);
            for (int step = 0; step < 60; step++)
            {
                w.Step();
                Assert.InRange(w.BodyRef(id).Pose.pos.y, 0.14f, 1.0f);
            }
        }
        finally { w.Dispose(); }
    }
}
