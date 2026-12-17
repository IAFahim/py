using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SolverShapeTests
{
    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    static World Ground(int kind, out int ground)
    {
        var w = World.Create();
        int shape;
        if (kind == 0) shape = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
        else if (kind == 1)
        {
            const int cells = 8;
            var verts = new V3[(cells + 1) * (cells + 1)];
            for (int z = 0; z <= cells; z++)
                for (int x = 0; x <= cells; x++)
                    verts[z * (cells + 1) + x] = new V3(-20f + 5f * x, 0f, -20f + 5f * z);
            var idx = new int[cells * cells * 6];
            int k = 0;
            for (int z = 0; z < cells; z++)
                for (int x = 0; x < cells; x++)
                {
                    int a = z * (cells + 1) + x, b = a + 1, c = a + cells + 1, d = c + 1;
                    idx[k++] = a;
                    idx[k++] = c;
                    idx[k++] = b;
                    idx[k++] = b;
                    idx[k++] = c;
                    idx[k++] = d;
                }
            shape = w.Shapes.AddMesh(verts, idx);
        }
        else
        {
            var heights = new float[17 * 17];
            shape = w.Shapes.AddHeightfield(heights, 17, 17, new V3(2.5f, 1f, 2.5f));
        }
        var pose = kind == 2 ? new Pose(Q.Identity, new V3(-20f, 0f, -20f)) : Pose.Identity;
        ground = w.AddStatic(shape, pose, Filter.Default);
        return w;
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void BoxSettlesFlatOnEveryGround(int kind)
    {
        var w = Ground(kind, out _);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            var tilt = M.AxisAngle(M.Normalize(new V3(1f, 0f, 1f)), 0.4f);
            int b = w.AddDynamic(box, new Pose(tilt, new V3(0.3f, 1.5f, 0.7f)), 1f, Filter.Default);
            for (int i = 0; i < 300; i++) w.Step();
            var start = w.Bodies[b].Pose;
            for (int i = 0; i < 120; i++) w.Step();
            var end = w.Bodies[b].Pose;
            Assert.InRange(end.pos.y, 0.48f, 0.505f);
            Assert.InRange(MathF.Abs(end.Rotate(V3.Up).y), 0.999f, 1.0001f);
            Assert.InRange(M.Distance(start.pos, end.pos), 0f, 1e-3f);
            Assert.InRange(M.Length(w.Motions[b].Linear), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void ShapesRestOnGround(int which)
    {
        var w = Ground(0, out _);
        try
        {
            int shape;
            float rest;
            Q rot = Q.Identity;
            switch (which)
            {
                case 0:
                    shape = w.Shapes.AddCapsule(new V3(-0.5f, 0f, 0f), new V3(0.5f, 0f, 0f), 0.25f);
                    rest = 0.25f;
                    break;
                case 1:
                    shape = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.4f, 0.3f);
                    rest = 0.3f;
                    break;
                default:
                {
                    var pts = new V3[] { new V3(-0.5f, -0.3f, -0.5f), new V3(0.5f, -0.3f, -0.5f), new V3(0.5f, -0.3f, 0.5f), new V3(-0.5f, -0.3f, 0.5f), new V3(0f, 0.6f, 0f) };
                    shape = w.Shapes.AddConvexHull(pts);
                    rest = 0.3f;
                    break;
                }
            }
            int b = w.AddDynamic(shape, new Pose(rot, new V3(0f, rest + 0.2f, 0f)), 2f, Filter.Default);
            for (int i = 0; i < 240; i++) w.Step();
            var start = w.Bodies[b].Pose;
            for (int i = 0; i < 240; i++) w.Step();
            var end = w.Bodies[b].Pose;
            Assert.InRange(M.Distance(start.pos, end.pos), 0f, 1e-3f);
            Assert.InRange(Angle(start.rot, end.rot), 0f, 2e-3f);
            Assert.InRange(Angle(end.rot, Q.Identity), 0f, 0.01f);
            Assert.InRange(end.pos.y, rest - 0.015f, rest + 0.005f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void CompoundBodyRestsOnBothFeet()
    {
        var w = Ground(0, out _);
        try
        {
            int foot = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int bar = w.Shapes.AddBox(V3.Zero, new V3(1f, 0.1f, 0.1f), Q.Identity);
            var children = new ChildShape[]
            {
                new ChildShape { Shape = foot, Local = new Pose(Q.Identity, new V3(-0.8f, -0.3f, 0f)) },
                new ChildShape { Shape = foot, Local = new Pose(Q.Identity, new V3(0.8f, -0.3f, 0f)) },
                new ChildShape { Shape = bar, Local = Pose.Identity }
            };
            int table = w.Shapes.AddCompound(children);
            int b = w.AddDynamic(table, new Pose(Q.Identity, new V3(0f, 0.7f, 0f)), 3f, Filter.Default);
            for (int i = 0; i < 300; i++) w.Step();
            var p = w.Bodies[b].Pose;
            Assert.InRange(p.pos.y, 0.48f, 0.505f);
            Assert.InRange(Angle(p.rot, Q.Identity), 0f, 0.01f);
            Assert.InRange(MathF.Abs(p.pos.x), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void RotatedBoxesStackAcrossEdges()
    {
        var w = Ground(0, out _);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int lower = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
            int upper = w.AddDynamic(box, new Pose(M.AxisAngle(V3.Up, M.Pi * 0.25f), new V3(0f, 1.5f, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 300; i++) w.Step();
            var p = w.Bodies[upper].Pose;
            Assert.InRange(p.pos.y, 1.47f, 1.505f);
            Assert.InRange(MathF.Sqrt(p.pos.x * p.pos.x + p.pos.z * p.pos.z), 0f, 0.01f);
            Assert.InRange(Angle(p.rot, M.AxisAngle(V3.Up, M.Pi * 0.25f)), 0f, 0.01f);
            var l = w.Bodies[lower].Pose;
            Assert.InRange(Angle(l.rot, Q.Identity), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BoxBoxManifoldHasFourPointsOnFace()
    {
        var w = Ground(0, out _);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            var sa = w.Shapes[box];
            var poseA = new Pose(Q.Identity, new V3(0.1f, 0.99f, 0f));
            var poseB = Pose.Identity;
            Assert.True(Contacts.ConvexPair(w.Shapes, sa, poseA, sa, poseB, 0.05f, out var m));
            Assert.Equal(4, m.Count);
            Assert.InRange(m.Normal.y, 0.999f, 1.001f);
            for (int i = 0; i < m.Count; i++) Assert.InRange(Contacts.Get(m, i).Distance, -0.011f, -0.009f);
            var edge = new Pose(M.AxisAngle(V3.Forward, M.Pi * 0.25f) * M.AxisAngle(V3.Up, M.Pi * 0.25f), new V3(0f, 0.5f + 0.5f * MathF.Sqrt(2f) - 0.01f, 0f));
            Assert.True(Contacts.ConvexPair(w.Shapes, sa, edge, sa, poseB, 0.05f, out var e));
            Assert.InRange(e.Count, 1, 2);
            Assert.InRange(e.Normal.y, 0.99f, 1.001f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void FastBodyStopsAtThinWall(int which)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int wall = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 3f, 3f), Q.Identity);
            w.AddStatic(wall, new Pose(Q.Identity, new V3(5f, 0f, 0f)), Filter.Default);
            int shape = which == 0 ? w.Shapes.AddSphere(V3.Zero, 0.2f) : w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int b = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0.3f, 0.1f)), 1f, Filter.Default);
            w.MotionRef(b).Linear = new V3(150f, 0f, 0f);
            for (int i = 0; i < 30; i++)
            {
                w.Step();
                Assert.True(w.Bodies[b].Pose.pos.x < 4.76f);
            }
            Assert.True(w.Motions[b].Linear.x <= 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }
}
