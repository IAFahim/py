using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

public unsafe class BulletMovingTests
{
    static int Round(ref World w) => w.Shapes.AddBox(V3.Zero, new V3(0.15f, 0.01f, 0.06f), Q.Identity);

    static int Fire(ref World w, int shape, V3 at, float density, bool bullet)
    {
        int b = w.AddDynamic(shape, new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.2f, 0.4f))), at), density, Filter.Default);
        w.MotionRef(b).Linear = new V3(300f, 0f, 0f);
        w.MotionRef(b).Angular = new V3(37f, 61f, 43f);
        if (bullet) w.SetBullet(b, true);
        return b;
    }

    static World RestingPlate(bool bullet, out int body, out int plate)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        int ps = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 1.5f, 1.5f), Q.Identity);
        plate = w.AddDynamic(ps, new Pose(Q.Identity, new V3(2.6f, 0f, 0f)), 50f, Filter.Default);
        body = Fire(ref w, Round(ref w), new V3(0f, 0.2f, 0.1f), 0.2f, bullet);
        return w;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ThinSpinningBulletAndARestingDynamicPlate(bool bullet)
    {
        var w = RestingPlate(bullet, out int b, out int plate);
        try
        {
            bool passed = false;
            for (int i = 0; i < 60; i++)
            {
                w.Step();
                passed |= w.Bodies[b].Pose.pos.x > w.Bodies[plate].Pose.pos.x;
            }
            Assert.Equal(!bullet, passed);
            if (bullet)
            {
                Assert.True(w.Motions[b].Linear.x < 0f);
                Assert.True(w.Motions[plate].Linear.x > 0f);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void StaticOnlySweepMissesTheDynamicPlate()
    {
        var w = RestingPlate(true, out int b, out int plate);
        try
        {
            w.UpdateBroadphase();
            var path = new BulletPath { Body = b, Com0 = new V3(0f, 0.2f, 0.1f), Com1 = new V3(5f, 0.2f, 0.1f), Rot0 = w.Bodies[b].Pose.rot, Turn = new V3(0.6f, 1f, 0.7f) };
            Assert.True(Bullets.SweepOne(w.BulletScene, path, out var hit));
            Assert.Equal(plate, hit.Target);
            Assert.InRange(hit.Fraction, 0.4f, 0.52f);
            Assert.True(Aabb.Transform(hit.Pose, w.Shapes[w.Bodies[b].Shape].LocalBounds).max.x < 2.595f);
            var old = w.BulletScene;
            old.DynamicTree = default;
            Assert.False(Bullets.SweepOne(old, path, out var none));
            Assert.Equal(-1, none.Target);
            w.SetBullet(plate, true);
            Assert.False(Bullets.SweepOne(w.BulletScene, path, out _));
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Door(bool bullet, out int body, out int door)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        int ps = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 1.5f, 1.5f), Q.Identity);
        door = w.AddKinematic(ps, new Pose(Q.Identity, new V3(2.6f, 0f, -1.7f)), Filter.Default);
        w.MotionRef(door).Linear = new V3(0f, 0f, 60f);
        body = Fire(ref w, Round(ref w), new V3(0f, 0.2f, 0.1f), 0.2f, bullet);
        return w;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ThinSpinningBulletAndASlidingKinematicDoor(bool bullet)
    {
        var w = Door(bullet, out int b, out int door);
        try
        {
            bool passed = false;
            for (int i = 0; i < 30; i++)
            {
                w.Step();
                passed |= w.Bodies[b].Pose.pos.x > 2.6f;
            }
            Assert.Equal(!bullet, passed);
            Assert.Equal(-1.7f + 30f, w.Bodies[door].Pose.pos.z, 3);
            if (bullet) Assert.True(w.Motions[b].Linear.x < 1f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static int Cross(ref World w)
    {
        int a = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.008f, 0.008f), Q.Identity);
        int c = w.Shapes.AddBox(V3.Zero, new V3(0.008f, 0.03f, 0.008f), Q.Identity);
        Span<ChildShape> ch = stackalloc ChildShape[] { new ChildShape { Local = Pose.Identity, Shape = a }, new ChildShape { Local = new Pose(Q.Identity, new V3(0.04f, 0f, 0f)), Shape = c } };
        return w.Shapes.AddCompound(ch);
    }

    static World CompoundVolley(int n, bool flag, bool dynamicPlates)
    {
        var w = World.Create(4096);
        w.Gravity = V3.Zero;
        int plate = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 1f, 1f), Q.Identity);
        int round = Cross(ref w);
        for (int i = 0; i < n; i++)
        {
            float z = (i % 40) * 2.5f - 50f, y = 1f + (i / 40) * 2.2f;
            var pp = new Pose(Q.Identity, new V3(6f + (i % 7) * 0.3f, y, z));
            if (dynamicPlates) w.AddDynamic(plate, pp, 20f, Filter.Default);
            else w.AddStatic(plate, pp, Filter.Default);
            int b = w.AddDynamic(round, new Pose(M.Normalize(M.EulerXyz(new V3(i * 0.1f, i * 0.2f, i * 0.3f))), new V3(0f, y, z)), 0.01f, Filter.Default);
            w.MotionRef(b).Linear = new V3(300f + i, 0f, 0f);
            w.MotionRef(b).Angular = new V3(i % 13, 50f, i % 5);
            w.SetBullet(b, flag);
        }
        return w;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundBulletsStopAtThinWalls(bool dynamicPlates)
    {
        for (int pass = 0; pass < 2; pass++)
        {
            var w = CompoundVolley(200, pass == 1, dynamicPlates);
            try
            {
                for (int i = 0; i < 3; i++) w.Step();
                int through = 0;
                for (int i = 1; i < 400; i += 2)
                {
                    var p = w.Bodies[i].Pose.pos;
                    var plate = w.Bodies[i - 1].Pose.pos;
                    if (p.x > plate.x + 0.015f && MathF.Abs(p.y - plate.y) < 1f && MathF.Abs(p.z - plate.z) < 1f) through++;
                }
                if (pass == 1) Assert.Equal(0, through);
                else Assert.True(through > 3, $"{through}");
            }
            finally
            {
                w.Dispose();
            }
        }
    }

    [Fact]
    public void KernelSweepsEveryCompoundChild()
    {
        var w = World.Create();
        try
        {
            int wall = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 3f, 3f), Q.Identity);
            int target = w.AddStatic(wall, new Pose(Q.Identity, new V3(2.6f, 0f, 0f)), Filter.Default);
            int cross = Cross(ref w);
            int b = w.AddDynamic(cross, Pose.Identity, 0.01f, Filter.Default);
            w.UpdateBroadphase();
            var path = new BulletPath { Body = b, Com0 = V3.Zero, Com1 = new V3(5f, 0f, 0f), Rot0 = Q.Identity, Turn = new V3(0f, 0f, 2f) };
            path.Com0 = w.Bodies[b].Pose.Apply(w.Motions[b].CenterOfMass.pos);
            path.Com1 = path.Com0 + new V3(5f, 0f, 0f);
            Assert.True(Bullets.SweepOne(w.BulletScene, path, out var hit));
            Assert.Equal(target, hit.Target);
            var box = Aabb.Transform(hit.Pose, w.Shapes[cross].LocalBounds);
            Assert.True(box.max.x < 2.6f + 0.02f);
            Assert.True(hit.Pose.pos.x > 2.3f);
            float gap = float.MaxValue;
            var children = w.Shapes.Children.Ptr;
            for (int i = 0; i < 2; i++)
            {
                var cb = Aabb.Transform(hit.Pose * children[i].Local, w.Shapes[children[i].Shape].LocalBounds);
                gap = M.Min(gap, 2.595f - cb.max.x);
            }
            Assert.InRange(gap, -0.02f, 0.2f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Blade(bool bullet, bool dynamicPlate, out int body, out int plate)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        int ps = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 0.2f, 0.5f), Q.Identity);
        var pp = new Pose(Q.Identity, new V3(0f, 0.4f, 0f));
        plate = dynamicPlate ? w.AddDynamic(ps, pp, 50f, Filter.Default) : w.AddStatic(ps, pp, Filter.Default);
        int bs = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.01f, 0.05f), Q.Identity);
        body = w.AddDynamic(bs, Pose.Identity, 1f, Filter.Default);
        w.MotionRef(body).Angular = new V3(0f, 0f, 180f);
        if (bullet) w.SetBullet(body, true);
        return w;
    }

    static float Heading(in World w, int b)
    {
        var d = w.Bodies[b].Pose.rot * new V3(1f, 0f, 0f);
        return M.Atan2(d.y, d.x);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void BladeSpinningInPlace(bool bullet, bool dynamicPlate)
    {
        var w = Blade(bullet, dynamicPlate, out int b, out _);
        try
        {
            w.Step();
            float a = Heading(w, b);
            if (bullet)
            {
                Assert.InRange(a, 1.3f, 0.5f * MathF.PI);
                var tip = w.Bodies[b].Pose.Apply(new V3(0.5f, 0f, 0f));
                Assert.True(tip.x > 0.005f);
                for (int i = 0; i < 3; i++) w.Step();
                Assert.True(MathF.Abs(w.Motions[b].Angular.z) < 100f);
            }
            else
            {
                Assert.True(a > 0.5f * MathF.PI);
                for (int i = 0; i < 3; i++) w.Step();
                Assert.True(MathF.Abs(w.Motions[b].Angular.z) > 170f);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Mixed(int n)
    {
        var w = World.Create(4096);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int plate = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 0.6f, 0.6f), Q.Identity);
        int round = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.01f, 0.01f), Q.Identity);
        int cross = Cross(ref w);
        int blade = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.01f, 0.04f), Q.Identity);
        for (int i = 0; i < n; i++)
        {
            float z = (i % 40) * 2f - 40f, y = 1f + (i / 40) * 1.5f;
            var pp = new Pose(Q.Identity, new V3(5f + (i % 7) * 0.3f, y, z));
            int t;
            if (i % 3 == 0)
            {
                t = w.AddKinematic(plate, new Pose(Q.Identity, new V3(pp.pos.x, y, z - 0.9f)), Filter.Default);
                w.MotionRef(t).Linear = new V3(0f, 0f, 40f);
            }
            else t = w.AddDynamic(plate, pp, 20f, Filter.Default);
            int b = w.AddDynamic(i % 4 == 1 ? cross : round, new Pose(M.Normalize(M.EulerXyz(new V3(i * 0.1f, i * 0.2f, i * 0.3f))), new V3(0f, y, z)), 0.01f, Filter.Default);
            w.MotionRef(b).Linear = new V3(250f + i, 0f, 0f);
            w.MotionRef(b).Angular = new V3(i % 13, 50f, i % 5);
            w.SetBullet(b, true);
            if (i % 10 == 0)
            {
                int s = w.AddDynamic(blade, new Pose(Q.Identity, new V3(-3f, y, z)), 1f, Filter.Default);
                w.MotionRef(s).Angular = new V3(0f, 0f, 150f);
                w.SetBullet(s, true);
                w.AddDynamic(plate, new Pose(Q.Identity, new V3(-3f, y + 0.35f, z)), 20f, Filter.Default);
            }
        }
        return w;
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameDigest()
    {
        var a = Mixed(240);
        var b = Mixed(240);
        try
        {
            Assert.True(a.BulletCount > 240);
            for (int i = 0; i < 90; i++)
            {
                a.Step(1);
                b.Step(4);
                Assert.Equal(a.Digest(), b.Digest());
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void CaptureRestoreResimulatesBitForBit()
    {
        var w = Mixed(120);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 2; i++) w.Step(4);
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            for (int i = 0; i < 40; i++) w.Step(4);
            ulong expect = w.Digest();
            w.Restore(snap);
            for (int i = 0; i < 40; i++) w.Step(1);
            Assert.Equal(expect, w.Digest());
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            w.Dispose();
        }
    }

    [Fact]
    public void WarmStepsAgainstMovingBodiesAllocateNothing()
    {
        var w = Mixed(120);
        try
        {
            for (int i = 0; i < 10; i++)
            {
                w.Step(1);
                w.Step(4);
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 10; i++)
            {
                w.Step(1);
                w.Step(4);
            }
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0L, after - before);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void GrowCoversEveryMovedTarget()
    {
        var w = Door(false, out _, out int door);
        try
        {
            w.UpdateBroadphase();
            var start = w.Bounds[door];
            var sb = stackalloc SolverBody[2];
            sb[1] = new SolverBody { Body = door, Moves = 1 };
            w.BodyRef(door).Pose.pos += new V3(0.1f, -0.2f, 1f);
            var g = Bullets.Grow(w.Bodies.Ptr, w.Shapes.Shapes.Ptr, w.Bounds.Ptr, sb, 1, 2);
            Assert.Equal(0.1f, g.x, 4);
            Assert.Equal(0.2f, g.y, 4);
            Assert.Equal(1f, g.z, 4);
            Assert.Equal(start.min, w.Bounds[door].min);
            sb[1].Moves = 0;
            Assert.Equal(default(V3), Bullets.Grow(w.Bodies.Ptr, w.Shapes.Shapes.Ptr, w.Bounds.Ptr, sb, 1, 2));
        }
        finally
        {
            w.Dispose();
        }
    }
}
