using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

public unsafe class BulletTests
{
    static World ThinWall(bool bullet, out int body, float wallX = 2.6f)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        int wall = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 3f, 3f), Q.Identity);
        w.AddStatic(wall, new Pose(Q.Identity, new V3(wallX, 0f, 0f)), Filter.Default);
        int thin = w.Shapes.AddBox(V3.Zero, new V3(0.15f, 0.01f, 0.06f), Q.Identity);
        body = w.AddDynamic(thin, new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.2f, 0.4f))), new V3(0f, 0.2f, 0.1f)), 0.2f, Filter.Default);
        w.MotionRef(body).Linear = new V3(300f, 0f, 0f);
        w.MotionRef(body).Angular = new V3(37f, 61f, 43f);
        if (bullet) w.SetBullet(body, true);
        return w;
    }

    [Fact]
    public void ThinSpinningBoxPassesThinWallWithoutTheFlag()
    {
        var w = ThinWall(false, out int b);
        try
        {
            for (int i = 0; i < 3; i++) w.Step();
            Assert.True(w.Bodies[b].Pose.pos.x > 2.6f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ThinSpinningBulletStopsAtThinWall()
    {
        var w = ThinWall(true, out int b);
        try
        {
            Assert.Equal(1, w.BulletCount);
            float start = Energy(w, b);
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                Assert.True(w.Bodies[b].Pose.pos.x < 2.6f, $"tick {i} x {w.Bodies[b].Pose.pos.x}");
                Assert.True(Energy(w, b) <= start * 1.0001f);
            }
            Assert.True(w.Motions[b].Linear.x <= 0.5f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static float Energy(in World w, int b)
    {
        var m = w.Motions[b];
        var it = new V3(m.InvInertia.x > 0f ? 1f / m.InvInertia.x : 0f, m.InvInertia.y > 0f ? 1f / m.InvInertia.y : 0f, m.InvInertia.z > 0f ? 1f / m.InvInertia.z : 0f);
        return 0.5f * M.LengthSq(m.Linear) / m.InvMass + 0.5f * (it.x * m.Angular.x * m.Angular.x + it.y * m.Angular.y * m.Angular.y + it.z * m.Angular.z * m.Angular.z);
    }

    static World MeshWall(bool bullet, bool sphere, out int body)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        Span<V3> v = stackalloc V3[] { new V3(0f, -3f, -3f), new V3(0f, 3f, -3f), new V3(0f, 3f, 3f), new V3(0f, -3f, 3f) };
        Span<int> idx = stackalloc int[] { 0, 1, 2, 0, 2, 3 };
        int mesh = w.Shapes.AddMesh(v, idx);
        w.AddStatic(mesh, new Pose(Q.Identity, new V3(2.6f, 0f, 0f)), Filter.Default);
        int s = sphere ? w.Shapes.AddSphere(V3.Zero, 0.03f) : w.Shapes.AddBox(V3.Zero, new V3(0.15f, 0.01f, 0.06f), Q.Identity);
        body = w.AddDynamic(s, new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.2f, 0.4f))), new V3(0f, 0.4f, -0.3f)), 0.05f, Filter.Default);
        w.MotionRef(body).Linear = new V3(300f, 0f, 0f);
        if (!sphere) w.MotionRef(body).Angular = new V3(37f, 61f, 43f);
        if (bullet) w.SetBullet(body, true);
        return w;
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void FastBodiesAgainstAThinMeshWall(bool bullet, bool sphere)
    {
        var w = MeshWall(bullet, sphere, out int b);
        try
        {
            bool passed = false;
            for (int i = 0; i < 60; i++)
            {
                w.Step();
                passed |= w.Bodies[b].Pose.pos.x > 2.6f;
            }
            Assert.Equal(!bullet, passed);
            if (bullet) Assert.True(w.Motions[b].Linear.x <= 0.5f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Terrain(out int body, out int field)
    {
        var w = World.Create();
        int n = 65;
        var h = new float[n * n];
        for (int z = 0; z < n; z++)
            for (int x = 0; x < n; x++)
                h[z * n + x] = 0.2f * M.Sin(x * 0.4f) * M.Cos(z * 0.3f);
        int shape = w.Shapes.AddHeightfield(h, n, n, new V3(2f, 1f, 2f));
        field = w.AddStatic(shape, new Pose(Q.Identity, new V3(-64f, 0f, -64f)), Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f, 0.005f, 0.005f), Q.Identity);
        body = w.AddDynamic(box, new Pose(Q.Identity, new V3(-20f, 2.2f, 0.3f)), 0.05f, Filter.Default);
        w.MotionRef(body).Linear = M.Normalize(new V3(1f, -0.3f, 0.05f)) * 400f;
        w.MotionRef(body).Angular = new V3(20f, 90f, 300f);
        w.SetBullet(body, true);
        return w;
    }

    [Fact]
    public void GrazingBulletStaysAboveHeightfield()
    {
        var w = Terrain(out int b, out _);
        try
        {
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                var p = w.Bodies[b].Pose.pos;
                if (p.x > -64f && p.x < 64f && p.z > -64f && p.z < 64f) Assert.True(p.y > -0.25f, $"tick {i} {p.y}");
            }
            Assert.True(w.Bodies[b].Pose.pos.x > 20f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void KernelSweepsAGrazingPathOntoTheHeightfield()
    {
        var w = Terrain(out int b, out int field);
        try
        {
            w.UpdateBroadphase();
            var start = new V3(-20f, 0.6f, 0.3f);
            var path = new BulletPath { Body = b, Com0 = start, Com1 = start + M.Normalize(new V3(1f, -0.1f, 0f)) * 8f, Rot0 = Q.Identity, Turn = new V3(0f, 0.4f, 1.2f) };
            Assert.True(Bullets.SweepOne(w.BulletScene, path, out var hit));
            Assert.Equal(field, hit.Target);
            Assert.InRange(hit.Fraction, 0.05f, 0.95f);
            var com = hit.Pose.pos;
            Assert.True(com.y > -0.2f && com.y < 0.6f);
            Assert.True(com.x > start.x && com.x < start.x + 8f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void VolleyOfSpinningRoundsStopsAtThinPlates()
    {
        for (int pass = 0; pass < 2; pass++)
        {
            var w = Range(200, pass == 1);
            try
            {
                for (int i = 0; i < 3; i++) w.Step();
                int through = 0;
                for (int i = 2; i <= 400; i += 2)
                {
                    var p = w.Bodies[i].Pose.pos;
                    var plate = w.Bodies[i - 1].Pose.pos;
                    if (p.x > plate.x && MathF.Abs(p.y - plate.y) < 1f && MathF.Abs(p.z - plate.z) < 1f) through++;
                }
                if (pass == 1) Assert.Equal(0, through);
                else Assert.True(through > 10, $"{through}");
            }
            finally
            {
                w.Dispose();
            }
        }
    }

    static World Floor(bool bullet, V3 velocity, V3 at, out int body)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(500f, 0.5f, 500f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.1f, 0.05f, 0.1f), Q.Identity);
        body = w.AddDynamic(box, new Pose(Q.Identity, at), 1f, Filter.Default);
        w.MotionRef(body).Linear = velocity;
        if (bullet) w.SetBullet(body, true);
        return w;
    }

    [Fact]
    public void SlidingBulletMatchesAnOrdinaryBodyBitForBit()
    {
        var a = Floor(false, new V3(40f, 0f, 3f), new V3(0f, 0.05f, 0f), out int ba);
        var b = Floor(true, new V3(40f, 0f, 3f), new V3(0f, 0.05f, 0f), out int bb);
        try
        {
            for (int i = 0; i < 240; i++)
            {
                a.Step();
                b.Step();
                Assert.Equal(a.Bodies[ba].Pose, b.Bodies[bb].Pose);
            }
            Assert.True(b.Bodies[bb].Pose.pos.x > 100f);
            Assert.InRange(b.Bodies[bb].Pose.pos.y, 0.045f, 0.055f);
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void FallingBulletLandsAndRests()
    {
        var w = Floor(true, new V3(0f, -200f, 0f), new V3(0f, 3f, 0f), out int b);
        try
        {
            float top = 0f;
            for (int i = 0; i < 400; i++)
            {
                w.Step();
                Assert.True(w.Bodies[b].Pose.pos.y > 0.0f, $"tick {i} y {w.Bodies[b].Pose.pos.y}");
                if (i > 0) top = M.Max(top, w.Bodies[b].Pose.pos.y);
            }
            Assert.True(top < 3.0f);
            Assert.InRange(w.Bodies[b].Pose.pos.y, 0.03f, 0.07f);
            Assert.True(M.Length(w.Motions[b].Linear) < 0.05f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Range(int bullets, bool flag = true)
    {
        var w = World.Create(4096);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int plate = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 1f, 1f), Q.Identity);
        int round = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.01f, 0.01f), Q.Identity);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        for (int i = 0; i < bullets; i++)
        {
            float z = (i % 40) * 2.5f - 50f, y = 1f + (i / 40) * 2.2f;
            w.AddStatic(plate, new Pose(Q.Identity, new V3(6f + (i % 7) * 0.3f, y, z)), Filter.Default);
            int b = w.AddDynamic(round, new Pose(M.Normalize(M.EulerXyz(new V3(i * 0.1f, i * 0.2f, i * 0.3f))), new V3(0f, y, z)), 0.01f, Filter.Default);
            w.MotionRef(b).Linear = new V3(300f + i, 0f, 0f);
            w.MotionRef(b).Angular = new V3(i % 13, 50f, i % 5);
            w.SetBullet(b, flag);
        }
        for (int i = 0; i < 400; i++)
            w.AddDynamic(crate, new Pose(Q.Identity, new V3(-20f + (i % 20) * 0.6f, 0.26f + (i / 20) * 0.55f, 60f)), 1f, Filter.Default);
        return w;
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameDigest()
    {
        var a = Range(200);
        var b = Range(200);
        try
        {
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
        var w = Range(120);
        var fresh = Range(120);
        byte* snap = null;
        try
        {
            for (int i = 1; i < fresh.BodyCount; i++) fresh.SetBullet(i, false);
            Assert.Equal(0, fresh.BulletCount);
            for (int i = 0; i < 3; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            for (int i = 0; i < 40; i++) w.Step();
            ulong expect = w.Digest();
            w.Restore(snap);
            Assert.Equal(120, w.BulletCount);
            for (int i = 0; i < 40; i++) w.Step();
            Assert.Equal(expect, w.Digest());
            fresh.Restore(snap);
            Assert.Equal(120, fresh.BulletCount);
            for (int i = 0; i < 40; i++) fresh.Step();
            Assert.Equal(expect, fresh.Digest());
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            w.Dispose();
            fresh.Dispose();
        }
    }

    [Fact]
    public void FlagCountFollowsSetRemoveAndRecount()
    {
        var w = ThinWall(true, out int b);
        try
        {
            Assert.True(w.IsBullet(b));
            w.SetBullet(b, true);
            Assert.Equal(1, w.BulletCount);
            w.SetBullet(b, false);
            Assert.Equal(0, w.BulletCount);
            w.SetBullet(b, true);
            w.Remove(b);
            Assert.Equal(0, w.BulletCount);
            Assert.Equal(0, w.RecountBullets());
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RetiredBulletFlagCannotSurviveRecycle(bool revive)
    {
        var w = ThinWall(true, out int body);
        try
        {
            var template = w.Bodies[body];
            var motion = w.Motions[body];
            template.Flags &= ~BodyFlags.Bullet;
            w.Remove(body);
            w.SetBullet(body, true);
            if (revive) Assert.True(w.Revive(body, template, motion));
            else Assert.Equal(body, w.AddDynamic(template.Shape, template.Pose, 0.2f, Filter.Default));
            Assert.False(w.IsBullet(body));
            Assert.Equal(0, w.BulletCount);
            Assert.Equal(0, w.RecountBullets());
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void RetiredBulletToggleAfterRecountCannotDisableLiveBullet(int workers)
    {
        var w = ThinWall(false, out int body);
        try
        {
            int retired = w.AddDynamic(w.Bodies[body].Shape, new Pose(Q.Identity, V3.Up * 10f), 1f, Filter.Default);
            w.Remove(retired);
            w.SetBullet(retired, true);
            Assert.Equal(0, w.RecountBullets());
            w.SetBullet(retired, false);
            w.SetBullet(body, true);
            for (int i = 0; i < 3; i++) w.Step(workers);
            Assert.True(w.Bodies[body].Pose.pos.x < 2.6f, $"x {w.Bodies[body].Pose.pos.x}");
            Assert.Equal(1, w.BulletCount);
            Assert.Equal(1, w.RecountBullets());
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WarmBulletStepsAllocateNothing()
    {
        var w = Range(100);
        try
        {
            for (int i = 0; i < 30; i++) w.Step();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 30; i++) w.Step();
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0L, after - before);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void KernelMatchesTheStep()
    {
        var w = ThinWall(false, out int b);
        try
        {
            w.Step();
            var path = new BulletPath { Body = b, Com0 = new V3(0f, 0.2f, 0.1f), Com1 = new V3(5f, 0.2f, 0.1f), Rot0 = Q.Identity, Turn = new V3(0f, 0f, 1.5f) };
            Assert.True(Bullets.SweepOne(w.BulletScene, path, out var hit));
            Assert.Equal(0, hit.Target);
            Assert.InRange(hit.Fraction, 0.4f, 0.52f);
            var box = Aabb.Transform(hit.Pose, w.Shapes[w.Bodies[b].Shape].LocalBounds);
            Assert.True(box.max.x < 2.595f);
            var miss = path;
            miss.Com1 = new V3(2f, 0.2f, 0.1f);
            Assert.False(Bullets.SweepOne(w.BulletScene, miss, out var none));
            Assert.Equal(-1, none.Target);
        }
        finally
        {
            w.Dispose();
        }
    }
}
