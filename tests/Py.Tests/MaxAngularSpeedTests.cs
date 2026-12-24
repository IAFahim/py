using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class MaxAngularSpeedTests
{
    const float Cap = 30f;
    static readonly V3 Spin = new V3(0.0006f, 0.0008f, 0f);

    static World Spinners(out int capped, out int free)
    {
        var w = World.Create(64);
        w.Gravity = V3.Zero;
        int pebble = w.Shapes.AddSphere(V3.Zero, 0.05f);
        capped = w.AddDynamic(pebble, new Pose(Q.Identity, new V3(-2f, 0f, 0f)), 0.1f, Filter.Default);
        free = w.AddDynamic(pebble, new Pose(Q.Identity, new V3(2f, 0f, 0f)), 0.1f, Filter.Default);
        w.MotionRef(capped).Linear = w.MotionRef(free).Linear = new V3(0.5f, 0f, 0.25f);
        w.BodyRef(capped).MaxAngularSpeed = Cap;
        return w;
    }

    [Fact]
    public void ASmallBodySpunPastTheCapIsClampedToTheCapEveryTick()
    {
        var w = Spinners(out int capped, out int free);
        try
        {
            for (int tick = 0; tick < 60; tick++)
            {
                w.AddPush(new Push { Body = capped, AngularImpulse = Spin });
                w.AddPush(new Push { Body = free, AngularImpulse = Spin });
                w.Step();
                float speed = M.Length(w.Motions[capped].Angular);
                Assert.InRange(speed, 0f, Cap * (1f + 1e-5f));
                if (tick >= 3) Assert.InRange(speed, Cap * (1f - 1e-5f), Cap * (1f + 1e-5f));
                Assert.InRange(M.Dot(M.Normalize(w.Motions[capped].Angular), M.Normalize(w.Motions[free].Angular)), 0.9999f, 1.0001f);
                Assert.Equal(w.Motions[free].Linear, w.Motions[capped].Linear);
            }
            Assert.True(M.Length(w.Motions[free].Angular) > 10f * Cap);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int tick = 0; tick < 60; tick++)
            {
                w.AddPush(new Push { Body = capped, AngularImpulse = Spin });
                w.Step();
            }
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void KinematicBodiesKeepTheirSpinLikeTheyKeepTheirLinearSpeed()
    {
        var w = World.Create(64);
        try
        {
            w.Gravity = V3.Zero;
            int disc = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.5f, 0.1f);
            int turntable = w.AddKinematic(disc, Pose.Identity, Filter.Default);
            w.MotionRef(turntable).Angular = new V3(0f, 50f, 0f);
            w.MotionRef(turntable).MaxLinearSpeed = 1f;
            w.BodyRef(turntable).MaxAngularSpeed = 5f;
            for (int tick = 0; tick < 10; tick++) w.Step();
            Assert.Equal(new V3(0f, 50f, 0f), w.Motions[turntable].Angular);
        }
        finally { w.Dispose(); }
    }

    static World Field(int count)
    {
        var w = World.Create(count + 16);
        w.Gravity = V3.Zero;
        int pebble = w.Shapes.AddSphere(V3.Zero, 0.1f);
        int bar = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.05f, 0.1f), Q.Identity);
        for (int i = 0; i < count; i++)
        {
            int id = w.AddDynamic(i % 3 == 0 ? bar : pebble, new Pose(Q.Identity, new V3((i % 40) * 1f, (i / 40) * 1f, 0f)), 0.2f + 0.01f * (i % 7), Filter.Default);
            w.MotionRef(id).Angular = new V3(3f + i % 11 * 9f, -2f * (i % 5), i % 13);
            if (i % 2 == 0) w.BodyRef(id).MaxAngularSpeed = 4f + i % 9 * 3f;
        }
        return w;
    }

    static void Twist(ref World w, int count, long tick)
    {
        for (int i = (int)(tick % 8); i < count; i += 8)
            w.AddPush(new Push { Body = i, AngularImpulse = new V3(0.001f * (i % 5), 0.002f, -0.001f * (i % 3)) });
    }

    [Fact]
    public void OneAndFourWorkersClampToTheSameBits()
    {
        const int count = 1200;
        var a = Field(count);
        var b = Field(count);
        try
        {
            for (int tick = 0; tick < 60; tick++)
            {
                Twist(ref a, count, tick);
                Twist(ref b, count, tick);
                a.Step(1);
                b.Step(4);
                Assert.Equal(a.Digest(), b.Digest());
            }
            for (int i = 0; i < count; i += 2)
                Assert.InRange(M.Length(a.Motions[i].Angular), 0f, a.Bodies[i].MaxAngularSpeed * (1f + 1e-5f));
        }
        finally { a.Dispose(); b.Dispose(); }
    }

    [Fact]
    public void SnapshotsAndRollbackBringTheCapsBack()
    {
        const int count = 40;
        const int ticks = 60, checkpoint = 20, change = 30;
        var w = Field(count);
        byte* snapshot = null;
        try
        {
            var expected = new ulong[ticks];
            for (int tick = 0; tick < ticks; tick++)
            {
                if (tick == checkpoint)
                {
                    snapshot = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
                    w.Capture(snapshot);
                }
                Inputs(ref w, count, tick, change);
                w.Step();
                expected[tick] = w.Digest();
            }
            Assert.Equal(0f, w.Bodies[0].MaxAngularSpeed);
            Assert.Equal(2.5f, w.Bodies[1].MaxAngularSpeed);
            w.Restore(snapshot);
            Assert.Equal(4f, w.Bodies[0].MaxAngularSpeed);
            Assert.Equal(0f, w.Bodies[1].MaxAngularSpeed);
            for (int tick = checkpoint; tick < ticks; tick++)
            {
                Inputs(ref w, count, tick, change);
                w.Step();
                Assert.Equal(expected[tick], w.Digest());
            }
        }
        finally { NativeMemory.Free(snapshot); w.Dispose(); }
    }

    static void Inputs(ref World w, int count, long tick, long change)
    {
        Twist(ref w, count, tick);
        if (tick != change) return;
        w.BodyRef(0).MaxAngularSpeed = 0f;
        w.BodyRef(1).MaxAngularSpeed = 2.5f;
    }

    [Fact]
    public void ARemovedBodyDoesNotPassItsCapToTheNextBodyInItsSlot()
    {
        var w = Spinners(out int capped, out _);
        try
        {
            w.Remove(capped);
            int pebble = w.Shapes.AddSphere(V3.Zero, 0.05f);
            int next = w.AddDynamic(pebble, Pose.Identity, 0.1f, Filter.Default);
            Assert.Equal(capped, next);
            Assert.Equal(0f, w.Bodies[next].MaxAngularSpeed);
            w.MotionRef(next).Angular = new V3(0f, 0f, 4f * Cap);
            w.Step();
            Assert.True(M.Length(w.Motions[next].Angular) > 3f * Cap);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AScopeCapsTheSpinAndItsEndRestoresTheBase()
    {
        var w = Spinners(out _, out int free);
        var s = Scopes.Create();
        try
        {
            s.BeginFloat(4, free, ScopeSlots.MaxAngularSpeed, ScopeOp.Set, 6f);
            w.ResolveScopes(ref s);
            Assert.Equal(6f, w.Bodies[free].MaxAngularSpeed);
            for (int tick = 0; tick < 20; tick++)
            {
                w.AddPush(new Push { Body = free, AngularImpulse = Spin });
                w.Step();
                Assert.InRange(M.Length(w.Motions[free].Angular), 0f, 6f * (1f + 1e-5f));
            }
            Assert.True(s.End(4, free, ScopeSlots.MaxAngularSpeed));
            w.ResolveScopes(ref s);
            Assert.Equal(0f, w.Bodies[free].MaxAngularSpeed);
            for (int tick = 0; tick < 20; tick++)
            {
                w.AddPush(new Push { Body = free, AngularImpulse = Spin });
                w.Step();
            }
            Assert.True(M.Length(w.Motions[free].Angular) > 3f * 6f);
            Assert.Equal(0, s.Count);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }
}
