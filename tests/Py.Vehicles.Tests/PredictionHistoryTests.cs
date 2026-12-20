using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

[Collection(nameof(CreationBoundsTests))]
public unsafe class PredictionHistoryTests
{
    static VehicleNetSettings Settings(int maximum, int history, bool grow)
    {
        var settings = VehicleNetSettings.Production(maximum, NetScene.Dt, 50f, 600);
        settings.History = history;
        settings.Lead = 0;
        settings.GrowPredictionHistory = grow;
        return settings;
    }

    static void SameHistory(in TickRing expected, in TickRing actual)
    {
        Assert.Equal(expected.Capacity, actual.Capacity);
        Assert.Equal(0, actual.Stride % 64);
        Assert.Equal(actual.Capacity * actual.Stride, actual.Data.Capacity);
        for (int i = 0; i < expected.Capacity; i++)
        {
            long tick = expected.Ticks[i];
            Assert.Equal(tick, actual.Ticks[i]);
            Assert.Equal(expected.Lengths[i], actual.Lengths[i]);
            if (tick == long.MinValue) continue;
            byte* a = expected.Get(tick, out int n);
            byte* b = actual.Get(tick, out int m);
            Assert.Equal(n, m);
            Assert.Equal(0L, (long)b & 63);
            Assert.True(new ReadOnlySpan<byte>(a, n).SequenceEqual(new ReadOnlySpan<byte>(b, m)));
        }
    }

    [Fact]
    public void DelayedInputAndEntityLifecycleMatchFixedHistoryOverRepeatedWraps()
    {
        var settings = Settings(128 * 1024, 33, false);
        settings.Lead = 8;
        var link = NetLinkSettings.Lossless(5, 1200, 47);
        link.Loss = 0.12f;
        link.Jitter = 4;
        using var a = new NetHarness(8, 2, link, link, settings);
        settings.GrowPredictionHistory = true;
        using var b = new NetHarness(8, 2, link, link, settings);
        for (int t = 0; t < 360; t++)
        {
            if (t == 100)
            {
                Assert.True(a.Server.DespawnCar(3));
                Assert.True(b.Server.DespawnCar(3));
            }
            if (t == 140)
            {
                var pose = new Pose(Q.Identity, new V3(4f, 1f, -8f));
                Assert.True(a.Server.SpawnCar(3, pose, V3.Zero, 8));
                Assert.True(b.Server.SpawnCar(3, pose, V3.Zero, 8));
            }
            a.TickAdaptive();
            b.TickAdaptive();
            Assert.Equal(a.Server.Sim.Digest(), b.Server.Sim.Digest());
            for (int i = 0; i < b.Clients.Length; i++)
            {
                ref var fixedClient = ref a.Clients[i];
                ref var growing = ref b.Clients[i];
                Assert.Equal(fixedClient.Sim.Digest(), growing.Sim.Digest());
                Assert.Equal(fixedClient.ResimTicks, growing.ResimTicks);
                Assert.Equal(fixedClient.Rejected, growing.Rejected);
                if (t % 31 == 0) SameHistory(fixedClient.Predicted, growing.Predicted);
            }
        }
        Assert.True(b.Server.LateInputs > 0);
        Assert.Equal(a.Server.LateInputs, b.Server.LateInputs);
        Assert.Equal(a.Server.EntityBytes, b.Server.EntityBytes);
        Assert.Equal(a.Server.InputBytes, b.Server.InputBytes);
        for (int i = 0; i < b.Clients.Length; i++)
        {
            ref var growing = ref b.Clients[i];
            Assert.True(growing.ResimTicks > 0);
            Assert.Equal(0, growing.CaptureFailures);
            Assert.Equal(settings.MaxStateBytes, growing.Settings.MaxStateBytes);
            Assert.Equal(settings.MaxStateBytes, a.Clients[i].Predicted.Stride);
            Assert.True(growing.Predicted.Stride < settings.MaxStateBytes / 2);
            SameHistory(a.Clients[i].Predicted, growing.Predicted);
        }
    }

    static VehicleNetClient Client(bool grow, int maximum)
    {
        var settings = Settings(maximum, 7, grow);
        var sim = NetScene.Build(1);
        sim.World.Solver.SleepVelocity = -1f;
        sim.World.Solver.PersistentContacts = true;
        var c = VehicleNetClient.Create(sim, settings, 0);
        c.Applied = c.Newest = c.Tick;
        return c;
    }

    static void AddProps(ref VehicleNetClient client, int first, int count)
    {
        ref var w = ref client.Sim.World;
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
        for (int i = first; i < first + count; i++)
            w.AddDynamic(box, new Pose(Q.Identity, new V3(10 + i % 32, 0.4f, i / 32)), 1f, Filter.Default);
    }

    [Theory]
    [InlineData(80 * 1024 - 1, true)]
    [InlineData(128 * 1024 - 1, false)]
    public void GrowingAcrossContactsCopiesWrappedTicksAndHonoursAlignedLimit(int maximum, bool capped)
    {
        var a = Client(false, maximum);
        var b = Client(true, maximum);
        try
        {
            int initial = b.Predicted.Stride;
            for (int t = 1; t <= 25; t++)
            {
                if (t == 12 || t == 15 || t == 20)
                {
                    int count = t == 12 ? 24 : t == 15 ? 128 : 512;
                    AddProps(ref a, t * 100, count);
                    AddProps(ref b, t * 100, count);
                }
                a.Step(default, t);
                b.Step(default, t);
                Assert.Equal(a.Sim.Digest(), b.Sim.Digest());
                Assert.Equal(a.CaptureFailures, b.CaptureFailures);
                SameHistory(a.Predicted, b.Predicted);
                if (t == 12)
                {
                    Assert.True(b.Sim.World.ContactPointCount >= 24);
                    Assert.True(b.Predicted.Stride > initial);
                    Assert.True(b.Predicted.Has(t - 6));
                    Assert.False(b.Predicted.Has(t - 7));
                }
                if (t == 15)
                {
                    Assert.True(b.Sim.World.ContactPointCount >= 152);
                    Assert.True(b.Predicted.Lengths[b.Predicted.Row(t)] > 64 * 1024);
                    Assert.Equal(0, b.CaptureFailures);
                    if (capped) Assert.Equal(a.Predicted.Stride, b.Predicted.Stride);
                    else Assert.True(b.Predicted.Stride < a.Predicted.Stride);
                }
            }
            Assert.True(b.CaptureFailures > 0);
            Assert.False(b.Predicted.Has(25));
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void EarlierAuthorityRestoresFromTheRingAfterGrowth()
    {
        var settings = Settings(128 * 1024, 17, false);
        var link = NetLinkSettings.Lossless(3, 1200, 32);
        using var a = new NetHarness(1, 1, link, link, settings);
        settings.GrowPredictionHistory = true;
        using var b = new NetHarness(1, 1, link, link, settings);
        for (int i = 0; i < 40; i++)
        {
            a.Tick();
            b.Tick();
        }
        ref var fixedClient = ref a.Clients[0];
        ref var growing = ref b.Clients[0];
        int stride = growing.Predicted.Stride;
        long joins = growing.Joins;
        long resim = growing.ResimTicks;
        AddProps(ref fixedClient, 0, 64);
        AddProps(ref growing, 0, 64);
        fixedClient.Step(default, a.ServerTick + 1);
        growing.Step(default, b.ServerTick + 1);
        Assert.True(growing.Predicted.Stride > stride);
        SameHistory(fixedClient.Predicted, growing.Predicted);
        a.Tick();
        b.Tick();
        Assert.Equal(joins, growing.Joins);
        Assert.True(growing.ResimTicks > resim);
        Assert.Equal(fixedClient.ResimTicks, growing.ResimTicks);
        Assert.Equal(fixedClient.Sim.Digest(), growing.Sim.Digest());
        Assert.Equal(2, growing.Sim.World.BodyCount);
        SameHistory(fixedClient.Predicted, growing.Predicted);
    }

    [Fact]
    public void InitialSnapshotRemainsTheMinimumWhenTheConfiguredBudgetIsSmaller()
    {
        var a = Client(false, 64);
        var b = Client(true, 64);
        try
        {
            Assert.True(b.Predicted.Stride >= b.Sim.StateSize);
            Assert.Equal(a.Predicted.Stride, b.Predicted.Stride);
            a.Step(default, 1);
            b.Step(default, 1);
            SameHistory(a.Predicted, b.Predicted);
            Assert.Equal(a.CaptureFailures, b.CaptureFailures);
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void UnaddressableLimitIsRejectedBeforeAllocatingEvenWithSmallInitialState()
    {
        var sim = NetScene.Build(1);
        try
        {
            var settings = Settings(32 * 1024 * 1024, 64, true);
            long before = PyMemory.Live;
            Assert.Throws<ArgumentOutOfRangeException>(() => VehicleNetClient.Create(sim, settings, 0));
            Assert.Equal(before, PyMemory.Live);
            Assert.True(sim.IsActive(0));
        }
        finally { sim.Dispose(); }
    }

    static int remaining;
    static int released;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment) => --remaining == 0 ? null : NativeMemory.AlignedAlloc(bytes, alignment);

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p)
    {
        released++;
        NativeMemory.AlignedFree(p);
    }

    [Fact]
    public void WarmPredictionReusesExpandedHistoryWithoutAllocating()
    {
        var c = Client(true, 128 * 1024);
        try
        {
            int initial = c.Predicted.Stride;
            AddProps(ref c, 0, 24);
            for (int t = 1; t <= 60; t++) c.Step(default, t);
            Assert.True(c.Predicted.Stride > initial);
            remaining = int.MaxValue;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            long managed;
            try
            {
                managed = GC.GetAllocatedBytesForCurrentThread();
                for (int t = 61; t <= 180; t++) c.Step(default, t);
                managed = GC.GetAllocatedBytesForCurrentThread() - managed;
            }
            finally { PyMemory.ResetAllocator(); }
            Assert.Equal(0, managed);
            Assert.Equal(int.MaxValue, remaining);
            Assert.Equal(0, c.CaptureFailures);
        }
        finally { c.Dispose(); }
    }

    [Fact]
    public void ShortCaptureLeavesTheWholeDestinationUntouched()
    {
        var c = Client(true, 128 * 1024);
        try
        {
            AddProps(ref c, 0, 24);
            c.Step(default, 1);
            var dst = new Span<byte>(c.Predicted.Data.Ptr, c.Sim.StateSize);
            dst.Fill(0xBA);
            Assert.Equal(-1, c.Sim.Capture(c.Predicted.Data.Ptr, dst.Length - 1));
            Assert.False(dst.ContainsAnyExcept((byte)0xBA));
            Assert.Equal(dst.Length, c.Sim.Capture(c.Predicted.Data.Ptr, dst.Length));
            Assert.True(VehicleSim.Read(c.Predicted.Data.Ptr, dst.Length, out var header));
            Assert.Equal(c.Sim.World.SnapshotSize, header.WorldBytes);
            byte* expected = c.Predicted.Data.Ptr + c.Predicted.Stride;
            c.Sim.World.Capture(expected);
            Assert.True(dst.Slice(VehicleSim.HeaderBytes, header.WorldBytes).SequenceEqual(new ReadOnlySpan<byte>(expected, header.WorldBytes)));
        }
        finally { c.Dispose(); }
    }

    [Fact]
    public void FailedGrowthRetainsAllLiveTicksAndRecoveryNeedsOneAllocation()
    {
        long starting = PyMemory.Live;
        var c = Client(true, 128 * 1024);
        try
        {
            for (int t = 1; t <= 30; t++) c.Step(default, t);
            for (int i = 0; i < 256; i++)
                c.Sim.World.AddSpan(new ModeSpan { Body = 1, StartTick = 1000, EndTick = 1200, SetMode = Modes.NoGravity });
            var previous = new ReadOnlySpan<byte>(c.Predicted.Data.Ptr, c.Predicted.Data.Length).ToArray();
            long before = PyMemory.Live;
            remaining = 1;
            released = 0;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            try
            {
                Assert.Throws<OutOfMemoryException>(() => c.Step(default, 31));
            }
            finally { PyMemory.ResetAllocator(); }
            Assert.Equal(0, released);
            Assert.Equal(before, PyMemory.Live);
            Assert.True(new ReadOnlySpan<byte>(c.Predicted.Data.Ptr, c.Predicted.Data.Length).SequenceEqual(previous));
            for (int t = 24; t <= 30; t++) Assert.True(c.Predicted.Has(t));
            remaining = 2;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            try { c.Step(default, 32); }
            finally { PyMemory.ResetAllocator(); }
            Assert.Equal(1, remaining);
            Assert.True(c.Predicted.Has(32));
            Assert.True(c.Predicted.Stride * c.Predicted.Capacity > previous.Length);
        }
        finally { c.Dispose(); }
        Assert.Equal(starting, PyMemory.Live);
    }
}
