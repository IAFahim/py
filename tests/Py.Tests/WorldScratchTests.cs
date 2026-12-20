using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class WorldScratchTests
{
    static long requested;
    static long releases;
    static long allocations;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment)
    {
        Interlocked.Add(ref requested, (long)bytes);
        Interlocked.Increment(ref allocations);
        return NativeMemory.AlignedAlloc(bytes, alignment);
    }

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p)
    {
        Interlocked.Increment(ref releases);
        NativeMemory.AlignedFree(p);
    }

    static World Scene(int capacity, int statics = 1)
    {
        var w = World.Create(capacity);
        w.Solver.SleepVelocity = -1f;
        int sphere = w.Shapes.AddSphere(V3.Zero, 0.5f);
        w.AddStatic(w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity), Pose.Identity, Filter.Default);
        for (int i = 1; i < statics; i++)
            w.AddStatic(sphere, new Pose(Q.Identity, new V3(10f + i % 64, 0.5f, i / 64)), Filter.Default);
        w.AddDynamic(sphere, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
        return w;
    }

    [Fact]
    public void RebuildingWideTreesReusesDestinationBuffersAndPreservesAppendedRoots()
    {
        var tree = Bvh.Create(256);
        var wide = default(AlignedBuf<WideNode>);
        var source = default(Buf<int>);
        int* ids = stackalloc int[256];
        Aabb* bounds = stackalloc Aabb[256];
        for (int i = 0; i < 256; i++)
        {
            ids[i] = i;
            bounds[i] = new Aabb(new V3(i, 0, 0), new V3(i + 1, 1, 1));
        }
        try
        {
            tree.BuildIndexed(bounds, ids, 256);
            int n = Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 0);
            Assert.True(n > 1);
            Assert.Equal(n, Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 42));
            var reference = source.AsSpan().ToArray();
            allocations = 0;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            for (int t = 0; t < 50; t++)
            {
                source.Clear();
                wide.Clear();
                tree.BuildIndexed(bounds, ids, 256);
                Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 0);
                Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 42);
            }
            Assert.Equal(0, allocations);
            Assert.True(source.AsSpan().SequenceEqual(reference));
            for (int i = 0; i < n; i++)
            for (int j = 0; j < 4; j++)
            {
                int lane = 4 * i + j;
                Assert.Equal(source[lane], source[lane + 4 * n]);
                int count = wide.Ptr[i].Count[j];
                Assert.Equal(count, wide.Ptr[i + n].Count[j]);
                Assert.Equal(wide.Ptr[i].Child[j] + (count > 0 ? 42 : 0), wide.Ptr[i + n].Child[j]);
                if (count > 0) Assert.Equal(tree.Nodes[source[lane]].First, wide.Ptr[i].Child[j]);
            }
        }
        finally
        {
            PyMemory.ResetAllocator();
            source.Dispose();
            wide.Dispose();
            tree.Dispose();
        }
    }

    [Theory]
    [InlineData(16, 1, 82000)]
    [InlineData(16, 4, 110000)]
    [InlineData(1024, 1, 360000)]
    public void SmallScenesStayWithinNativeBudgetAndReuseAllScratch(int capacity, int workers, int budget)
    {
        requested = allocations = releases = 0;
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        World w = default;
        try
        {
            w = Scene(capacity);
            for (int t = 0; t < 16; t++) w.Step(workers);
            var shared = w.Jobs(out _, out _, out _, out _);
            for (int k = 0; k < workers; k++) Assert.True(shared->Scratch[k].Keys.IsCreated);
            Assert.Equal(1, w.ContactPointCount);
            Assert.InRange(requested, 1, budget);
            long before = allocations;
            long managed = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 64; t++) w.Step(workers);
            managed = GC.GetAllocatedBytesForCurrentThread() - managed;
            Assert.Equal(0, managed);
            Assert.Equal(before, allocations);
            Assert.Equal(1, w.ContactPointCount);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
        Assert.Equal(allocations, releases);
    }

    [Fact]
    public void WarmColliderTracksAllocateNothingForEditsOrSimulation()
    {
        var w = Scene(16);
        try
        {
            int sphere = w.Bodies[1].Shape;
            int box = w.Shapes.AddBox(default, new V3(0.5f), Q.Identity);
            int support = w.Bodies[0].Shape;
            int shortSupport = w.Shapes.AddBox(V3.Up * -0.5f, new V3(1f, 0.5f, 1f), Q.Identity);
            int kinematic = w.AddKinematic(box, new Pose(Q.Identity, V3.Right * 8f), Filter.Default);
            for (int i = 0; i < 64; i++)
            {
                w.TrySetCollider(0, i % 2 == 0 ? support : shortSupport, 0, Filter.Default);
                w.TrySetCollider(1, i % 2 == 0 ? box : sphere, 0, Filter.Default);
                w.TrySetCollider(kinematic, i % 2 == 0 ? sphere : box, 0, Filter.Default);
                w.Step();
            }
            allocations = 0;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            long before = GC.GetAllocatedBytesForCurrentThread();
            bool changed = true;
            for (int i = 0; i < 256; i++)
            {
                changed &= w.TrySetCollider(0, i % 2 == 0 ? support : shortSupport, 0, Filter.Default);
                changed &= w.TrySetCollider(1, i % 2 == 0 ? box : sphere, 0, Filter.Default);
                changed &= w.TrySetCollider(kinematic, i % 2 == 0 ? sphere : box, 0, Filter.Default);
                w.Step();
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(changed);
            Assert.Equal(0L, bytes);
            Assert.Equal(0L, allocations);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
    }

    [Fact]
    public void ReusingAContactSlotAllocatesNothingAfterWarmup()
    {
        var w = Scene(16);
        try
        {
            w.BodyRef(0).Flags |= BodyFlags.ReportContacts;
            var body = w.Bodies[1];
            var motion = w.Motions[1];
            w.Step();
            for (int i = 0; i < 8; i++)
            {
                w.Remove(1);
                w.Revive(1, body, motion);
                w.Step();
            }
            allocations = 0;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            long before = GC.GetAllocatedBytesForCurrentThread();
            bool revived = true;
            for (int i = 0; i < 128; i++)
            {
                w.AddPush(new Push { Body = 1, VelocityChange = V3.Up });
                w.AddSpan(new ModeSpan { Body = 1, EndTick = w.Tick + 1, SetMode = Modes.NoCollide });
                w.Remove(1);
                revived &= w.Revive(1, body, motion);
                w.Step();
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(revived);
            Assert.Equal(0L, bytes);
            Assert.Equal(0L, allocations);
            Assert.Equal(2, w.Events.Length);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
    }

    [Fact]
    public void StaticBodiesDoNotNeedSolverStates()
    {
        var w = Scene(4096, 4095);
        try
        {
            w.UpdateBroadphase();
            requested = 0;
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            w.Step();
            Assert.Equal(1, w.ContactPointCount);
            Assert.InRange(requested, 1, 220000);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
    }

    [Fact]
    public void GrowingContactAndWorkerBuffersRetainIndependentResults()
    {
        var one = Scene(16);
        var many = Scene(16);
        try
        {
            for (int count = 1; count <= 256; count *= 2)
            {
                for (int i = one.BodyCount - 1; i < count; i++)
                {
                    var pose = new Pose(Q.Identity, new V3(i % 16 * 1.5f, 0.5f, i / 16 * 1.5f));
                    one.AddDynamic(one.Bodies[1].Shape, pose, 1f, Filter.Default);
                    many.AddDynamic(many.Bodies[1].Shape, pose, 1f, Filter.Default);
                }
                one.Step();
                many.Step(Math.Min(count, 4));
                Assert.Equal(count, many.ContactPointCount);
                Assert.Equal(one.Digest(), many.Digest());
                Assert.Equal(0, many.PairPathMismatches(512));
            }
            many.Remove(0);
            many.Step(2);
            Assert.Equal(0, many.ContactPointCount);
            Assert.Equal(0, many.BlockCount);
            for (int c = 0; c <= World.MaxColors; c++) Assert.Equal(0, many.ColorLaneCount(c));
            Assert.Equal(256, one.ContactPointCount);
        }
        finally
        {
            one.Dispose();
            many.Dispose();
        }
    }

    [Fact]
    public void SmallWorldStartsWithRoomForCommandsAndAddsMeshStorageOnDemand()
    {
        requested = allocations = releases = 0;
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        World w = default;
        try
        {
            w = World.Create(16);
            w.Gravity = default;
            w.Solver.SleepVelocity = -1f;
            int sphere = w.Shapes.AddSphere(default, 0.25f);
            w.AddStatic(sphere, Pose.Identity, Filter.Default);
            for (int i = 1; i <= 8; i++)
                w.AddDynamic(sphere, new Pose(Q.Identity, V3.Right * i), 1f, Filter.Default);
            w.Step();
            Assert.Equal(0, w.ContactPointCount);
            Assert.InRange(requested, 1, 37500);
            long before = allocations;
            for (int i = 0; i < 120; i++) w.Step();
            Assert.Equal(before, allocations);
            w.AddPush(new Push { Body = 1, Impulse = V3.Up });
            w.AddSpan(new ModeSpan { Body = 2, SetMode = Modes.NoCollide, StartTick = w.Tick, EndTick = w.Tick + 2 });
            Assert.Equal(before, allocations);
            w.Step();
            Assert.True(w.MotionRef(1).Linear.y > 0f);
            Assert.Equal(Modes.NoCollide, w.BodyRef(2).Mode & Modes.NoCollide);
            int mesh = w.Shapes.AddMesh(new V3[] { V3.Zero, V3.Right, V3.Forward }, new[] { 0, 2, 1 });
            int terrain = w.AddStatic(mesh, new Pose(Q.Identity, V3.Up * 10), Filter.Default);
            w.UpdateBroadphase();
            Assert.True(w.CastRay(new RayInput(new V3(0.2f, 11, 0.2f), new V3(0.2f, 9, 0.2f), Filter.Default), out RayHit hit));
            Assert.Equal(terrain, hit.Body);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
        Assert.Equal(allocations, releases);
    }

    [Fact]
    public void ContactSplitsOnlyCoverParallelSolverWorkAndCanBeReused()
    {
        var one = Scene(512);
        var many = Scene(512);
        try
        {
            for (int i = 1; i < 400; i++)
            {
                var pose = new Pose(Q.Identity, new V3(i % 20 * 1.5f, 0.5f, i / 20 * 1.5f));
                one.AddDynamic(one.Bodies[1].Shape, pose, 1f, Filter.Default);
                many.AddDynamic(many.Bodies[1].Shape, pose, 1f, Filter.Default);
            }
            int* first = null;
            foreach (int workers in new[] { 1, 4, 1, 4 })
            {
                one.Step();
                many.Step(workers);
                Assert.Equal(one.Digest(), many.Digest());
                var jobs = many.Jobs(out _, out _, out _, out _);
                if (workers == 1)
                {
                    Assert.Equal(0, jobs->Tail);
                    Assert.True(jobs->ColorSplit == null);
                }
                else
                {
                    Assert.Equal(1, jobs->Tail);
                    Assert.Equal(workers, jobs->SplitWidth);
                    Assert.True(jobs->ColorSplit != null);
                    if (first == null) first = jobs->ColorSplit;
                    Assert.True(first == jobs->ColorSplit);
                    Assert.Equal(0, first[0]);
                    Assert.Equal(many.BlockCount, first[workers]);
                }
            }
            many.Remove(0);
            many.Step(4);
            var empty = many.Jobs(out _, out _, out _, out _);
            Assert.Equal(0, empty->Tail);
            Assert.True(empty->ColorSplit == null);
        }
        finally
        {
            one.Dispose();
            many.Dispose();
        }
    }
}
