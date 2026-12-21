using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class DeterminismTests
{
    const int Characters = 100;
    const int Ticks = 300;

    static ulong Run(int contexts, int batchSize, Func<int, int[]>? order, Func<int, int[]>? assign, out int grounded, out int parented)
    {
        using var t = new Town(Characters, contexts);
        int batches = batchSize <= 0 ? 1 : (Characters + batchSize - 1) / batchSize;
        var o = order?.Invoke(batches);
        var a = assign?.Invoke(batches);
        for (int i = 0; i < Ticks; i++) t.Step(batchSize, o, a);
        grounded = 0;
        parented = 0;
        for (int i = 0; i < t.Count; i++)
        {
            if (t.R.S(i).IsGrounded) grounded++;
            if (t.R.S(i).Parent >= 0) parented++;
        }
        return t.Digest();
    }

    static int[] Reverse(int n)
    {
        var a = new int[n];
        for (int i = 0; i < n; i++) a[i] = n - 1 - i;
        return a;
    }

    static int[] Shuffle(int n)
    {
        var a = new int[n];
        for (int i = 0; i < n; i++) a[i] = i;
        uint s = 12345;
        for (int i = n - 1; i > 0; i--)
        {
            s = s * 1664525u + 1013904223u;
            int j = (int)(s % (uint)(i + 1));
            (a[i], a[j]) = (a[j], a[i]);
        }
        return a;
    }

    [Fact]
    public void SameSceneTwiceIsBitIdentical()
    {
        ulong a = Run(1, 0, null, null, out int g, out _);
        ulong b = Run(1, 0, null, null, out _, out _);
        Assert.Equal(a, b);
        Assert.True(g > Characters / 2);
    }

    [Fact]
    public void ScopedQueriesMatchWholeWorldQueries()
    {
        ulong scoped = Run(1, 0, null, null, out int g, out _);
        using var t = new Town(Characters, 1);
        t.Contexts[0].UseWorldQueries = true;
        for (int i = 0; i < Ticks; i++) t.Step(0, null, null);
        Assert.Equal(scoped, t.Digest());
        Assert.True(g > Characters / 2);
    }

    [Fact]
    public void GenericQuerySourceMatchesScopedQueries()
    {
        ulong scoped = Run(1, 0, null, null, out int g, out _);
        using var t = new Town(Characters, 1);
        t.GenericQueries = true;
        for (int i = 0; i < Ticks; i++) t.Step(0, null, null);
        Assert.Equal(scoped, t.Digest());
        Assert.True(g > Characters / 2);
    }

    [Fact]
    public void RangeSplitTickWorkIsBitIdentical()
    {
        ulong whole = Run(1, 0, null, null, out int g, out _);
        using var t = new Town(Characters, 1);
        t.SplitChunk = 7;
        for (int i = 0; i < Ticks; i++) t.Step(0, null, null);
        Assert.Equal(whole, t.Digest());
        Assert.True(g > Characters / 2);
    }

    [Fact]
    public void TreeHistoryDoesNotChangeResults()
    {
        ulong refit = Run(1, 0, null, null, out int g, out _);
        using var t = new Town(Characters, 1);
        t.RebuildTree = true;
        for (int i = 0; i < Ticks; i++) t.Step(0, null, null);
        Assert.Equal(refit, t.Digest());
        Assert.True(g > Characters / 2);
    }

    [Fact]
    public void ScopedQueriesMatchWithATinyMargin()
    {
        ulong scoped = Run(1, 0, null, null, out _, out _);
        using var t = new Town(Characters, 1);
        t.Contexts[0].QueryMargin = 0f;
        for (int i = 0; i < Ticks; i++) t.Step(0, null, null);
        Assert.Equal(scoped, t.Digest());
        Assert.True(t.Contexts[0].RegionGathers > (long)Characters * Ticks);
    }

    [Fact]
    public void ScopedQueriesMatchWithTheOldWideMargin()
    {
        using var narrow = new Town(Characters, 1);
        using var wide = new Town(Characters, 1);
        wide.Contexts[0].QueryMargin = 0.75f;
        for (int i = 0; i < Ticks; i++)
        {
            narrow.Step(0, null, null);
            wide.Step(0, null, null);
        }
        Assert.Equal(wide.Digest(), narrow.Digest());
        Assert.True(narrow.Contexts[0].RegionGathers > wide.Contexts[0].RegionGathers);
    }

    [Fact]
    public void ReversedUpdateOrderIsBitIdentical()
    {
        ulong a = Run(1, 0, null, null, out _, out _);
        ulong b = Run(1, 1, Reverse, null, out _, out _);
        Assert.Equal(a, b);
    }

    [Fact]
    public void ShuffledBatchesAcrossContextsAreBitIdentical()
    {
        ulong a = Run(1, 0, null, null, out _, out _);
        ulong b = Run(4, 7, Shuffle, n => { var s = Shuffle(n); for (int i = 0; i < n; i++) s[i] %= 4; return s; }, out _, out _);
        Assert.Equal(a, b);
    }

    [Fact]
    public void ThreadsGiveSameResultAsOneThread()
    {
        ulong a = Run(1, 0, null, null, out _, out _);
        using var t = new Town(Characters, 4);
        int batchSize = 25;
        for (int k = 0; k < Ticks; k++)
        {
            t.SetInputs();
            t.R.PhysicsStep();
            t.R.System.BeginTick(t.R.World);
            var tt = t;
            Parallel.For(0, 4, c =>
            {
                for (int i = c * batchSize; i < Math.Min(tt.Count, (c + 1) * batchSize); i++)
                {
                    var s = tt.R.System.StepFor(tt.R.W, tt.R.Sys, tt.Contexts + c, i, Rig.Dt);
                    var env = new PyCharacterWorld(tt.R.W, tt.R.Sys);
                    CharacterUpdate.UpdateCharacter(ref tt.Rules, ref env, ref s);
                }
            });
            t.R.System.ApplyDeferredOrdered(ref t.R.World, t.Contexts, 4);
            t.R.System.WriteBack(ref t.R.World);
            t.R.World.UpdateBroadphase();
            t.TickIndex++;
        }
        Assert.Equal(a, t.Digest());
    }

    [Fact]
    public void SplitDeferredApplyMatchesOrderedApply()
    {
        ulong a = Run(1, 0, null, null, out _, out _);
        using var t = new Town(Characters, 4);
        var assign = Shuffle(4);
        long impulses = 0;
        const int Parts = 3;
        int per = (Characters + Parts - 1) / Parts;
        for (int k = 0; k < Ticks; k++)
        {
            t.SetInputs();
            t.R.PhysicsStep();
            t.R.System.BeginTick(t.R.World);
            var tt = t;
            Parallel.For(0, 4, b =>
            {
                int c = assign[b];
                for (int i = b * 25; i < Math.Min(tt.Count, (b + 1) * 25); i++)
                {
                    var s = tt.R.System.StepFor(tt.R.W, tt.R.Sys, tt.Contexts + c, i, Rig.Dt);
                    var env = new PyCharacterWorld(tt.R.W, tt.R.Sys);
                    CharacterUpdate.UpdateCharacter(ref tt.Rules, ref env, ref s);
                }
            });
            for (int c = 0; c < 4; c++) impulses += t.Contexts[c].Deferred.Length;
            Parallel.For(0, Parts, w =>
            {
                int s0 = Math.Min(tt.Count, w * per), s1 = Math.Min(tt.Count, s0 + per);
                tt.R.System.ApplyDeferredRange(ref tt.R.World, tt.Contexts, 4, s0, s1, w == Parts - 1);
                tt.R.System.WriteBack(ref tt.R.World, s0, s1);
            });
            t.R.System.FinishDeferred(t.Contexts, 4);
            for (int c = 0; c < 4; c++) Assert.Equal(0, t.Contexts[c].Deferred.Length);
            for (int i = 0; i < t.R.System.DeferredRanges.Length; i++) Assert.Equal(0, t.R.System.DeferredRanges.Ptr[i].Count);
            t.R.World.UpdateBroadphase();
            t.TickIndex++;
        }
        Assert.True(impulses > 0);
        Assert.Equal(a, t.Digest());
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RollbackAndResimulateIsBitIdentical(bool packStatefulHits)
    {
        using var t = new Town(Characters, 1);
        for (int i = 0; i < 100; i++) t.Step();
        var snap = new CharacterSnapshot(packStatefulHits);
        var bodies = new Buf<Body>(t.R.World.Bodies.Length);
        var motions = new Buf<Py.Motion>(t.R.World.Motions.Length);
        t.R.System.Save(ref snap);
        bodies.CopyFrom(t.R.World.Bodies);
        motions.CopyFrom(t.R.World.Motions);
        long saved = t.TickIndex;
        for (int i = 0; i < 60; i++) t.Step();
        ulong straight = t.Digest();

        t.R.System.Restore(snap);
        t.R.World.Bodies.CopyFrom(bodies);
        t.R.World.Motions.CopyFrom(motions);
        t.R.World.UpdateBroadphase();
        t.TickIndex = saved;
        for (int i = 0; i < 60; i++) t.Step();
        Assert.Equal(straight, t.Digest());

        snap.Dispose();
        bodies.Dispose();
        motions.Dispose();
    }

    [Fact]
    public void SceneIsLively()
    {
        using var t = new Town(Characters, 1);
        var start = new V3[t.Count];
        for (int i = 0; i < t.Count; i++) start[i] = t.R.S(i).Pose.pos;
        var boxStart = new V3[t.R.World.Bodies.Length];
        for (int i = 0; i < boxStart.Length; i++) boxStart[i] = t.R.BodyOf(i).Pose.pos;
        int jumped = 0, rode = 0, pushed = 0;
        float travelled = 0f;
        for (int k = 0; k < Ticks; k++)
        {
            t.Step();
            for (int i = 0; i < t.Count; i++)
            {
                if (t.R.S(i).Pose.pos.y > 0.8f && t.R.S(i).Parent < 0) jumped |= 1 << (i % 30);
                if (t.R.S(i).Parent >= 0) rode++;
            }
        }
        for (int i = 0; i < t.Count; i++) travelled += M.Length(t.R.S(i).Pose.pos - start[i]);
        for (int i = 0; i < boxStart.Length; i++)
            if (BodyMath.IsDynamic(t.R.World, i) && M.Length(t.R.BodyOf(i).Pose.pos - boxStart[i]) > 0.5f) pushed++;
        int grounded = 0;
        for (int i = 0; i < t.Count; i++) if (t.R.S(i).IsGrounded) grounded++;
        Assert.True(grounded > t.Count / 2, $"grounded {grounded}");
        Assert.True(travelled / t.Count > 3f, $"travelled {travelled / t.Count}");
        Assert.True(jumped != 0);
        Assert.True(rode > 0, $"rode {rode}");
        Assert.True(pushed > 0, $"pushed {pushed}");
        for (int i = 0; i < t.Count; i++)
        {
            var p = t.R.S(i).Pose.pos;
            Assert.True(p.y > -0.05f && p.y < 3f, $"character {i} at y {p.y}");
        }
    }

    [Fact]
    public void WarmTicksAllocateNothing()
    {
        using var t = new Town(Characters, 1);
        for (int i = 0; i < 60; i++) t.Step();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) t.Step();
        long after = GC.GetAllocatedBytesForCurrentThread();
        Assert.Equal(0L, after - before);
    }
}
