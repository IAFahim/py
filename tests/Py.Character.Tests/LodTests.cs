using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class LodTests
{
    const int Characters = 100;
    const int Ticks = 300;

    sealed class Field : IDisposable
    {
        public Rig R = new Rig();
        public Buf<BasicInput> Inputs = new Buf<BasicInput>(8);
        public BasicRules Rules;

        public Field()
        {
            Rules = BasicRules.Create(Inputs);
            R.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(400f, 1f, 400f), Motion3.Static);
        }

        public int Add(V3 pos)
        {
            int c = R.Character(pos, Q.Identity);
            Inputs.Add(default);
            Rules.Inputs = Inputs;
            return c;
        }

        public void Run(int ticks)
        {
            for (int i = 0; i < ticks; i++) R.Tick(ref Rules);
        }

        public void Dispose()
        {
            Inputs.Dispose();
            R.Dispose();
        }
    }

    static ulong RunTown(int ticks)
    {
        using var t = new Town(Characters, 1) { Lod = true };
        for (int i = 0; i < ticks; i++) t.Step();
        return t.Digest();
    }

    [Fact]
    public void LodIsOffByDefault()
    {
        using var f = new Field();
        int c = f.Add(default);
        Assert.Equal(0, f.R.System.Lods.Length);
        f.R.System.SetUpdateEvery(c, 1);
        Assert.Equal(0, f.R.System.Lods.Length);
        Assert.Equal(1, f.R.System.UpdateEvery(c));
        f.Run(10);
        Assert.Equal(0, f.R.Context.Skips);
    }

    [Fact]
    public void EveryOneOnEveryCharacterMatchesOff()
    {
        using var off = new Town(Characters, 1);
        using var on = new Town(Characters, 1);
        for (int i = 0; i < Characters; i++) on.R.System.SetUpdateEvery(i, 2);
        for (int i = 0; i < Characters; i++) on.R.System.SetUpdateEvery(i, 1);
        Assert.Equal(Characters, on.R.System.Lods.Length);
        for (int i = 0; i < Ticks; i++)
        {
            off.Step();
            on.Step();
        }
        Assert.Equal(off.Digest(), on.Digest());
        Assert.Equal(0, on.Contexts[0].Skips);
    }

    [Fact]
    public void FarCharactersSpreadAcrossTicks()
    {
        using var f = new Field();
        for (int i = 0; i < 16; i++) f.Add(new V3(i * 3f, 0f, 0f));
        for (int i = 0; i < 16; i++) f.R.System.SetUpdateEvery(i, 4);
        f.Run(8);
        for (int k = 0; k < 8; k++)
        {
            long before = f.R.Context.Skips;
            f.Run(1);
            Assert.Equal(12, f.R.Context.Skips - before);
        }
    }

    [Fact]
    public void SkippedCharacterHoldsAndCatchesUpWithTheAccumulatedStep()
    {
        using var near = new Field();
        using var far = new Field();
        int a = near.Add(default), b = far.Add(default);
        near.Run(10);
        far.Run(10);
        far.R.System.SetUpdateEvery(b, 4);
        near.Inputs.Ptr[a].Move = V3.Forward;
        far.Inputs.Ptr[b].Move = V3.Forward;
        int turns = 0;
        for (int k = 0; k < 120; k++)
        {
            var before = far.R.S(b).Pose;
            long skips = far.R.Context.Skips;
            near.Run(1);
            far.Run(1);
            if (far.R.Context.Skips != skips) Assert.Equal(before.pos, far.R.S(b).Pose.pos);
            else
            {
                turns++;
                if (turns > 1) Assert.Equal(Rig.Dt * 4f, far.R.S(b).LastDt);
            }
        }
        Assert.Equal(30, turns);
        Assert.True(far.R.S(b).IsGrounded);
        Near.Eq(far.R.S(b).Pose.pos, near.R.S(a).Pose.pos, 0.6f);
        Near.Eq(far.R.S(b).RelativeVelocity, near.R.S(a).RelativeVelocity, 0.05f);
    }

    [Fact]
    public void SwitchingNearAndFarKeepsElapsedTime()
    {
        using var f = new Field();
        int c = f.Add(default);
        f.Run(10);
        f.Inputs.Ptr[c].Move = V3.Forward;
        f.R.System.SetUpdateEvery(c, 8);
        f.Run(5);
        Assert.Equal(4, f.R.Context.Skips);
        Assert.Equal(3, f.R.System.Lods.Ptr[c].Waited);
        var held = f.R.S(c).Pose.pos;
        f.R.System.SetUpdateEvery(c, 1);
        Assert.Equal(1, f.R.System.UpdateEvery(c));
        f.Run(1);
        Assert.Equal(4, f.R.Context.Skips);
        Assert.Equal(Rig.Dt * 4f, f.R.S(c).LastDt);
        Assert.NotEqual(held, f.R.S(c).Pose.pos);
        f.Run(10);
        Assert.Equal(4, f.R.Context.Skips);
        Assert.Equal(Rig.Dt, f.R.S(c).LastDt);
        f.R.System.SetUpdateEvery(c, 4);
        f.R.System.SetUpdateEvery(c, 4);
        f.Run(40);
        Assert.Equal(34, f.R.Context.Skips);
    }

    [Fact]
    public void FlappingIntervalsNeverStarveACharacter()
    {
        using var f = new Field();
        int c = f.Add(default);
        f.Run(4);
        long turnsBefore = 0;
        int longest = 0, gap = 0;
        for (int k = 0; k < 200; k++)
        {
            f.R.System.SetUpdateEvery(c, k % 2 == 0 ? 2 : 4);
            long skips = f.R.Context.Skips;
            f.Run(1);
            if (f.R.Context.Skips == skips)
            {
                turnsBefore++;
                gap = 0;
            }
            else longest = Math.Max(longest, ++gap);
        }
        Assert.True(longest < 4, $"longest gap {longest}");
        Assert.True(turnsBefore > 40);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(4)]
    [InlineData(8)]
    public void FastFarCharacterNeverTunnelsThroughAThinWall(int every)
    {
        using var f = new Field();
        f.Rules.Control.GroundMaxSpeed = 30f;
        f.Rules.Control.GroundedMovementSharpness = 100f;
        const float wallX = 6f;
        f.R.Box(new V3(wallX, 1.5f, 0f), Q.Identity, new V3(0.1f, 3f, 20f), Motion3.Static);
        int[] cs = new int[5];
        for (int i = 0; i < cs.Length; i++) cs[i] = f.Add(new V3(0f, 0f, i * 2f - 4f));
        f.Run(5);
        for (int i = 0; i < cs.Length; i++)
        {
            f.R.System.SetUpdateEvery(cs[i], every);
            f.Inputs.Ptr[cs[i]].Move = V3.Right;
        }
        float maxX = 0f;
        for (int k = 0; k < 120; k++)
        {
            f.Run(1);
            for (int i = 0; i < cs.Length; i++)
            {
                var p = f.R.S(cs[i]).Pose.pos;
                maxX = MathF.Max(maxX, p.x);
                Assert.True(p.x < wallX - 0.05f - 0.5f + 0.01f, $"character {i} at x {p.x}, every {every}");
                Assert.True(p.y > -0.05f && p.y < 1f, $"character {i} at y {p.y}");
            }
        }
        Assert.True(maxX > wallX - 0.7f, $"max x {maxX}");
    }

    [Fact]
    public void ParentedCharacterUpdatesEveryTick()
    {
        using var f = new Field();
        int lift = f.R.Box(new V3(20f, 0.25f, 0f), Q.Identity, new V3(4f, 0.5f, 4f), Motion3.Kinematic, tracked: true);
        int c = f.Add(new V3(20f, 0.5f, 0f));
        f.Run(5);
        Assert.Equal(lift, f.R.S(c).Parent);
        f.R.System.SetUpdateEvery(c, 4);
        f.R.Mot(lift).Linear = new V3(1f, 0f, 0f);
        long skips = f.R.Context.Skips;
        for (int k = 0; k < 40; k++)
        {
            float x = f.R.S(c).Pose.pos.x;
            f.Run(1);
            Assert.True(f.R.S(c).Pose.pos.x > x);
        }
        Assert.Equal(skips, f.R.Context.Skips);
        Assert.Equal(lift, f.R.S(c).Parent);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void FarCharacterLandingOnAMovingPlatformTakesItsWholeVelocity(int every)
    {
        using var f = new Field();
        int lift = f.R.Box(new V3(20f, 0.25f, 0f), Q.Identity, new V3(8f, 0.5f, 8f), Motion3.Kinematic, tracked: true);
        f.R.Mot(lift).Linear = new V3(1f, 0f, 0f);
        int c = f.Add(new V3(20f, 2f, 0f));
        f.R.System.SetUpdateEvery(c, every);
        long skips = f.R.Context.Skips;
        for (int k = 0; k < 200 && f.R.S(c).Parent != lift; k++) f.Run(1);
        Assert.Equal(lift, f.R.S(c).Parent);
        Assert.Equal(every > 1, f.R.Context.Skips > skips);
        Assert.InRange(f.R.S(c).ParentVelocity.x, 0.99f, 1.01f);
    }

    [Fact]
    public void TownWithLodIsDeterministicAndSkips()
    {
        ulong a = RunTown(Ticks);
        ulong b = RunTown(Ticks);
        Assert.Equal(a, b);
        using var t = new Town(Characters, 1) { Lod = true };
        for (int i = 0; i < Ticks; i++) t.Step();
        Assert.True(t.Contexts[0].Skips > Characters * Ticks / 4, $"skips {t.Contexts[0].Skips}");
        for (int i = 0; i < t.Count; i++)
        {
            var p = t.R.S(i).Pose.pos;
            Assert.True(p.y > -0.05f && p.y < 5f, $"character {i} at y {p.y}");
        }
    }

    [Fact]
    public void ShuffledBatchesAcrossContextsAreBitIdentical()
    {
        ulong a = RunTown(Ticks);
        using var t = new Town(Characters, 4) { Lod = true };
        var order = new[] { 3, 0, 12, 7, 1, 9, 14, 2, 5, 11, 4, 13, 6, 10, 8 };
        var assign = new int[order.Length];
        for (int i = 0; i < assign.Length; i++) assign[i] = (i * 3) % 4;
        for (int i = 0; i < Ticks; i++) t.Step(7, order, assign);
        Assert.Equal(a, t.Digest());
    }

    [Fact]
    public void FourThreadsGiveSameResultAsOne()
    {
        ulong a = RunTown(Ticks);
        using var t = new Town(Characters, 4) { Lod = true };
        int batchSize = 25;
        for (int k = 0; k < Ticks; k++)
        {
            t.SetInputs();
            t.SetLod();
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

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RollbackAndResimulateIsBitIdentical(bool packStatefulHits)
    {
        using var t = new Town(Characters, 1) { Lod = true };
        for (int i = 0; i < 101; i++) t.Step();
        var snap = new CharacterSnapshot(packStatefulHits);
        var bodies = new Buf<Body>(t.R.World.Bodies.Length);
        var motions = new Buf<Py.Motion>(t.R.World.Motions.Length);
        t.R.System.Save(ref snap);
        Assert.Equal(Characters, snap.Lods.Length);
        bodies.CopyFrom(t.R.World.Bodies);
        motions.CopyFrom(t.R.World.Motions);
        long saved = t.TickIndex;
        var lods = new CharacterLod[Characters];
        for (int i = 0; i < Characters; i++) lods[i] = t.R.System.Lods.Ptr[i];
        for (int i = 0; i < 61; i++) t.Step();
        ulong straight = t.Digest();

        t.R.System.Restore(snap);
        t.R.World.Bodies.CopyFrom(bodies);
        t.R.World.Motions.CopyFrom(motions);
        t.R.World.UpdateBroadphase();
        t.TickIndex = saved;
        for (int i = 0; i < Characters; i++) Assert.Equal(lods[i], t.R.System.Lods.Ptr[i]);
        for (int i = 0; i < 61; i++) t.Step();
        Assert.Equal(straight, t.Digest());

        snap.Dispose();
        bodies.Dispose();
        motions.Dispose();
    }

    [Fact]
    public void RestoringASnapshotFromBeforeLodTurnsItOff()
    {
        using var f = new Field();
        int c = f.Add(default);
        var snap = default(CharacterSnapshot);
        f.R.System.Save(ref snap);
        f.R.System.SetUpdateEvery(c, 4);
        Assert.Equal(1, f.R.System.Lods.Length);
        f.R.System.Restore(snap);
        Assert.Equal(0, f.R.System.Lods.Length);
        Assert.Equal(1, f.R.System.UpdateEvery(c));
        snap.Dispose();
    }

    [Fact]
    public void RemoveKeepsLodWithItsCharacter()
    {
        using var f = new Field();
        int a = f.Add(default);
        int b = f.Add(new V3(5f, 0f, 0f));
        f.R.System.SetUpdateEvery(b, 8);
        f.Run(3);
        var moved = f.R.System.Lods.Ptr[b];
        f.R.System.Remove(a);
        Assert.Equal(1, f.R.System.Lods.Length);
        Assert.Equal(moved, f.R.System.Lods.Ptr[0]);
        Assert.Equal(8, f.R.System.UpdateEvery(0));
        int c = f.Add(new V3(10f, 0f, 0f));
        Assert.Equal(2, f.R.System.Lods.Length);
        Assert.Equal(1, f.R.System.UpdateEvery(c));
    }

    [Fact]
    public void IntervalIsClamped()
    {
        using var f = new Field();
        int c = f.Add(default);
        f.R.System.SetUpdateEvery(c, 1000);
        Assert.Equal(CharacterSystem.MaxUpdateEvery, f.R.System.UpdateEvery(c));
        f.R.System.SetUpdateEvery(c, -3);
        Assert.Equal(1, f.R.System.UpdateEvery(c));
    }

    [Fact]
    public void WarmTicksAllocateNothing()
    {
        using var t = new Town(Characters, 1) { Lod = true };
        for (int i = 0; i < 60; i++) t.Step();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) t.Step();
        long after = GC.GetAllocatedBytesForCurrentThread();
        Assert.Equal(0L, after - before);
    }
}
