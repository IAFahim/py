using System;
using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Tests;

public unsafe class ScopeTests
{
    const uint Floor = 1u;
    const uint Ball = 2u;

    static World Scene(out int ball, out int floor)
    {
        var w = World.Create(64);
        int box = w.Shapes.AddBox(V3.Zero, new V3(5f, 0.5f, 5f), Q.Identity);
        int sphere = w.Shapes.AddSphere(V3.Zero, 0.5f);
        floor = w.AddStatic(box, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), new Filter(Floor, Ball));
        ball = w.AddDynamic(sphere, new Pose(Q.Identity, new V3(0f, 0.6f, 0f)), 1f, new Filter(Ball, Floor | Ball));
        return w;
    }

    [Fact]
    public void AGhostScopeDropsThroughTheFloorAndEndRestoresTheBaseFilter()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            var authored = w.Bodies[ball].BaseFilter;
            for (int i = 0; i < 30; i++) w.Step();
            float rest = w.Bodies[ball].Pose.pos.y;
            Assert.True(rest > 0.3f);
            s.Begin(7, ball, ScopeSlots.CollidesWith, ScopeOp.AndNot, Floor);
            w.ResolveScopes(ref s);
            Assert.Equal(Ball, w.Bodies[ball].Filter.CollidesWith);
            for (int i = 0; i < 60; i++) w.Step();
            Assert.True(w.Bodies[ball].Pose.pos.y < -1f);
            Assert.True(s.End(7, ball, ScopeSlots.CollidesWith));
            w.ResolveScopes(ref s);
            Assert.True(authored.Equals(w.Bodies[ball].BaseFilter));
            Assert.True(authored.Equals(w.Bodies[ball].Filter));
            Assert.Equal(0, s.Count);
            Assert.Equal(0, s.Bases.Length);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void OverlappingScopesRestoreTheRightValueInEitherEndOrder(bool lowFirst)
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            s.Begin(1, ball, ScopeSlots.BelongsTo, ScopeOp.Set, 8u, order: 0);
            s.Begin(2, ball, ScopeSlots.BelongsTo, ScopeOp.Set, 16u, order: 1);
            s.Begin(1, ball, ScopeSlots.CollidesWith, ScopeOp.AndNot, Floor);
            s.Begin(2, ball, ScopeSlots.CollidesWith, ScopeOp.Or, 64u);
            w.ResolveScopes(ref s);
            Assert.Equal(16u, w.Bodies[ball].BaseFilter.BelongsTo);
            Assert.Equal(Ball | 64u, w.Bodies[ball].Filter.CollidesWith);
            s.End(lowFirst ? 1UL : 2UL);
            w.ResolveScopes(ref s);
            Assert.Equal(lowFirst ? 16u : 8u, w.Bodies[ball].BaseFilter.BelongsTo);
            Assert.Equal(lowFirst ? Floor | Ball | 64u : Ball, w.Bodies[ball].Filter.CollidesWith);
            s.End(lowFirst ? 2UL : 1UL);
            w.ResolveScopes(ref s);
            Assert.Equal(Ball, w.Bodies[ball].Filter.BelongsTo);
            Assert.Equal(Floor | Ball, w.Bodies[ball].Filter.CollidesWith);
            Assert.Equal(0, s.Bases.Length);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void TheResultDoesNotDependOnTheOrderScopesBegan()
    {
        var a = Scopes.Create();
        var b = Scopes.Create();
        var wa = Scene(out int ball, out _);
        var wb = Scene(out _, out _);
        try
        {
            a.BeginFloat(3, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 0.3f);
            a.BeginFloat(9, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 1.7f);
            a.BeginFloat(5, ball, ScopeSlots.GravityFactor, ScopeOp.AddFloat, 0.1f, order: -1);
            b.BeginFloat(5, ball, ScopeSlots.GravityFactor, ScopeOp.AddFloat, 0.1f, order: -1);
            b.BeginFloat(9, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 1.7f);
            b.BeginFloat(3, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 0.3f);
            wa.ResolveScopes(ref a);
            wb.ResolveScopes(ref b);
            float expected = (1f + 0.1f) * 0.3f * 1.7f;
            Assert.Equal(Scopes.FloatBits(expected), Scopes.FloatBits(wa.Motions[ball].GravityFactor));
            Assert.Equal(Scopes.FloatBits(expected), Scopes.FloatBits(wb.Motions[ball].GravityFactor));
            Assert.Equal(a.Digest(), b.Digest());
        }
        finally
        {
            a.Dispose();
            b.Dispose();
            wa.Dispose();
            wb.Dispose();
        }
    }

    [Fact]
    public void AHeldScopeLapsesOneTickAfterItsDriverStopsHoldingIt()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            for (int i = 0; i < 10; i++)
            {
                s.BeginFloat(11, ball, ScopeSlots.GravityFactor, ScopeOp.Set, 0f, until: w.Tick + 1);
                w.ResolveScopes(ref s);
                Assert.Equal(0f, w.Motions[ball].GravityFactor);
                w.Step();
            }
            w.ResolveScopes(ref s);
            Assert.Equal(1f, w.Motions[ball].GravityFactor);
            Assert.Equal(0, s.Count);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void AMaterialOutsideTheTableIsNeverWrittenAndTheBaseSurvives()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            ushort authored = w.Bodies[ball].Material;
            int ice = w.AddMaterial(Material.Default);
            s.Begin(1, ball, ScopeSlots.Material, ScopeOp.Set, (uint)ice);
            w.ResolveScopes(ref s);
            Assert.Equal(ice, w.Bodies[ball].Material);
            s.Begin(2, ball, ScopeSlots.Material, ScopeOp.Add, 5u, order: 1);
            w.ResolveScopes(ref s);
            Assert.Equal(ice, w.Bodies[ball].Material);
            for (int i = 0; i < 5; i++) w.Step();
            s.End(2);
            w.ResolveScopes(ref s);
            Assert.Equal(ice, w.Bodies[ball].Material);
            s.End(1);
            w.ResolveScopes(ref s);
            Assert.Equal(authored, w.Bodies[ball].Material);
            s.Begin(3, ball, ScopeSlots.Material, ScopeOp.Set, (uint)w.Materials.Length);
            w.ResolveScopes(ref s);
            Assert.Equal(authored, w.Bodies[ball].Material);
            s.End(3);
            w.ResolveScopes(ref s);
            Assert.Equal(authored, w.Bodies[ball].Material);
            Assert.Equal(0, s.Bases.Length);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void AModeScopeNeverLeavesZoneGravityBehind()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            s.Begin(1, ball, ScopeSlots.Mode, ScopeOp.Or, Modes.ZoneGravity | Modes.NoQuery);
            w.ResolveScopes(ref s);
            Assert.Equal(Modes.NoQuery, w.Bodies[ball].Mode);
            s.End(1);
            w.ResolveScopes(ref s);
            Assert.Equal(0u, w.Bodies[ball].BaseMode);
            Assert.Equal(0u, w.Bodies[ball].Mode);
            Assert.Equal(0, s.Bases.Length);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void EndTargetCancelsEveryScopeOfABody()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            var motion = w.Motions[ball];
            s.Begin(1, ball, ScopeSlots.Mode, ScopeOp.Or, Modes.Frozen | Modes.NoGravity);
            s.BeginFloat(2, ball, ScopeSlots.LinearDamping, ScopeOp.Set, 4f);
            s.BeginFloat(3, ball, ScopeSlots.InvMass, ScopeOp.MulFloat, 0.5f);
            s.Begin(4, ball, ScopeSlots.Material, ScopeOp.Set, w.AddMaterial(Material.Default));
            w.ResolveScopes(ref s);
            Assert.Equal(Modes.Frozen | Modes.NoGravity, w.Bodies[ball].Mode);
            Assert.Equal(4f, w.Motions[ball].LinearDamping);
            Assert.Equal(1, w.Bodies[ball].Material);
            Assert.Equal(4, s.EndTarget(ball));
            w.ResolveScopes(ref s);
            Assert.Equal(0u, w.Bodies[ball].Mode);
            Assert.Equal(0, w.Bodies[ball].Material);
            Assert.Equal(Scopes.FloatBits(motion.LinearDamping), Scopes.FloatBits(w.Motions[ball].LinearDamping));
            Assert.Equal(Scopes.FloatBits(motion.InvMass), Scopes.FloatBits(w.Motions[ball].InvMass));
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ABaseWrittenWhileAScopeHoldsBecomesTheRestoreValue()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            s.BeginFloat(1, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 0.5f);
            w.ResolveScopes(ref s);
            Assert.Equal(0.5f, w.Motions[ball].GravityFactor);
            w.Motions[ball].GravityFactor = 3f;
            s.BeginFloat(2, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 1f);
            w.ResolveScopes(ref s);
            Assert.Equal(1.5f, w.Motions[ball].GravityFactor);
            s.End(1);
            s.End(2);
            w.ResolveScopes(ref s);
            Assert.Equal(3f, w.Motions[ball].GravityFactor);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PySpansStillLayerOverTheScopedBase()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            w.AddSpan(new ModeSpan { Body = ball, StartTick = 0, EndTick = 5, SetMode = Modes.NoGravity });
            s.Begin(1, ball, ScopeSlots.Mode, ScopeOp.Or, Modes.NoQuery);
            w.ResolveScopes(ref s);
            Assert.Equal(Modes.NoGravity | Modes.NoQuery, w.Bodies[ball].Mode);
            for (int i = 0; i < 6; i++) w.Step();
            Assert.Equal(Modes.NoQuery, w.Bodies[ball].Mode);
            s.End(1);
            w.ResolveScopes(ref s);
            Assert.Equal(0u, w.Bodies[ball].Mode);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }

    static void Script(ref World w, ref Scopes s, int ball, long t)
    {
        if (t >= 10 && t < 40) s.Begin(100, ball, ScopeSlots.CollidesWith, ScopeOp.AndNot, Floor, until: w.Tick + 1);
        if (t == 20) s.BeginFloat(200, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, -0.5f);
        if (t == 30) s.BeginFloat(300, ball, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 2f, order: 1);
        if (t == 45) s.End(200);
        if (t == 50) w.SetVelocityAlong(ball, new V3(0f, 1f, 0f), 6f);
        if (t >= 60 && t < 70) w.AddAcceleration(ball, new V3(1f, 0f, 0f));
        if (t == 80) s.EndTarget(ball);
    }

    [Fact]
    public void CaptureAndRestoreReplayTheSameDigests()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        var saved = Scopes.Create();
        byte* snap = null;
        try
        {
            const int split = 35, total = 120;
            var world = new ulong[total];
            var scopes = new ulong[total];
            for (int t = 0; t < total; t++)
            {
                if (t == split)
                {
                    snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
                    w.Capture(snap);
                    s.CopyTo(ref saved);
                }
                Script(ref w, ref s, ball, t);
                w.ResolveScopes(ref s);
                w.Step();
                world[t] = w.Digest();
                scopes[t] = s.Digest();
            }
            w.Restore(snap);
            saved.CopyTo(ref s);
            for (int t = split; t < total; t++)
            {
                Script(ref w, ref s, ball, t);
                w.ResolveScopes(ref s);
                w.Step();
                Assert.Equal(world[t], w.Digest());
                Assert.Equal(scopes[t], s.Digest());
            }
            Assert.Equal(0, s.Count);
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            saved.Dispose();
            s.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void SetVelocityAlongSetsOneComponentExactly()
    {
        var v = new V3(2f, -7.5f, 1f);
        var up = new V3(0f, 1f, 0f);
        var jumped = Kicks.SetAlong(v, up, 6f);
        Assert.Equal(2f, jumped.x);
        Assert.Equal(6f, jumped.y);
        Assert.Equal(1f, jumped.z);
        Assert.Equal(9f, Kicks.AtLeastAlong(new V3(0f, 9f, 0f), up, 6f).y);
        Assert.Equal(6f, Kicks.AtLeastAlong(new V3(0f, 2f, 0f), up, 6f).y);
    }

    [Fact]
    public void AccelerationIsMassIndependent()
    {
        var w = World.Create(64);
        try
        {
            int sphere = w.Shapes.AddSphere(V3.Zero, 0.5f);
            w.Gravity = V3.Zero;
            int light = w.AddDynamic(sphere, new Pose(Q.Identity, new V3(-5f, 0f, 0f)), 1f, Filter.Default);
            int heavy = w.AddDynamic(sphere, new Pose(Q.Identity, new V3(5f, 0f, 0f)), 40f, Filter.Default);
            for (int i = 0; i < 10; i++)
            {
                w.AddAcceleration(light, new V3(0f, 0f, 3f));
                w.AddAcceleration(heavy, new V3(0f, 0f, 3f));
                w.AddForce(heavy, new V3(0f, 0f, 0f));
                w.Step();
            }
            Assert.Equal(Scopes.FloatBits(w.Motions[light].Linear.z), Scopes.FloatBits(w.Motions[heavy].Linear.z));
            Assert.True(w.Motions[light].Linear.z > 0.4f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void CharacterPropertiesScopeAndRestore()
    {
        var c = CharacterSystem.Create(4);
        var s = Scopes.Create();
        try
        {
            c.Props.Add(new CharacterProperties { Mass = 80f, GroundSnappingDistance = 0.5f, MaxGroundedSlopeDotProduct = 0.7f });
            s.BeginFloat(1, 0, ScopeSlots.CharacterMass, ScopeOp.MulFloat, 2f);
            s.BeginFloat(2, 0, ScopeSlots.CharacterSnapDistance, ScopeOp.Set, 0f);
            c.ResolveScopes(ref s, 0);
            Assert.Equal(160f, c.Props[0].Mass);
            Assert.Equal(0f, c.Props[0].GroundSnappingDistance);
            Assert.Equal(160f, s.Value(0, ScopeSlots.CharacterMass, 80f));
            s.End(1);
            s.End(2);
            c.ResolveScopes(ref s, 1);
            Assert.Equal(80f, c.Props[0].Mass);
            Assert.Equal(0.5f, c.Props[0].GroundSnappingDistance);
            Assert.Equal(0.7f, c.Props[0].MaxGroundedSlopeDotProduct);
        }
        finally
        {
            s.Dispose();
            c.Dispose();
        }
    }

    [Fact]
    public void UserSlotsFoldOnRead()
    {
        var s = Scopes.Create();
        try
        {
            const ushort speed = ScopeSlots.User;
            s.BeginFloat(1, 3, speed, ScopeOp.MulFloat, 0.5f);
            s.BeginFloat(2, 3, speed, ScopeOp.MinFloat, 2f, order: 1);
            s.Settle(0);
            Assert.Equal(2f, s.Value(3, speed, 6f));
            Assert.Equal(1.5f, s.Value(3, speed, 3f));
            Assert.Equal(6f, s.Value(4, speed, 6f));
            Assert.True(s.Holds(3, speed));
        }
        finally
        {
            s.Dispose();
        }
    }

    [Fact]
    public void ManyScopesBegunInAnyOrderGiveTheSameTableAndTheLastBeginOfAKeyWins()
    {
        var a = Scopes.Create();
        var b = Scopes.Create();
        try
        {
            ulong rng = 0x9E3779B97F4A7C15UL;
            var picks = new int[3000];
            for (int i = 0; i < picks.Length; i++) picks[i] = i;
            for (int i = picks.Length - 1; i > 0; i--)
            {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                int j = (int)(rng % (ulong)(i + 1));
                (picks[i], picks[j]) = (picks[j], picks[i]);
            }
            for (int i = 0; i < picks.Length; i++)
            {
                int k = i;
                a.Begin((ulong)(k % 7), k / 3, (ushort)(ScopeSlots.User + k % 3), ScopeOp.Or, (uint)k, (short)(k % 5));
                k = picks[i];
                b.Begin((ulong)(k % 7), k / 3, (ushort)(ScopeSlots.User + k % 3), ScopeOp.Or, (uint)k, (short)(k % 5));
            }
            a.Begin(1, 5000, ScopeSlots.User, ScopeOp.Set, 8u);
            a.Begin(1, 5000, ScopeSlots.User, ScopeOp.Set, 16u);
            b.Begin(1, 5000, ScopeSlots.User, ScopeOp.Set, 16u);
            a.Settle(0);
            b.Settle(0);
            Assert.Equal(a.Count, b.Count);
            Assert.Equal(a.Digest(), b.Digest());
            Assert.Equal(16u, a.Value(5000, ScopeSlots.User, 0u));
            for (int i = 1; i < a.Active.Length; i++) Assert.True(a.Active[i - 1].Target <= a.Active[i].Target);
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void HeldScopesAndForcesAllocateNothingWhenWarm()
    {
        var w = Scene(out int ball, out _);
        var s = Scopes.Create();
        try
        {
            void Tick(ref World world, ref Scopes scopes)
            {
                scopes.Begin(1, ball, ScopeSlots.CollidesWith, ScopeOp.AndNot, Floor, until: world.Tick + 1);
                scopes.BeginFloat(2, ball, ScopeSlots.GravityFactor, ScopeOp.Set, (world.Tick & 1) == 0 ? 0.5f : 0.25f, until: world.Tick + 1);
                world.AddAcceleration(ball, new V3(0f, 1f, 0f));
                world.AddForce(ball, new V3(1f, 0f, 0f));
                world.SetVelocityAlong(ball, new V3(0f, 0f, 1f), 0.5f);
                world.ResolveScopes(ref scopes);
                world.Step();
            }
            for (int i = 0; i < 64; i++) Tick(ref w, ref s);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 256; i++) Tick(ref w, ref s);
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            s.Dispose();
            w.Dispose();
        }
    }
}
