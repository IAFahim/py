using Py;
using Xunit;

namespace Py.Tests;

public class GravityScopeVolumeTests
{
    [Theory]
    [InlineData(false, false, 0)]
    [InlineData(false, false, 72)]
    [InlineData(true, false, 0)]
    [InlineData(true, false, 72)]
    [InlineData(false, true, 0)]
    [InlineData(false, true, 72)]
    [InlineData(true, true, 0)]
    [InlineData(true, true, 72)]
    public void AuthoredNoGravityIsIndependentOfEnteringAVolumeFirst(bool span, bool additive, int fillers)
    {
        var w = World.Create(fillers + 64);
        var volumes = VolumeSet.Create();
        var scopes = Scopes.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int first = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0f, -3f)), 2f, Filter.Default);
            int second = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0f, 3f)), 2f, Filter.Default);
            for (int i = 0; i < fillers; i++)
                w.AddDynamic(shape, new Pose(Q.Identity, new V3(100f + i * 3f, 0f, 0f)), 2f, Filter.Default);
            volumes.Gravity.Add(new GravityZone
            {
                Kind = GravityKind.Directional,
                Region = new Aabb(new V3(-20f), new V3(20f)),
                Gravity = new V3(3f, 0f, 0f),
                Filter = Filter.Default,
                Additive = additive ? (byte)1 : (byte)0
            });

            void Disable(int body, ulong key)
            {
                if (span)
                {
                    w.AddSpan(new ModeSpan { Body = body, StartTick = w.Tick, EndTick = w.Tick + 2, SetMode = Modes.NoGravity });
                    w.ApplySpans(w.Tick);
                }
                else
                {
                    scopes.Begin(key, body, ScopeSlots.Mode, ScopeOp.Or, Modes.NoGravity, until: w.Tick + 2);
                    w.ResolveScopes(ref scopes);
                }
            }

            const uint gravityBits = Modes.NoGravity | Modes.ZoneGravity;
            Disable(first, 1);
            volumes.Apply(ref w);
            Assert.Equal(0f, w.ForceX[first]);
            Assert.Equal(6f, w.ForceX[second]);
            Assert.Equal(Modes.NoGravity, w.Bodies[first].Mode & gravityBits);

            w.ForceX[first] = 0f;
            w.ForceX[second] = 0f;
            Disable(second, 2);
            volumes.Apply(ref w);
            Assert.Equal(0f, w.ForceX[first]);
            Assert.Equal(0f, w.ForceX[second]);
            Assert.Equal(Modes.NoGravity, w.Bodies[second].Mode & gravityBits);

            w.Step();
            w.Step();
            if (!span) w.ResolveScopes(ref scopes);
            w.ForceX[first] = 0f;
            w.ForceX[second] = 0f;
            volumes.Apply(ref w);
            Assert.Equal(6f, w.ForceX[first]);
            Assert.Equal(6f, w.ForceX[second]);
        }
        finally
        {
            scopes.Dispose();
            volumes.Dispose();
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false, false, false, 0)]
    [InlineData(false, false, false, 72)]
    [InlineData(false, true, false, 0)]
    [InlineData(false, true, false, 72)]
    [InlineData(true, false, false, 0)]
    [InlineData(true, false, false, 72)]
    [InlineData(true, true, false, 0)]
    [InlineData(true, true, false, 72)]
    [InlineData(false, false, true, 0)]
    [InlineData(false, true, true, 0)]
    [InlineData(true, false, true, 72)]
    [InlineData(true, true, true, 72)]
    public void AuthoredZoneAndNoGravitySpansKeepBothFlagsInEitherOrder(bool zoneFirst, bool useRefresh, bool overlappingZones, int fillers)
    {
        var w = World.Create(fillers + 16);
        var volumes = VolumeSet.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int target = w.AddDynamic(shape, new Pose(Q.Identity, V3.Zero), 2f, Filter.Default);
            for (int i = 0; i < fillers; i++)
                w.AddDynamic(shape, new Pose(Q.Identity, new V3(100f + i * 3f, 0f, 0f)), 2f, Filter.Default);
            w.BodyRef(target).BaseMode = 0u;
            var zoneSpan = new ModeSpan { Body = target, StartTick = 0, EndTick = 2, SetMode = Modes.ZoneGravity };
            var noGravSpan = new ModeSpan { Body = target, StartTick = 0, EndTick = 1, SetMode = Modes.NoGravity };
            if (zoneFirst) { w.AddSpan(zoneSpan); w.AddSpan(noGravSpan); }
            else { w.AddSpan(noGravSpan); w.AddSpan(zoneSpan); }

            if (overlappingZones)
            {
                volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-10f), new V3(10f)), Gravity = new V3(2f, 0f, 0f), Filter = Filter.Default, Additive = 0 });
                volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-10f), new V3(10f)), Gravity = new V3(1f, 0f, 0f), Filter = Filter.Default, Additive = 1 });
            }

            if (useRefresh) w.RefreshBody(target);
            else w.ApplySpans(0);

            const uint pair = Modes.ZoneGravity | Modes.NoGravity;
            Assert.Equal(pair, w.Bodies[target].Mode & pair);
            if (overlappingZones)
            {
                volumes.Apply(ref w);
                Assert.Equal(6f, w.ForceX[target]);
            }

            if (useRefresh)
            {
                w.Tick = 1;
                w.RefreshBody(target);
            }
            else
            {
                w.ApplySpans(1);
            }
            Assert.Equal(Modes.ZoneGravity, w.Bodies[target].Mode & pair);
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public unsafe void SyntheticZoneFlagSurvivesSnapshotRestoreAndUnrelatedSpanExpiry()
    {
        var w = World.Create(16);
        var volumes = VolumeSet.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int target = w.AddDynamic(shape, new Pose(Q.Identity, V3.Zero), 2f, Filter.Default);
            volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-10f), new V3(10f)), Gravity = new V3(3f, 0f, 0f), Filter = Filter.Default, Additive = 0 });
            volumes.Apply(ref w);
            Assert.Equal(Modes.ZoneGravity | Modes.NoGravity, w.Bodies[target].Mode & (Modes.ZoneGravity | Modes.NoGravity));
            var snap = new byte[w.SnapshotSize];
            fixed (byte* p = snap) w.Capture(p);

            w.AddSpan(new ModeSpan { Body = target, StartTick = w.Tick, EndTick = w.Tick + 1, SetMode = Modes.User0 });
            w.ApplySpans(w.Tick);
            Assert.Equal(Modes.ZoneGravity | Modes.NoGravity | Modes.User0, w.Bodies[target].Mode);

            fixed (byte* p = snap) w.Restore(p);
            w.AddSpan(new ModeSpan { Body = target, StartTick = w.Tick, EndTick = w.Tick + 2, SetMode = Modes.NoGravity });
            w.ApplySpans(w.Tick);
            Assert.Equal(Modes.NoGravity, w.Bodies[target].Mode & (Modes.ZoneGravity | Modes.NoGravity));
            w.ForceX[target] = 0f;
            volumes.Apply(ref w);
            Assert.Equal(0f, w.ForceX[target]);
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }
}
