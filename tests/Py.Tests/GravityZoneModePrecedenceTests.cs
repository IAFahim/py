using Py;
using Xunit;

namespace Py.Tests;

public class GravityZoneModePrecedenceTests
{
    const uint GravityBits = Modes.NoGravity | Modes.ZoneGravity;

    static World Scene(out int body, out VolumeSet v)
    {
        var world = World.Create(64);
        world.Gravity = new V3(0f, -6f, 0f);
        int shape = world.Shapes.AddSphere(V3.Zero, 0.5f);
        body = world.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
        v = VolumeSet.Create();
        var region = new Aabb(new V3(-20f), new V3(20f));
        v.Gravity.Add(new GravityZone { Region = region, Gravity = new V3(3f, 0f, 0f), Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Region = region, Gravity = new V3(11f, 0f, 0f), Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Region = region, Gravity = new V3(0f, 0f, 2f), Additive = 1, Filter = Filter.Default });
        return world;
    }

    static void Tick(ref World world, ref VolumeSet volumes, int body, bool replacement)
    {
        world.MotionRef(body).Linear = V3.Zero;
        volumes.Apply(ref world);
        Assert.Equal(replacement ? 6f : 0f, world.ForceX[body], 5);
        Assert.Equal(0f, world.ForceY[body]);
        Assert.Equal(replacement ? 4f : 0f, world.ForceZ[body], 5);
        Assert.Equal(replacement ? GravityBits : Modes.NoGravity, world.Bodies[body].Mode & GravityBits);
        world.Step();
        Assert.Equal(0f, world.Motions[body].Linear.y);
        if (replacement)
        {
            Assert.True(world.Motions[body].Linear.x > 0f);
            Assert.True(world.Motions[body].Linear.z > 0f);
        }
        else Assert.Equal(V3.Zero, world.Motions[body].Linear);
    }

    [Fact]
    public void ExplicitAuthoredMarkerAndUserBitsKeepOrdinarySpanSemantics()
    {
        var w = World.Create(64);
        try
        {
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int body = w.AddDynamic(shape, Pose.Identity, 1f, Filter.Default);
            uint authored = Modes.ZoneGravity | Modes.User0;
            w.BodyRef(body).BaseMode = authored;
            w.MarkSpansDirty();
            w.AddSpan(new ModeSpan
            {
                Body = body, StartTick = 0, EndTick = 2,
                SetMode = Modes.NoGravity | Modes.NoQuery, ClearMode = Modes.NoCollide
            });
            w.ApplySpans(0);
            Assert.Equal(authored | Modes.NoGravity | Modes.NoQuery, w.Bodies[body].Mode);
            w.AddSpan(new ModeSpan { Body = body, StartTick = 0, EndTick = 1, ClearMode = Modes.ZoneGravity });
            w.ApplySpans(0);
            Assert.Equal(Modes.User0 | Modes.NoGravity | Modes.NoQuery, w.Bodies[body].Mode);
            w.ApplySpans(1);
            Assert.Equal(authored | Modes.NoGravity | Modes.NoQuery, w.Bodies[body].Mode);
            w.ApplySpans(2);
            Assert.Equal(authored, w.Bodies[body].Mode);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AuthoredBaseModeEditsDisengageAndRestoreOverlappingGravityVolumes()
    {
        var w = Scene(out int body, out var v);
        try
        {
            Tick(ref w, ref v, body, true);
            w.BodyRef(body).BaseMode |= Modes.NoGravity;
            w.MarkSpansDirty();
            Tick(ref w, ref v, body, false);
            w.BodyRef(body).BaseMode &= ~Modes.NoGravity;
            w.MarkSpansDirty();
            Tick(ref w, ref v, body, true);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ATemporarySpanCanEnableGravityAndThenRestoreAuthoredNoGravity()
    {
        var w = Scene(out int body, out var v);
        try
        {
            w.BodyRef(body).BaseMode |= Modes.NoGravity;
            w.MarkSpansDirty();
            Tick(ref w, ref v, body, false);
            w.AddSpan(new ModeSpan { Body = body, StartTick = w.Tick, EndTick = w.Tick + 1, ClearMode = Modes.NoGravity });
            Tick(ref w, ref v, body, true);
            Tick(ref w, ref v, body, false);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void OrderedNoGravitySpansDoNotAlsoEnableWorldGravityInAReplacingZone(bool clearLast)
    {
        var w = Scene(out int body, out var v);
        try
        {
            Tick(ref w, ref v, body, true);
            long now = w.Tick;
            var set = new ModeSpan { Body = body, StartTick = now, EndTick = now + (clearLast ? 2 : 1), SetMode = Modes.NoGravity };
            var clear = new ModeSpan { Body = body, StartTick = now, EndTick = now + (clearLast ? 1 : 2), ClearMode = Modes.NoGravity };
            w.AddSpan(clearLast ? set : clear);
            w.AddSpan(clearLast ? clear : set);
            // Last active span wins the authored bit. A replacement zone that
            // is allowed to act still suppresses normal world gravity.
            Tick(ref w, ref v, body, clearLast);
            Tick(ref w, ref v, body, !clearLast);
            Tick(ref w, ref v, body, true);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }
}
