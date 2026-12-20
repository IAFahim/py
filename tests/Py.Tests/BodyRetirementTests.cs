using System.Runtime.InteropServices;
using Xunit;

namespace Py.Tests;

public unsafe class BodyRetirementTests : IDisposable
{
    World world;
    readonly int shape;

    public BodyRetirementTests()
    {
        world = World.Create(16);
        shape = world.Shapes.AddSphere(default, 0.5f);
    }

    public void Dispose() => world.Dispose();

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ReplacementStartsWithoutTheOldPushForceTorqueMassOrSpans(bool revive)
    {
        world.Gravity = default;
        int other = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
        int removed = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
        var template = world.Bodies[removed];
        var motion = world.Motions[removed];
        world.AddPush(new Push { Body = other, VelocityChange = V3.Up });
        world.AddPush(new Push { Body = removed, VelocityChange = V3.Right * 4f, AngularImpulse = V3.Up });
        world.AddPush(new Push { Body = other, VelocityChange = V3.Forward });
        world.AddSpan(new ModeSpan { Body = other, StartTick = 0, EndTick = 4, SetMode = Modes.NoGravity });
        world.AddSpan(new ModeSpan { Body = removed, StartTick = 0, EndTick = 8, SetMode = Modes.NoGravity });
        world.AddSpan(new ModeSpan { Body = removed, StartTick = 1, EndTick = 8, SetMode = Modes.Frozen });
        world.AddSpan(new ModeSpan { Body = other, StartTick = 2, EndTick = 8, SetMode = Modes.User0 });
        world.ForceX[other] = 60f;
        world.ForceX[removed] = world.ForceY[removed] = world.ForceZ[removed] = 60f;
        world.TorqueX[removed] = world.TorqueY[removed] = world.TorqueZ[removed] = 60f;
        world.SetMassDirty(other);
        world.SetMassDirty(removed);
        world.ApplySpans(0);
        world.Remove(removed);
        Assert.Equal(1UL << other, world.MassDirty[0]);
        Assert.Equal(2, world.Pushes.Length);
        Assert.Equal(V3.Up, world.Pushes[0].VelocityChange);
        Assert.Equal(V3.Forward, world.Pushes[1].VelocityChange);
        Assert.Equal(2, world.Spans.Length);
        Assert.Equal(Modes.NoGravity, world.Spans[0].SetMode);
        Assert.Equal(Modes.User0, world.Spans[1].SetMode);
        if (revive) Assert.True(world.Revive(removed, template, motion));
        else Assert.Equal(removed, world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero));
        world.Step();
        Assert.Equal(V3.Zero, world.Motions[removed].Linear);
        Assert.Equal(V3.Zero, world.Motions[removed].Angular);
        Assert.Equal(0u, world.Bodies[removed].Mode);
        Assert.True(M.CMin(world.Motions[other].Linear) > 0.9f);
        world.Step();
        world.Step();
        Assert.Equal(0u, world.Bodies[removed].Mode);
        Assert.Equal(Modes.NoGravity | Modes.User0, world.Bodies[other].Mode);
    }

    [Theory]
    [InlineData(false, false, 1)]
    [InlineData(false, true, 4)]
    [InlineData(true, false, 4)]
    [InlineData(true, true, 1)]
    public void ReusingEitherEndpointReportsLeaveThenEnterAndRestoresThoseEdges(bool removeSupport, bool trigger, int workers)
    {
        ushort surface = trigger ? world.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents }) : (ushort)0;
        int floor = world.AddStatic(shape, Pose.Identity, Filter.Default, surface);
        var pose = new Pose(Q.Identity, V3.Up * (trigger ? 0.9f : 1f));
        int actor = world.AddDynamic(shape, pose, 1f, Filter.Default);
        world.BodyRef(floor).Flags |= BodyFlags.ReportTriggers | BodyFlags.ReportContacts;
        int id = removeSupport ? floor : actor;
        var template = world.Bodies[id];
        var motion = world.Motions[id];
        world.Step(workers);
        Assert.Equal(1, world.Touching.Length);
        Assert.Equal(ContactKind.Enter, world.Events[0].Kind);
        world.Remove(id);
        Assert.True(world.Revive(id, template, motion));
        byte* saved = stackalloc byte[world.SnapshotSize];
        world.Capture(saved, workers);
        ulong expected = 0;
        for (int replay = 0; replay < 2; replay++)
        {
            if (replay != 0) world.Restore(saved, workers);
            world.Step(workers);
            Assert.Equal(2, world.Events.Length);
            Assert.Equal(ContactKind.Leave, world.Events[0].Kind);
            Assert.Equal(ContactKind.Enter, world.Events[1].Kind);
            for (int i = 0; i < 2; i++)
            {
                Assert.Equal(floor, world.Events[i].BodyA);
                Assert.Equal(actor, world.Events[i].BodyB);
                Assert.Equal(trigger ? 1 : 0, world.Events[i].IsTrigger);
            }
            Assert.Equal(2, world.Transitions.Length);
            Assert.Equal(0, world.Transitions[0]);
            Assert.Equal(1, world.Transitions[1]);
            world.Step(workers);
            Assert.Equal(1, world.Events.Length);
            Assert.Equal(ContactKind.Stay, world.Events[0].Kind);
            if (replay == 0) expected = world.Digest();
            else Assert.Equal(expected, world.Digest());
        }
    }

    [Fact]
    public void RemovalInvalidatesOnlyMatchingContactAndGapEntries()
    {
        int floor = world.AddStatic(world.Shapes.AddBox(new V3(0f, -1f, 0f), new V3(12f, 0.5f, 1f), Q.Identity), Pose.Identity, Filter.Default);
        int first = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Default);
        int second = world.AddDynamic(shape, new Pose(Q.Identity, V3.Right * 4f), 1f, Filter.Default);
        world.Step();
        Assert.Equal(2, world.WarmContacts.Length);
        Assert.Equal(2, world.ContactCache.Length);
        world.GapCache.Add(new CachedGap { BodyA = floor, BodyB = first });
        world.GapCache.Add(new CachedGap { BodyA = floor, BodyB = second });
        world.GapCache.Add(new CachedGap { BodyA = first, BodyB = second });
        var warm = world.WarmContacts[1];
        var manifold = world.ContactCache[1];
        var gap = world.GapCache[1];
        world.Remove(first);
        Assert.Equal(1, world.WarmContacts.Length);
        Assert.Equal(1, world.ContactCache.Length);
        Assert.Equal(1, world.GapCache.Length);
        Assert.Equal(warm, world.WarmContacts[0]);
        Assert.Equal(manifold, world.ContactCache[0]);
        Assert.Equal(gap, world.GapCache[0]);
    }

    [Fact]
    public void ContactHistoryKeepsItsBinaryLayout()
    {
        Assert.Equal(40, sizeof(TouchPair));
        Assert.Equal(8, Marshal.OffsetOf<TouchPair>(nameof(TouchPair.Trigger)).ToInt32());
        Assert.Equal(10, Marshal.OffsetOf<TouchPair>(nameof(TouchPair.KeyA)).ToInt32());
        Assert.Equal(12, Marshal.OffsetOf<TouchPair>(nameof(TouchPair.Point)).ToInt32());
        Assert.Equal(36, Marshal.OffsetOf<TouchPair>(nameof(TouchPair.Impulse)).ToInt32());
    }
}
