using Xunit;

namespace Py.Tests;

public class SleepingReportFlagTests
{
    [Theory]
    [InlineData(false, true, false, false)]
    [InlineData(false, true, true, false)]
    [InlineData(false, false, false, false)]
    [InlineData(false, true, false, true)]
    [InlineData(true, true, false, false)]
    [InlineData(true, true, true, false)]
    [InlineData(true, false, false, false)]
    [InlineData(true, true, false, true)]
    public void ClearingReportingUpdatesOnlyTheSelectedPair(bool trigger, bool sleeping, bool anotherReporter, bool neighborControl)
    {
        var world = SleepingReportScene.Create(trigger, sleeping, anotherReporter, neighborControl, out var target, out var neighbor);
        try
        {
            for (int tick = 0; tick < SleepingReportScene.SettleTicks; tick++) world.Step();
            Assert.Equal(sleeping, world.IsSleeping(target.Actor));
            Assert.Equal(sleeping, world.IsSleeping(neighbor.Actor));
            AssertEvent(world, target, trigger, ContactKind.Stay);
            AssertEvent(world, neighbor, trigger, ContactKind.Stay);
            var before = world.Bodies[target.Actor].Pose;
            var neighborBefore = world.Bodies[neighbor.Actor].Pose;

            SleepingReportScene.ClearReporter(ref world, trigger, neighborControl ? neighbor : target);
            bool leaves = !anotherReporter && !neighborControl;
            for (int tick = 0; tick < 3; tick++)
            {
                world.Step();
                if (!leaves || tick == 0)
                    AssertEvent(world, target, trigger, leaves ? ContactKind.Leave : ContactKind.Stay);
                else
                    Assert.Equal(0, SleepingReportScene.Read(world, target).Count);
                AssertEvent(world, neighbor, trigger, ContactKind.Stay);
                Assert.Equal(sleeping, world.IsSleeping(target.Actor));
                Assert.Equal(sleeping, world.IsSleeping(neighbor.Actor));
                if (sleeping)
                {
                    Assert.Equal(before.pos, world.Bodies[target.Actor].Pose.pos);
                    Assert.Equal(before.rot, world.Bodies[target.Actor].Pose.rot);
                    Assert.Equal(neighborBefore.pos, world.Bodies[neighbor.Actor].Pose.pos);
                    Assert.Equal(neighborBefore.rot, world.Bodies[neighbor.Actor].Pose.rot);
                }
            }
        }
        finally
        {
            world.Dispose();
        }
    }

    static void AssertEvent(in World world, SleepingReportScene.Pair pair, bool trigger, byte kind)
    {
        var reading = SleepingReportScene.Read(world, pair);
        Assert.Equal(1, reading.Count);
        Assert.Equal(kind, reading.Kind);
        Assert.Equal(trigger ? 1 : 0, reading.Trigger);
        Assert.Equal(kind == ContactKind.Leave ? 1 : 0, reading.Transitions);
    }
}

internal static class SleepingReportScene
{
    public const int SettleTicks = 240;

    public struct Pair
    {
        public int Other;
        public int Actor;
    }

    public struct Reading
    {
        public int Count;
        public byte Kind;
        public byte Trigger;
        public int Transitions;
    }

    public static World Create(bool trigger, bool sleeping, bool anotherReporter, bool neighborControl, out Pair target, out Pair neighbor)
    {
        var world = World.Create(16);
        if (!sleeping) world.Solver.SleepVelocity = -1f;
        int floor = world.Shapes.AddBox(new V3(0, -.5f, 0), new V3(2, .5f, 2), Q.Identity);
        int box = world.Shapes.AddBox(V3.Zero, new V3(.5f), Q.Identity);
        int sensor = trigger ? world.Shapes.AddBox(V3.Zero, new V3(.75f), Q.Identity) : 0;
        ushort surface = trigger ? world.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents }) : (ushort)0;
        target = AddPair(ref world, trigger, 0, floor, box, sensor, surface);
        neighbor = AddPair(ref world, trigger, 6, floor, box, sensor, surface);
        if (anotherReporter) world.BodyRef(target.Other).Flags |= Flag(trigger);
        if (neighborControl) world.BodyRef(neighbor.Other).Flags |= Flag(trigger);
        return world;
    }

    public static Pair AddPair(ref World world, bool trigger, float x, int floor, int box, int sensor, ushort surface)
    {
        int ground = world.AddStatic(floor, new Pose(Q.Identity, new V3(x, 0, 0)), Filter.Default);
        var pose = new Pose(Q.Identity, new V3(x, .5f, 0));
        int other = trigger ? world.AddStatic(sensor, pose, Filter.Default, surface) : ground;
        int actor = world.AddDynamic(box, pose, 1, Filter.Default);
        world.BodyRef(actor).Flags |= BodyFlags.ReportContacts | BodyFlags.ReportTriggers;
        return new Pair { Other = other, Actor = actor };
    }

    public static void ClearReporter(ref World world, bool trigger, Pair pair) => world.BodyRef(pair.Actor).Flags &= ~Flag(trigger);

    static BodyFlags Flag(bool trigger) => trigger ? BodyFlags.ReportTriggers : BodyFlags.ReportContacts;

    public static Reading Read(in World world, Pair pair)
    {
        var result = default(Reading);
        for (int i = 0; i < world.Events.Length; i++)
        {
            var contact = world.Events[i];
            if (contact.BodyA != pair.Other || contact.BodyB != pair.Actor) continue;
            result.Count++;
            result.Kind = contact.Kind;
            result.Trigger = contact.IsTrigger;
        }
        for (int i = 0; i < world.Transitions.Length; i++)
        {
            var contact = world.Events[world.Transitions[i]];
            if (contact.BodyA == pair.Other && contact.BodyB == pair.Actor) result.Transitions++;
        }
        return result;
    }
}
