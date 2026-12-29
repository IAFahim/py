using Py;
using Xunit;

namespace Py.Tests;

public class SleepingReportFlagTests
{
    static void Expect(in World w, int target, int actor, byte? kind, bool trigger)
    {
        int count = 0;
        for (int i = 0; i < w.Events.Length; i++)
        {
            var e = w.Events[i];
            if (e.BodyA != target || e.BodyB != actor) continue;
            count++;
            Assert.True(kind.HasValue);
            Assert.Equal(kind.GetValueOrDefault(), e.Kind);
            Assert.Equal(trigger, e.IsTrigger != 0);
            if (kind == ContactKind.Leave)
            {
                bool transition = false;
                for (int k = 0; k < w.Transitions.Length; k++)
                    transition |= w.Transitions[k] == i;
                Assert.True(transition);
            }
        }
        Assert.Equal(kind.HasValue ? 1 : 0, count);
    }

    [Theory]
    [InlineData(false, false, false)]
    [InlineData(true, false, false)]
    [InlineData(false, true, false)]
    [InlineData(true, true, false)]
    [InlineData(false, false, true)]
    [InlineData(true, false, true)]
    [InlineData(false, true, true)]
    [InlineData(true, true, true)]
    public void LastReporterCanStopAContactStreamWithoutWakingTheIsland(bool trigger, bool wake, bool otherReports)
    {
        var w = World.Create(64);
        try
        {
            int ground = w.Shapes.AddBox(V3.Zero, new V3(50f, 0.5f, 50f), Q.Identity);
            int floor = w.AddStatic(ground, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
            int target = floor;
            if (trigger)
            {
                var material = Material.Default;
                material.Response = CollisionResponse.RaiseTriggerEvents;
                int region = w.Shapes.AddBox(V3.Zero, new V3(8f, 2f, 2f), Q.Identity);
                target = w.AddStatic(region, new Pose(Q.Identity, new V3(0f, 1f, 0f)), Filter.Default, w.AddMaterial(material));
            }
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int actor = w.AddDynamic(box, new Pose(Q.Identity, new V3(-3f, 0.5f, 0f)), 1f, Filter.Default);
            int neighbor = w.AddDynamic(box, new Pose(Q.Identity, new V3(3f, 0.5f, 0f)), 1f, Filter.Default);
            var report = trigger ? BodyFlags.ReportTriggers : BodyFlags.ReportContacts;
            w.BodyRef(actor).Flags |= report;
            w.BodyRef(neighbor).Flags |= report;
            if (otherReports) w.BodyRef(target).Flags |= report;
            for (int i = 0; i < 240; i++) w.Step();
            Assert.True(w.IsSleeping(actor));
            Assert.True(w.IsSleeping(neighbor));
            Expect(w, target, actor, ContactKind.Stay, trigger);
            Expect(w, target, neighbor, ContactKind.Stay, trigger);
            var at = w.Bodies[actor].Pose;

            if (wake) w.Wake(actor);
            w.BodyRef(actor).Flags &= ~report;
            w.Step();
            Expect(w, target, actor, otherReports ? ContactKind.Stay : ContactKind.Leave, trigger);
            Expect(w, target, neighbor, ContactKind.Stay, trigger);
            for (int i = 0; i < 3; i++)
            {
                w.Step();
                Expect(w, target, actor, otherReports ? ContactKind.Stay : (byte?)null, trigger);
                Expect(w, target, neighbor, ContactKind.Stay, trigger);
            }
            if (!wake)
            {
                Assert.True(w.IsSleeping(actor));
                Assert.Equal(at, w.Bodies[actor].Pose);
            }
            Assert.True(w.IsSleeping(neighbor));
        }
        finally { w.Dispose(); }
    }
}
