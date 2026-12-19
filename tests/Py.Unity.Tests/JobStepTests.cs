using Py.Unity;
using Unity.Jobs;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class JobStepTests
{
    static World Pile()
    {
        var w = World.Create(512);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        w.AddStatic(w.Shapes.AddBox(V3.Zero, new V3(20f, 1f, 20f), Q.Identity), new Pose(Q.Identity, new V3(0f, -1f, 0f)), Filter.Default);
        for (int i = 0; i < 300; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(i % 10 - 5f, 0.5f + i / 100, i / 10 % 10 - 5f)), 1f, Filter.Default);
        return w;
    }

    [Theory]
    [InlineData(2, 4)]
    [InlineData(1000000, 0)]
    public void ScheduledStepsRunInOrderAndEachRunsOnce(int first, int second)
    {
        var expected = Pile();
        var w = Pile();
        try
        {
            for (int t = 0; t < 20; t++)
            {
                expected.Step();
                expected.Step();
                JobHandle handle = PyJobs.ScheduleStep(&w, first);
                handle = PyJobs.ScheduleStep(&w, second, handle);
                handle.Complete();
                Assert.Equal(2u * (uint)(t + 1), (uint)w.Tick);
                Assert.Equal(expected.Digest(), w.Digest());
            }
        }
        finally
        {
            expected.Dispose();
            w.Dispose();
        }
    }
}
