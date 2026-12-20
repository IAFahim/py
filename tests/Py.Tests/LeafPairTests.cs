using Xunit;

namespace Py.Tests;

public class LeafPairTests
{
    [Theory]
    [InlineData(4)]
    [InlineData(8)]
    [InlineData(32)]
    public void OverlappingBodiesAgreeOnPairOwnershipAndWakeMarks(int count)
    {
        var world = World.Create(count);
        try
        {
            int sphere = world.Shapes.AddSphere(default, 1f);
            for (int i = 0; i < count; i++)
            {
                var pose = new Pose(Q.Identity, new V3((i * 7 % count) / (float)count, 0f, 0f));
                world.AddDynamic(sphere, pose, 1f, Filter.Default);
            }
            for (int phase = 0; phase < 64; phase++)
            {
                for (int i = 0; i < count; i++)
                {
                    int role = (i * 11 + (i % 2 == 0 ? phase : phase >> 3)) & 7;
                    ref var body = ref world.BodyRef(i);
                    body.Flags = BodyFlags.Alive | BodyFlags.Dynamic;
                    if ((role & 1) != 0) body.Flags |= BodyFlags.Kinematic;
                    if ((role & 2) != 0) body.Flags |= BodyFlags.ReportTriggers;
                    if ((role & 4) != 0) body.Flags |= BodyFlags.Sleeping;
                    ref var motion = ref world.MotionRef(i);
                    motion.Linear = (role & 4) == 0 ? V3.Right : default;
                    motion.SleepIsland = i;
                }
                Assert.Equal(0, world.PairPathMismatches(0));
                Assert.Equal(0, world.PairPathMismatches(512));
            }
        }
        finally
        {
            world.Dispose();
        }
    }
}
