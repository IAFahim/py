using Xunit;

namespace Py.Tests;

public unsafe class PoseGenerationTests
{
    [Fact]
    public void GenerationRowsFollowSortedTrackingChangesSparseFramesAndWrap()
    {
        var world = World.Create(16);
        var history = PoseHistory.Create(3, 3, true);
        try
        {
            int sphere = world.Shapes.AddSphere(default, 0.5f);
            int first = world.AddKinematic(sphere, Pose.Identity, Filter.Default);
            int missing = world.AddKinematic(sphere, new Pose(Q.Identity, 5f * V3.Right), Filter.Default);
            int target = world.AddKinematic(sphere, new Pose(Q.Identity, 10f * V3.Right), Filter.Default);
            Assert.True(history.Track(target));
            Assert.True(history.SetGeneration(target, 42));
            Assert.True(history.Track(first));
            Assert.True(history.SetGeneration(first, 11));
            Assert.False(history.SetGeneration(missing, 91));
            Assert.True(history.Track(missing));
            Assert.True(history.SetGeneration(missing, 91));
            world.Remove(missing);
            history.Record(world);
            long t = world.Tick;
            Assert.False(history.TryGetCurrentGeneration(t, missing, out _));
            Assert.True(history.TryGetCurrentGeneration(t, target, out int generation));
            Assert.Equal(42, generation);
            Assert.True(history.Untrack(first));
            Assert.False(history.TryGetCurrentGeneration(t, first, out _));
            Assert.True(history.TryGetCurrentGeneration(t, target, out generation));
            Assert.Equal(42, generation);
            world.MotionRef(target).Linear = V3.Right * 30f;
            world.Step();
            history.Record(world);
            Assert.True(history.TryGetPose(t, 0.5f, target, out var pose));
            Assert.InRange(pose.pos.x, 10.01f, world.BodyRef(target).Pose.pos.x - 0.01f);
            Assert.True(history.SetGeneration(target, 43));
            Assert.False(history.TryGetCurrentGeneration(t, target, out _));
            Assert.False(history.TryGetCurrentGeneration(t + 1, target, out _));
            world.Step();
            history.Record(world);
            Assert.True(history.TryGetPose(t + 1, 0.5f, target, out var held));
            Assert.True(history.TryGetPose(t + 1, target, out var previous));
            Assert.Equal(previous, held);
            Assert.True(history.TryGetCurrentGeneration(t + 2, target, out generation));
            Assert.Equal(43, generation);
            world.Step();
            history.Record(world);
            Assert.False(history.HasTick(t));
            Assert.True(history.TryGetCurrentGeneration(t + 3, target, out generation));
            Assert.Equal(43, generation);
            history.Clear();
            Assert.False(history.TryGetCurrentGeneration(t + 3, target, out _));
        }
        finally
        {
            history.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void DisabledGenerationTrackingNeverConfirmsARecipient()
    {
        var world = World.Create(16);
        var history = PoseHistory.Create(32, 1);
        try
        {
            int sphere = world.Shapes.AddSphere(default, 0.5f);
            int body = world.AddKinematic(sphere, Pose.Identity, Filter.Default);
            Assert.True(history.Track(body));
            Assert.False(history.SetGeneration(body, 1));
            history.Record(world);
            Assert.True(history.TryGetPose(world.Tick, body, out _));
            Assert.False(history.TryGetCurrentGeneration(world.Tick, body, out _));
        }
        finally
        {
            history.Dispose();
            world.Dispose();
        }
    }
}
