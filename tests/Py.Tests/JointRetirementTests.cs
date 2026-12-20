using Xunit;

namespace Py.Tests;

public unsafe class JointRetirementTests : IDisposable
{
    World world;
    readonly int shape;
    readonly int target;

    public JointRetirementTests()
    {
        world = World.Create(8);
        shape = world.Shapes.AddSphere(default, 0.25f);
        target = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
    }

    public void Dispose() => world.Dispose();

    static void Retired(in Joint joint)
    {
        Assert.Equal(0, joint.Enabled);
        Assert.Equal(Joint.World, joint.BodyA);
        Assert.Equal(Joint.World, joint.BodyB);
        Assert.Equal(V3.Zero, joint.LinearImpulse);
        Assert.Equal(V3.Zero, joint.AngularImpulse);
        Assert.Equal(0f, joint.AxialImpulse);
        Assert.Equal(0f, joint.MotorImpulse);
        Assert.Equal(0f, joint.LowerImpulse);
        Assert.Equal(0f, joint.UpperImpulse);
        Assert.Equal(0f, joint.StepImpulse);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void RecycledBodiesDoNotInheritWorldAnchors(bool targetFirst, bool revive)
    {
        world.Gravity = default;
        int slot = world.AddJoint(targetFirst
            ? Joint.Fixed(target, Pose.Identity, Joint.World, Pose.Identity)
            : Joint.Fixed(Joint.World, Pose.Identity, target, Pose.Identity));
        world.Step();
        var body = world.Bodies[target];
        var motion = world.Motions[target];
        world.Remove(target);
        body.Pose.pos = new V3(10f, 0f, 0f);
        if (revive) Assert.True(world.Revive(target, body, motion));
        else Assert.Equal(target, world.AddDynamic(shape, body.Pose, 1f, Filter.Zero));
        for (int i = 0; i < 10; i++) world.Step();
        Assert.Equal(body.Pose.pos, world.Bodies[target].Pose.pos);
        Retired(world.Joints[slot]);
        world.Joints[slot].Enabled = 1;
        world.Step();
        Assert.Equal(body.Pose.pos, world.Bodies[target].Pose.pos);
    }

    [Fact]
    public void RemovingBothEndsKeepsUnrelatedSlotsAndRetiresActiveDisabledAndBrokenJoints()
    {
        int other = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
        int active = world.AddJoint(Joint.Servo(target, Pose.Identity, other, Pose.Identity, 0.4f, 50f, 8f, 10f));
        int unrelated = world.AddJoint(Joint.Fixed(Joint.World, Pose.Identity, other, Pose.Identity));
        var disabled = Joint.Prismatic(other, Pose.Identity, target, Pose.Identity, -1f, 2f);
        disabled.Enabled = 0;
        disabled.AngularImpulse = disabled.LinearImpulse = V3.One;
        disabled.MotorImpulse = disabled.UpperImpulse = disabled.LowerImpulse = disabled.AxialImpulse = 1f;
        int dormant = world.AddJoint(disabled);
        var weak = Joint.Fixed(Joint.World, new Pose(Q.Identity, V3.Up), target, Pose.Identity);
        weak.BreakImpulse = 0.001f;
        int broken = world.AddJoint(weak);
        world.Step();
        Assert.Equal(1, world.Joints[broken].Broken);
        var expected = world.Joints[unrelated];
        world.Remove(target);
        world.Remove(target);
        Assert.Equal(4, world.Joints.Length);
        Assert.Equal(expected, world.Joints[unrelated]);
        Assert.Equal(0.4f, world.Joints[active].Drive.TargetPosition);
        Assert.Equal(0, world.Joints[active].Broken);
        Assert.Equal(1, world.Joints[broken].Broken);
        Assert.Equal(-1f, world.Joints[dormant].MinDistance);
        Retired(world.Joints[active]);
        Retired(world.Joints[dormant]);
        Retired(world.Joints[broken]);
        world.Remove(other);
        Retired(world.Joints[unrelated]);
        Assert.Equal(4, world.AddJoint(Joint.Ball(Joint.World, default, Joint.World, default)));
    }

    [Fact]
    public void LosingADistantSupportWakesItsSleepingDependentsOnly()
    {
        int support = world.AddStatic(shape, new Pose(Q.Identity, V3.Up * 10f), Filter.Zero);
        int second = world.AddDynamic(shape, new Pose(Q.Identity, V3.Right * 2f), 1f, Filter.Zero);
        int unrelated = world.AddDynamic(shape, new Pose(Q.Identity, V3.Right * 4f), 1f, Filter.Zero);
        world.AddJoint(Joint.Fixed(support, new Pose(Q.Identity, V3.Up * -10f), target, Pose.Identity));
        world.AddJoint(Joint.Fixed(second, Pose.Identity, support, new Pose(Q.Identity, V3.Right * 2f - V3.Up * 10f)));
        world.AddJoint(Joint.Fixed(Joint.World, new Pose(Q.Identity, V3.Right * 4f), unrelated, Pose.Identity));
        for (int i = 0; i < 90; i++) world.Step();
        Assert.True(world.IsSleeping(target));
        Assert.True(world.IsSleeping(second));
        Assert.True(world.IsSleeping(unrelated));
        world.Remove(support);
        Assert.False(world.IsSleeping(target));
        Assert.False(world.IsSleeping(second));
        Assert.True(world.IsSleeping(unrelated));
        for (int i = 0; i < 10; i++) world.Step();
        Assert.True(world.Bodies[target].Pose.pos.y < -0.1f);
        Assert.True(world.Bodies[second].Pose.pos.y < -0.1f);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void RestoringBeforeOrAfterRetirementReplaysTheSameSlotLifecycle(int workers)
    {
        int slot = world.AddJoint(Joint.Fixed(target, Pose.Identity, Joint.World, Pose.Identity));
        world.Step(workers);
        ulong before = world.Digest();
        byte* live = stackalloc byte[world.SnapshotSize];
        world.Capture(live, workers);
        world.Remove(target);
        ulong after = world.Digest();
        byte* removed = stackalloc byte[world.SnapshotSize];
        world.Capture(removed, workers);
        var pose = new Pose(Q.Identity, V3.Right * 4f);
        Assert.Equal(target, world.AddDynamic(shape, pose, 1f, Filter.Zero));
        world.Step(workers);
        ulong expected = world.Digest();

        world.Restore(live, workers);
        Assert.Equal(before, world.Digest());
        Assert.Equal(target, world.Joints[slot].BodyA);
        Assert.Equal(1, world.Joints[slot].Enabled);
        world.Remove(target);
        Assert.Equal(after, world.Digest());
        world.Restore(removed, workers);
        Assert.Equal(after, world.Digest());
        Retired(world.Joints[slot]);
        Assert.Equal(target, world.AddDynamic(shape, pose, 1f, Filter.Zero));
        world.Step(workers);
        Assert.Equal(expected, world.Digest());
        Assert.Equal(4f, world.Bodies[target].Pose.pos.x);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(16)]
    public void WarmRemoveAndReplaceAllocateNothing(int count)
    {
        var joint = Joint.Ball(Joint.World, default, target, default);
        for (int j = 0; j < count; j++) world.AddJoint(joint);
        world.Remove(target);
        world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 512; i++)
        {
            for (int j = 0; j < count; j++) world.Joints[j] = joint;
            world.Remove(target);
            world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0L, bytes);
        Assert.Equal(count, world.Joints.Length);
        for (int i = 0; i < count; i++) Retired(world.Joints[i]);
    }
}
