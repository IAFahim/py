using Unity.Collections;
using Unity.Entities;
using Xunit;
using Vector3 = UnityEngine.Vector3;

namespace Py.Unity.Tests;

public unsafe class JointAuthoringTests : IDisposable
{
    World world;
    readonly int a;
    readonly int b;
    readonly int shape;
    readonly Entity first = new() { Index = 7, Version = 1 };
    readonly Entity second = new() { Index = 8, Version = 1 };

    public JointAuthoringTests()
    {
        world = World.Create(8);
        world.FixedDelta = 1f / 60f;
        shape = world.Shapes.AddSphere(default, 0.5f);
        a = world.AddStatic(shape, Pose.Identity, Filter.Zero);
        b = world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
    }

    public void Dispose() => world.Dispose();

    PyJoint Link(PyJointAuthoring settings) => settings.ToDefinition(first, second, Vector3.one, Vector3.one);

    PyJoint KickServo(out int bar)
    {
        world.Gravity = default;
        world.SolverIterations = 1;
        var axis = new V3(1f, 0f, 0f);
        int box = world.Shapes.AddBox(default, new V3(0.25f), Q.Identity);
        bar = world.AddDynamic(box, new Pose(M.AxisAngle(axis, 3.12f), default), 2f, Filter.Zero);
        world.Motions[bar].Angular = axis * 500f;
        var servo = Joint.Servo(a, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
        servo.EnableLimit = 1;
        servo.LowerAngle = -3f;
        servo.UpperAngle = 3f;
        var link = new PyJoint { BodyA = first, BodyB = second, Constraint = servo };
        StepServo(ref link, bar);
        Assert.True(world.Bodies[bar].Pose.rot.w < 0f);
        world.Motions[bar].Angular = default;
        link.Constraint.LinearImpulse = link.Constraint.AngularImpulse = default;
        link.Constraint.AxialImpulse = link.Constraint.LowerImpulse = link.Constraint.UpperImpulse = 0f;
        return link;
    }

    void StepServo(ref PyJoint link, int bar)
    {
        int slot = link.Attach(ref world, 1, a, bar);
        world.Step();
        link.Detach(ref world, 1, slot);
    }

    [Fact]
    public void ServoReturnsInsideStopsWhenItsSlotChanges()
    {
        var link = KickServo(out int bar);
        world.AddJoint(Joint.Hinge(a, Pose.Identity, b, Pose.Identity));
        StepServo(ref link, bar);
        Assert.True(world.Motions[bar].Angular.x < 0f);
        for (int i = 0; i < 600; i++)
        {
            StepServo(ref link, bar);
            Assert.True(world.Bodies[bar].Pose.rot.w > -0.99f);
        }
        Assert.InRange(MathF.Abs(world.Bodies[bar].Pose.rot.x), 0f, 0.001f);
    }

    [Fact]
    public void DetachedServoReplaysFromComponentAndWorld()
    {
        var link = KickServo(out int bar);
        var saved = link;
        byte* snapshot = stackalloc byte[world.SnapshotSize];
        world.Capture(snapshot);
        for (int i = 0; i < 5; i++) StepServo(ref link, bar);
        ulong expected = world.Digest();
        world.Restore(snapshot);
        link = saved;
        for (int i = 0; i < 5; i++) StepServo(ref link, bar);
        Assert.Equal(expected, world.Digest());
    }

    [Fact]
    public void DetachedServoLeavesNoSnapshotHistory()
    {
        KickServo(out _);
        ulong expected = world.Digest();
        byte* snapshot = stackalloc byte[world.SnapshotSize];
        world.Capture(snapshot);
        world.Restore(snapshot);
        Assert.Equal(expected, world.Digest());
    }

    [Theory]
    [InlineData(PyJointKind.BallSocket, JointType.BallSocket)]
    [InlineData(PyJointKind.Fixed, JointType.Fixed)]
    [InlineData(PyJointKind.Distance, JointType.Distance)]
    [InlineData(PyJointKind.Rope, JointType.Distance)]
    [InlineData(PyJointKind.Hinge, JointType.Hinge)]
    [InlineData(PyJointKind.Prismatic, JointType.Prismatic)]
    public void AuthoringMatchesCoreFramesLengthsAndDriveUnits(PyJointKind kind, JointType type)
    {
        var settings = new PyJointAuthoring
        {
            Kind = kind, Order = -2, BreakImpulse = 4f,
            AnchorA = new Vector3(1f, 2f, -3f), AnchorB = new Vector3(3f, 0f, 1f),
            AxisA = default, ReferenceA = new Vector3(0f, 1f, 0f),
            AxisB = new Vector3(0f, 0f, 2f), ReferenceB = new Vector3(0f, 0f, 1f),
            Limit = true, Minimum = -2f, Maximum = 3f, LowerAngle = 90f, UpperAngle = -45f,
            Drive = PyJointDrive.Target, Target = 30f, Stiffness = 20f, Damping = 7f, MaxEffort = 10f
        };
        var link = settings.ToDefinition(first, second, new Vector3(1f, 3f, -2f), new Vector3(2f, 1f, 3f));
        Assert.Equal(first, link.BodyA);
        Assert.Equal(second, link.BodyB);
        Assert.Equal(-2, link.Order);
        var c = link.Constraint;
        Assert.Equal(type, c.Type);
        Assert.Equal(4f, c.BreakImpulse);
        Assert.Equal(Joint.World, c.BodyA);
        Assert.Equal(Joint.World, c.BodyB);
        Assert.Equal(new V3(1f, 6f, -6f), c.FrameA.pos);
        Assert.Equal(new V3(6f, 0f, 3f), c.FrameB.pos);
        if (type == JointType.Distance)
        {
            Assert.Equal(0f, c.MinDistance);
            Assert.Equal(3f, c.MaxDistance);
            settings.Minimum = 2f;
            Assert.Equal(kind == PyJointKind.Rope ? 0f : 2f, Link(settings).Constraint.MinDistance);
        }
        if (type is JointType.Fixed or JointType.Hinge or JointType.Prismatic)
        {
            Assert.True(M.LengthSq(c.FrameA.rot * V3.Right - V3.Up) < 1e-10f);
            Assert.True(M.LengthSq(c.FrameB.rot * V3.Right - V3.Forward) < 1e-10f);
        }
        if (type is JointType.Hinge or JointType.Prismatic)
        {
            Assert.Equal(1, c.EnableLimit);
            Assert.Equal(1, c.EnableDrive);
            Assert.Equal(0, c.EnableMotor);
            Assert.Equal(type == JointType.Hinge ? M.Pi / 6f : 30f, c.Drive.TargetPosition, 0.00001f);
            Assert.Equal(20f, c.Drive.Stiffness);
            Assert.Equal(7f, c.Drive.Damping);
            Assert.Equal(10f, c.Drive.MaxForce);
        }
        else Assert.Equal(0, c.EnableDrive);
        if (type == JointType.Hinge)
        {
            Assert.Equal(-M.Pi / 4f, c.LowerAngle, 0.00001f);
            Assert.Equal(M.Pi / 2f, c.UpperAngle, 0.00001f);
        }
        if (type == JointType.Prismatic)
        {
            Assert.Equal(-2f, c.MinDistance);
            Assert.Equal(3f, c.MaxDistance);
        }
    }

    [Theory]
    [InlineData(PyJointKind.Hinge)]
    [InlineData(PyJointKind.Prismatic)]
    public void MotorMovesTheDynamicEndpointAndPreservesCallerJointSlots(PyJointKind kind)
    {
        var caller = Joint.Rope(Joint.World, default, a, default, 12f);
        int reserved = world.AddJoint(caller);
        var settings = new PyJointAuthoring { Kind = kind, Drive = PyJointDrive.Speed, Speed = kind == PyJointKind.Hinge ? 180f : 2f };
        var link = Link(settings);
        for (int tick = 0; tick < 12; tick++)
        {
            int slot = link.Attach(ref world, 1, a, b);
            Assert.Equal(1, slot);
            world.Step();
            link.Detach(ref world, 1, slot);
            Assert.Equal(1, world.Joints.Length);
            Assert.Equal(caller, world.Joints[reserved]);
        }
        if (kind == PyJointKind.Hinge) Assert.Equal(M.Pi, world.MotionRef(b).Angular.y, 0.02f);
        else Assert.Equal(0.4f, world.BodyRef(b).Pose.pos.y, 0.02f);
    }

    [Fact]
    public void BrokenJointsDoNotRestartOnTheNextTick()
    {
        var link = Link(new PyJointAuthoring { Kind = PyJointKind.Fixed, BreakImpulse = 0.001f });
        int slot = link.Attach(ref world, 1, a, b);
        world.Step();
        link.Detach(ref world, 1, slot);
        Assert.Equal(1, link.Constraint.Broken);
        Assert.Equal(0, link.Constraint.Enabled);
        Assert.Equal(-1, link.Attach(ref world, 1, a, b));
        link.Detach(ref world, 1, -1);
        Assert.Equal(1, link.Constraint.Broken);
        Assert.Equal(0, world.Joints.Length);
    }

    [Theory]
    [InlineData("body")]
    [InlineData("time")]
    [InlineData("world")]
    [InlineData("disabled")]
    public void OnlyConsecutiveTicksOnTheSameEndpointsRetainWarmImpulses(string change)
    {
        var link = Link(new PyJointAuthoring());
        int session = 1;
        int slot = link.Attach(ref world, session, a, b);
        ref var c = ref world.Joints[slot];
        c.MotorImpulse = c.LowerImpulse = c.UpperImpulse = c.StepImpulse = c.AxialImpulse = 3f;
        c.AngularImpulse = c.LinearImpulse = V3.One;
        link.Detach(ref world, session, slot);
        slot = link.Attach(ref world, session, a, b);
        Assert.Equal(3f, world.Joints[slot].MotorImpulse);
        link.Detach(ref world, session, slot);
        if (change == "body")
        {
            world.Remove(b);
            Assert.Equal(-1, link.Attach(ref world, session, a, b));
            Assert.Equal(b, world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero));
            link.BodyB.Version++;
        }
        if (change == "time") world.Tick++;
        if (change == "world") session++;
        if (change == "disabled") link.Detach(ref world, session, -1);
        slot = link.Attach(ref world, session, a, b);
        Assert.Equal(0, slot);
        var reset = world.Joints[slot];
        Assert.Equal(0f, reset.MotorImpulse);
        Assert.Equal(0f, reset.StepImpulse);
        Assert.Equal(0f, reset.AxialImpulse);
        Assert.Equal(0f, reset.UpperImpulse);
        Assert.Equal(0f, reset.LowerImpulse);
        Assert.Equal(V3.Zero, reset.AngularImpulse);
        Assert.Equal(V3.Zero, reset.LinearImpulse);
        link.Detach(ref world, session, slot);
    }

    [Fact]
    public void OrderAndOwnerBreakTiesRegardlessOfCollectionOrder()
    {
        var entries = new NativeList<PyJointEntry>(3, Allocator.Temp);
        try
        {
            entries.Add(new PyJointEntry { Owner = second, Key = new PyJointOrder(new PyJoint { Order = 2 }, a, b) });
            entries.Add(new PyJointEntry { Owner = new Entity { Index = 12 }, Key = new PyJointOrder(new PyJoint { Order = -1 }, a, b) });
            entries.Add(new PyJointEntry { Owner = first, Key = new PyJointOrder(new PyJoint { Order = 2 }, a, b) });
            entries.Sort();
            Assert.Equal(12, entries[0].Owner.Index);
            Assert.Equal(first, entries[1].Owner);
            Assert.Equal(second, entries[2].Owner);
        }
        finally
        {
            entries.Dispose();
        }
    }

    [Fact]
    public void JointKeyUsesOrderThenBothEndpointIdsThenHierarchyBeforeEntityAllocation()
    {
        static PyJointEntry Link(int order, int a, int b, ulong rank, int index) => new()
        {
            Key = new PyJointOrder(new PyJoint { Order = order, StableId = rank }, a, b),
            Owner = new Entity { Index = index }
        };
        var entries = new NativeList<PyJointEntry>(5, Allocator.Temp);
        try
        {
            entries.Add(Link(0, 2, 3, 1, 1));
            entries.Add(Link(0, 1, 4, 1, 2));
            entries.Add(Link(0, 1, 2, 1ul << 32, 3));
            entries.Add(Link(0, 1, 2, 5, 4));
            entries.Add(Link(-1, 7, 8, 9, 5));
            entries.Sort();
            for (int i = 0; i < 5; i++) Assert.Equal(5 - i, entries[i].Owner.Index);
        }
        finally
        {
            entries.Dispose();
        }
    }

    [Fact]
    public void ReversingOwnerAllocationLeavesAChainBitExactUnlessOrderIsOverridden()
    {
        var canonical = Chain(false, false);
        Assert.Equal(canonical, Chain(true, false));
        var reversed = Chain(false, true);
        Assert.NotEqual(canonical[0], reversed[0]);
        Assert.Equal(reversed, Chain(true, true));
    }

    static ulong[] Chain(bool reverseOwners, bool lowerFirst)
    {
        var simulation = World.Create(4);
        var entries = new NativeList<PyJointEntry>(2, Allocator.Temp);
        try
        {
            int sphere = simulation.Shapes.AddSphere(V3.Zero, 0.2f);
            int pivot = simulation.AddStatic(sphere, new Pose(Q.Identity, V3.Up * 4), Filter.Default);
            int upper = simulation.AddDynamic(sphere, new Pose(Q.Identity, V3.Up * 3), 1f, Filter.Default);
            int lower = simulation.AddDynamic(sphere, new Pose(Q.Identity, V3.Up * 2), 2f, Filter.Default);
            simulation.MotionRef(lower).Linear = new V3(2, 0, 0);
            var links = new PyJoint[2];
            for (int i = 0; i < links.Length; i++)
            {
                links[i] = new PyJoint
                {
                    BodyA = new Entity { Index = i + 3 },
                    BodyB = new Entity { Index = i + 4 },
                    Constraint = Joint.Ball(Joint.World, V3.Down * 0.5f, Joint.World, V3.Up * 0.5f),
                    Order = lowerFirst && i == 1 ? -1 : 0
                };
            }
            var trace = new ulong[60];
            for (int tick = 0; tick < trace.Length; tick++)
            {
                entries.Clear();
                for (int owner = 0; owner < 2; owner++)
                {
                    int i = reverseOwners ? 1 - owner : owner;
                    entries.Add(new PyJointEntry
                    {
                        Owner = new Entity { Index = owner + 1 },
                        Key = new PyJointOrder(links[i], i == 0 ? pivot : upper, i == 0 ? upper : lower)
                    });
                }
                entries.Sort();
                for (int j = 0; j < 2; j++)
                {
                    var item = entries[j];
                    int i = reverseOwners ? 2 - item.Owner.Index : item.Owner.Index - 1;
                    item.Slot = links[i].Attach(ref simulation, 1, item.Key.BodyA, item.Key.BodyB);
                    entries[j] = item;
                }
                simulation.Step();
                for (int j = 1; j >= 0; j--)
                {
                    var item = entries[j];
                    int i = reverseOwners ? 2 - item.Owner.Index : item.Owner.Index - 1;
                    links[i].Detach(ref simulation, 1, item.Slot);
                }
                trace[tick] = simulation.Digest();
            }
            return trace;
        }
        finally
        {
            entries.Dispose();
            simulation.Dispose();
        }
    }

    [Fact]
    public void WarmSetupAttachmentAndDetachmentAllocateNothing()
    {
        var settings = new PyJointAuthoring { Drive = PyJointDrive.Speed, Speed = 90f };
        var link = Link(settings);
        int slot = link.Attach(ref world, 1, a, b);
        link.Detach(ref world, 1, slot);
        int capacity = world.Joints.Capacity;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 512; i++)
        {
            link = Link(settings);
            slot = link.Attach(ref world, 1, a, b);
            link.Detach(ref world, 1, slot);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0, bytes);
        Assert.Equal(capacity, world.Joints.Capacity);
        Assert.Equal(0, world.Joints.Length);
    }
}
