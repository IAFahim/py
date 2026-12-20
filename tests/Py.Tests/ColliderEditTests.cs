using Xunit;

namespace Py.Tests;

public unsafe class ColliderEditTests : IDisposable
{
    World world;
    readonly int sphere;
    readonly int box;
    readonly ushort other;

    public ColliderEditTests()
    {
        world = World.Create(16);
        sphere = world.Shapes.AddSphere(default, 0.5f);
        box = world.Shapes.AddBox(new V3(3f, 0f, 0f), new V3(0.25f, 1f, 0.75f), M.AxisAngle(V3.Up, 0.6f));
        other = world.AddMaterial(new Material { Friction = 0.2f, Response = CollisionResponse.CollideRaiseEvents });
    }

    public void Dispose() => world.Dispose();

    [Theory]
    [InlineData(1, false)]
    [InlineData(4, false)]
    [InlineData(1, true)]
    [InlineData(4, true)]
    public void ChangingTheResponseEndsTheOldContactAndStartsANewOne(int workers, bool initiallyTrigger)
    {
        world.Gravity = default;
        var trigger = world.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents });
        var surface = initiallyTrigger ? trigger : other;
        int wall = world.AddStatic(sphere, Pose.Identity, Filter.Default, surface);
        int actor = world.AddDynamic(sphere, new Pose(Q.Identity, new V3(0f, 0.97f, 0f)), 1f, Filter.Default);
        world.BodyRef(actor).Flags |= BodyFlags.ReportContacts | BodyFlags.ReportTriggers;
        world.Step(workers);
        Assert.Equal(1, world.Events.Length);
        Assert.Equal(ContactKind.Enter, world.Events[0].Kind);
        Assert.Equal(initiallyTrigger, world.Events[0].IsTrigger != 0);
        Assert.True(world.TrySetCollider(wall, sphere, initiallyTrigger ? other : trigger, Filter.Default));
        world.Step(workers);
        Assert.Equal(2, world.Events.Length);
        Assert.Equal(2, world.Transitions.Length);
        Assert.Equal(ContactKind.Leave, world.Events[world.Transitions[0]].Kind);
        Assert.Equal(initiallyTrigger, world.Events[0].IsTrigger != 0);
        Assert.Equal(ContactKind.Enter, world.Events[world.Transitions[1]].Kind);
        Assert.Equal(!initiallyTrigger, world.Events[1].IsTrigger != 0);
        world.Step(workers);
        Assert.Equal(0, world.Transitions.Length);
        Assert.Equal(ContactKind.Stay, world.Events[0].Kind);
    }

    RayCastHit Query(float x, Filter filter)
    {
        var ray = new RayCastInput { Origin = new V3(x, 10f, 0f), Direction = -V3.Up, MaxDistance = 20f, Filter = filter, IgnoreBody = -1 };
        RayCastHit hit;
        world.CastRays(&ray, &hit, 0, 1);
        return hit;
    }

    [Fact]
    public void InvalidHandlesAndDeadBodiesLeaveTheWorldUntouched()
    {
        int id = world.AddDynamic(sphere, Pose.Identity, 1f, Filter.Default);
        int dead = world.AddStatic(sphere, Pose.Identity, Filter.Default);
        world.Remove(dead);
        world.Step();
        ulong before = world.Digest();
        Assert.False(world.TrySetCollider(-1, box, other, Filter.Zero));
        Assert.False(world.TrySetCollider(world.BodyCount, box, other, Filter.Zero));
        Assert.False(world.TrySetCollider(dead, box, other, Filter.Zero));
        Assert.False(world.TrySetCollider(id, -1, other, Filter.Zero));
        Assert.False(world.TrySetCollider(id, world.Shapes.Shapes.Length, other, Filter.Zero));
        Assert.False(world.TrySetCollider(id, box, (ushort)world.Materials.Length, Filter.Zero));
        Assert.Equal(before, world.Digest());
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void StaticKinematicAndDynamicBodiesExposeNewBoundsLayersAndMaterial(int kind)
    {
        world.DynamicTree.Layered = true;
        var first = new Filter(1, 1);
        var second = new Filter(2, 2);
        int id = kind switch
        {
            0 => world.AddStatic(sphere, Pose.Identity, first),
            1 => world.AddKinematic(sphere, Pose.Identity, first),
            _ => world.AddDynamic(sphere, Pose.Identity, 1f, first)
        };
        world.UpdateBroadphase();
        ulong stamp = world.StaticTreeStamp;
        Assert.Equal(id, Query(0f, first).Body);
        Assert.Equal(-1, Query(3f, second).Body);
        Assert.True(world.TrySetCollider(id, box, other, second));
        Assert.Equal(Aabb.Transform(Pose.Identity, world.Shapes[box].LocalBounds), world.Bounds[id]);
        Assert.False(world.LayeredRaysReady);
        world.UpdateBroadphase();
        Assert.Equal(kind == 0, stamp != world.StaticTreeStamp);
        Assert.Equal(-1, Query(0f, first).Body);
        Assert.Equal(-1, Query(3f, first).Body);
        var hit = Query(3f, second);
        Assert.Equal(id, hit.Body);
        Assert.Equal(other, hit.Material);
        Assert.Equal(9f, hit.Distance, 0.0001f);
        if (kind == 0) Assert.Equal(default, world.Motions[id]);
        if (kind == 1)
        {
            var motion = Motion.Kinematic;
            motion.AngularExpansion = Attach.Reach(world.Shapes[box].LocalBounds, V3.Zero);
            Assert.Equal(motion, world.Motions[id]);
        }
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(2.3f)]
    public void DynamicShapeChangesReplaceTheInertiaFrameWithoutChangingWorldSpinOrMass(float mass)
    {
        var pose = new Pose(M.AxisAngle(V3.Right, -0.8f), V3.One);
        int id = world.AddDynamic(sphere, pose, mass, Filter.Default);
        ref var motion = ref world.MotionRef(id);
        motion.Angular = new V3(0.75f, -1f, 2f);
        motion.Linear = V3.Up;
        motion.GravityFactor = 0.4f;
        motion.LinearDamping = 0.1f;
        motion.AngularDamping = 0.2f;
        motion.MaxLinearSpeed = 25f;
        var before = motion;
        world.SetMassDirty(id);
        Assert.True(world.TrySetCollider(id, box, other, Filter.Default));
        var expected = Motion.FromMass(world.Shapes[box].Mass, mass);
        Assert.Equal(pose, world.Bodies[id].Pose);
        Assert.Equal(before.InvMass, motion.InvMass);
        Assert.Equal(before.Linear, motion.Linear);
        Assert.Equal(before.GravityFactor, motion.GravityFactor);
        Assert.Equal(before.LinearDamping, motion.LinearDamping);
        Assert.Equal(before.AngularDamping, motion.AngularDamping);
        Assert.Equal(before.MaxLinearSpeed, motion.MaxLinearSpeed);
        Assert.Equal(expected.CenterOfMass, motion.CenterOfMass);
        Assert.Equal(expected.AngularExpansion, motion.AngularExpansion);
        Assert.True(M.LengthSq(expected.InvInertia - motion.InvInertia) < 1e-10f);
        Assert.True(M.LengthSq((pose.rot * motion.CenterOfMass.rot) * motion.Angular - pose.rot * before.Angular) < 1e-10f);
        Assert.Equal(0UL, world.MassDirty[0]);
        Assert.True(world.TrySetCollider(id, sphere, 0, Filter.Default));
        Assert.Equal(before.CenterOfMass, motion.CenterOfMass);
        Assert.Equal(before.AngularExpansion, motion.AngularExpansion);
        Assert.True(M.LengthSq(before.Angular - motion.Angular) < 1e-10f);
    }

    [Fact]
    public void ActiveSpansOverrideTheNewBaseFilterUntilTheirEndTicks()
    {
        int id = world.AddDynamic(sphere, Pose.Identity, 1f, Filter.Default);
        var second = new Filter(2, 2);
        var third = new Filter(4, 4);
        var next = new Filter(8, 8);
        world.AddSpan(new ModeSpan { Body = id, StartTick = 0, EndTick = 4, Filter = second, ReplaceFilter = 1, SetMode = Modes.NoGravity });
        world.AddSpan(new ModeSpan { Body = id, StartTick = 1, EndTick = 3, Filter = third, ReplaceFilter = 1 });
        world.ApplySpans(1);
        world.Tick = 1;
        Assert.True(world.TrySetCollider(id, sphere, 0, next));
        Assert.Equal(next, world.Bodies[id].BaseFilter);
        Assert.Equal(third, world.Bodies[id].Filter);
        Assert.Equal(Modes.NoGravity, world.Bodies[id].Mode);
        world.Step();
        world.Step();
        Assert.Equal(third, world.Bodies[id].Filter);
        world.Step();
        Assert.Equal(second, world.Bodies[id].Filter);
        world.Step();
        Assert.Equal(next, world.Bodies[id].Filter);
        Assert.Equal(0u, world.Bodies[id].Mode);
    }

    [Fact]
    public void OnlyTheChangedColliderLosesWarmContactsAndJointImpulses()
    {
        int floor = world.AddStatic(world.Shapes.AddBox(V3.Up * -1f, new V3(10f, 0.5f, 10f), Q.Identity), Pose.Identity, Filter.Default);
        int left = world.AddDynamic(sphere, Pose.Identity, 1f, Filter.Default, other);
        int right = world.AddDynamic(sphere, new Pose(Q.Identity, V3.Right * 6f), 1f, Filter.Default, other);
        world.BodyRef(floor).Flags |= BodyFlags.ReportContacts;
        world.Step();
        Assert.Equal(2, world.WarmContacts.Length);
        Assert.Equal(2, world.ContactCache.Length);
        world.GapCache.Add(new CachedGap { BodyA = left, BodyB = right });
        world.GapCache.Add(new CachedGap { BodyA = floor, BodyB = right });
        var joint = Joint.Hinge(Joint.World, Pose.Identity, left, Pose.Identity);
        joint.LinearImpulse = joint.AngularImpulse = V3.One;
        joint.UpperImpulse = joint.LowerImpulse = joint.AxialImpulse = joint.MotorImpulse = joint.StepImpulse = 1f;
        world.AddJoint(joint);
        joint.BodyB = right;
        world.AddJoint(joint);
        Assert.True(world.TrySetCollider(left, box, other, Filter.Default));
        Assert.Equal(1, world.WarmContacts.Length);
        Assert.Equal(right, world.WarmContacts[0].BodyB);
        Assert.Equal(1, world.ContactCache.Length);
        Assert.Equal(right, world.ContactCache[0].BodyB);
        Assert.Equal(1, world.GapCache.Length);
        Assert.Equal(right, world.GapCache[0].BodyB);
        Assert.Equal(Joint.Hinge(Joint.World, Pose.Identity, left, Pose.Identity), world.Joints[0]);
        Assert.Equal(joint, world.Joints[1]);
        Assert.Equal(2, world.Touching.Length);
        Assert.Equal(2, world.Events.Length);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void FilterOrMaterialChangesClearContactStateAndEmitLeave(bool layers)
    {
        int support = world.AddStatic(sphere, Pose.Identity, Filter.Default);
        world.AddDynamic(sphere, new Pose(Q.Identity, V3.Up), 1f, Filter.Default, other);
        world.BodyRef(support).Flags |= BodyFlags.ReportContacts;
        world.Step();
        Assert.Equal(1, world.WarmContacts.Length);
        Assert.Equal(1, world.Events.Length);
        Assert.Equal(ContactKind.Enter, world.Events[0].Kind);
        var none = world.AddMaterial(new Material { Response = CollisionResponse.None });
        Assert.True(world.TrySetCollider(support, sphere, layers ? (ushort)0 : none, layers ? Filter.Zero : Filter.Default));
        Assert.Equal(0, world.WarmContacts.Length);
        Assert.Equal(0, world.ContactCache.Length);
        world.Step();
        Assert.Equal(1, world.Events.Length);
        Assert.Equal(ContactKind.Leave, world.Events[0].Kind);
    }

    [Fact]
    public void ChangedSupportWakesTheOldAndNewFootprintsButAnUnchangedAssignmentDoesNothing()
    {
        int left = world.Shapes.AddBox(new V3(0f, -1f, 0f), new V3(1f, 0.5f, 1f), Q.Identity);
        int middle = world.Shapes.AddBox(new V3(4f, -1f, 0f), new V3(1f, 0.5f, 1f), Q.Identity);
        int moving = world.AddStatic(left, Pose.Identity, Filter.Default);
        world.AddStatic(middle, Pose.Identity, Filter.Default);
        world.AddStatic(left, new Pose(Q.Identity, V3.Right * 8f), Filter.Default);
        int old = world.AddDynamic(sphere, Pose.Identity, 1f, Filter.Default);
        int next = world.AddDynamic(sphere, new Pose(Q.Identity, V3.Right * 4f), 1f, Filter.Default);
        int unrelated = world.AddDynamic(sphere, new Pose(Q.Identity, V3.Right * 8f), 1f, Filter.Default);
        for (int i = 0; i < 90; i++) world.Step();
        Assert.Equal(0, world.AwakeCount);
        ulong before = world.Digest();
        Assert.True(world.TrySetCollider(moving, left, 0, Filter.Default));
        Assert.Equal(before, world.Digest());
        Assert.True(world.TrySetCollider(moving, middle, 0, Filter.Default));
        Assert.False(world.IsSleeping(old));
        Assert.False(world.IsSleeping(next));
        Assert.True(world.IsSleeping(unrelated));
        world.Step();
        Assert.True(world.Motions[old].Linear.y < 0f);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void ShapeSwitchesReachTheNextSolveAndReplayAfterRestore(int workers)
    {
        world.Gravity = default;
        int wall = world.AddStatic(sphere, new Pose(Q.Identity, V3.Right * 3f), Filter.Default, other);
        int moving = world.AddDynamic(sphere, Pose.Identity, 2f, Filter.Default);
        world.BodyRef(wall).Flags |= BodyFlags.ReportContacts;
        world.Step();
        Assert.Equal(0, world.Events.Length);
        byte* saved = stackalloc byte[world.SnapshotSize];
        world.Capture(saved);
        ulong expected = 0;
        for (int round = 0; round < 2; round++)
        {
            if (round != 0) world.Restore(saved, workers);
            Assert.Equal(sphere, world.Bodies[moving].Shape);
            Assert.True(world.TrySetCollider(moving, box, 0, Filter.Default));
            world.Step(workers);
            Assert.Equal(1, world.Events.Length);
            Assert.Equal(ContactKind.Enter, world.Events[0].Kind);
            Assert.True(world.TrySetCollider(wall, box, other, Filter.Default));
            world.Step(workers);
            Assert.Equal(1, world.Events.Length);
            Assert.Equal(ContactKind.Leave, world.Events[0].Kind);
            if (round == 0) expected = world.Digest();
            else Assert.Equal(expected, world.Digest());
        }
    }
}
