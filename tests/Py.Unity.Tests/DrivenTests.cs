using Py.Character;
using Unity.Mathematics;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class DrivenTests : IDisposable
{
    const float Dt = 1f / 60f;
    World world = World.Create(32);
    PyCharacterHost host = PyCharacterHost.Create();
    PyDrivenFrame frame;
    readonly PyCharacterControl control;
    readonly PyPlatformerDefinition profile;
    readonly int deck;
    readonly int actor;
    readonly int shape;

    public DrivenTests()
    {
        world.FixedDelta = Dt;
        shape = world.Shapes.AddBox(new V3(0f, -0.25f, 0f), new V3(4f, 0.25f, 4f), Q.Identity);
        deck = world.AddKinematic(shape, Pose.Identity, Filter.Default);
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyCharacterAsset>();
        control = asset.ToControl();
        profile = UnityEngine.ScriptableObject.CreateInstance<PyPlatformerAsset>().ToDefinition(asset.ToDefinition(), control);
        actor = host.Add(ref world, asset.ToDefinition(), new Pose(Q.Identity, new V3(2f, 0.05f, 0f)));
        for (int i = 0; i < 20; i++) Ride(Pose.Identity);
        Assert.Equal(deck, host.Characters.States[0].Parent);
    }

    public void Dispose()
    {
        host.Dispose();
        frame.Dispose();
        world.Dispose();
    }

    void Ride(Pose target, bool jump = false, float3 move = default, PyPlatformerInput input = default, bool anchor = false, bool swim = false)
    {
        frame.Begin(world.BroadphaseStamp == 0);
        frame.Apply(ref world, deck, target);
        if (host.Platformer != null)
        {
            host.Platformer->Begin(host.Count);
            host.Platformer->Set(ref world, ref host.Characters, actor, profile, input);
            if (anchor) host.Platformer->Environment.Add(new V3(1f, 7f, 0f), deck);
            if (swim) host.Platformer->Environment.Add(new PyPlatformerZone
            {
                Kind = PyPlatformerZoneKind.Water, Region = new Aabb(new V3(-10f), new V3(10f)), Filter = Filter.Default
            });
            host.Platformer->Prepare(ref world, ref host.Characters);
        }
        fixed (PyDrivenFrame* current = &frame) host.SyncPlatforms(ref world, current);
        host.BeginInputs();
        host.SetInput(actor, new PyCharacterInput { Jump = jump, Move = move }, control);
        host.Tick(ref world, Dt);
        world.Step();
    }

    PlatformerState State => host.Platformer->StateOf(host.Characters.CharacterOf(actor)).Value;

    [Fact]
    public void ProfiledRiderRespondsToMovementAndConsecutiveJumpRequests()
    {
        host.EnableProfiles();
        for (int tick = 1; tick <= 8; tick++)
            Ride(new Pose(Q.Identity, new V3(tick * 0.1f, 0f, 0f)), move: new float3(0f, 0f, 1f));
        Assert.Equal(deck, host.Characters.States[0].Parent);
        Assert.True(world.BodyRef(actor).Pose.pos.z > 0.1f);
        Assert.Equal(2.8f, world.BodyRef(actor).Pose.pos.x, 0.002f);
        Ride(new Pose(Q.Identity, V3.Right * 0.9f), true);
        Assert.False(host.StateOf(actor).IsGrounded);
        Assert.Equal(1, State.AirJumps);
        Ride(new Pose(Q.Identity, V3.Right), true);
        Assert.Equal(0, State.AirJumps);
    }

    [Fact]
    public void HoldingProfileJumpDoesNotConsumeAnAirJump()
    {
        host.EnableProfiles();
        var held = new PyPlatformerInput { Held = PlatformerButtons.Jump };
        Ride(Pose.Identity, input: held);
        Ride(Pose.Identity, input: held);
        Assert.Equal(1, State.AirJumps);
        Assert.True(State.HeldJump > 0f);
    }

    [Fact]
    public void RemovingTheAttachmentReleasesTheRopeWhileTheDeckStillExists()
    {
        host.EnableProfiles();
        Ride(Pose.Identity);
        Ride(Pose.Identity, true);
        Ride(Pose.Identity, input: new PyPlatformerInput { Pressed = PlatformerButtons.Interact }, anchor: true);
        Assert.True(State.Anchored);
        Ride(Pose.Identity);
        Assert.False(State.Anchored);
        Assert.Equal(PlatformerMode.Air, State.Mode);
        Assert.True(world.BodyRef(deck).IsAlive);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MovingRopeReleasesBeforeSameIdReturnsAndWaterOverridesAir(bool batch)
    {
        host.EnableProfiles();
        Ride(Pose.Identity);
        Ride(Pose.Identity, true);
        Ride(Pose.Identity, input: new PyPlatformerInput { Pressed = PlatformerButtons.Interact }, anchor: true);
        Assert.Equal(PlatformerMode.Rope, State.Mode);
        Assert.Equal(deck, State.AnchorBody);
        var target = new Pose(M.AxisAngle(V3.Up, 0.2f), V3.Right * 0.1f);
        Ride(target, anchor: true);
        Assert.Equal(target.Apply(new V3(1f, 7f, 0f)), State.Anchor);
        int extra = world.AddKinematic(shape, new Pose(Q.Identity, -V3.Up * 10f), Filter.Default);
        fixed (PyCharacterHost* h = &host)
        {
            var retired = new PyBodyRetirements(h, world.Bodies.Length, batch ? 2 : 1);
            if (batch)
            {
                retired.Retire(extra);
                world.Remove(extra);
            }
            retired.Retire(deck);
            world.Remove(deck);
            retired.Finish();
        }
        Assert.False(State.Anchored);
        Assert.Equal(0, host.Platformer->Environment.Attached.Length);
        var replacement = new Pose(Q.Identity, V3.Right * 50f);
        Assert.Equal(deck, world.AddKinematic(shape, replacement, Filter.Default));
        world.UpdateBroadphase();
        Ride(replacement);
        Assert.Equal(PlatformerMode.Air, State.Mode);
        Assert.InRange(world.BodyRef(actor).Pose.pos.x, 1f, 3f);
        Ride(replacement, swim: true);
        Assert.Equal(PlatformerMode.Swim, State.Mode);
        Ride(replacement);
        Assert.Equal(PlatformerMode.Air, State.Mode);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TranslatingAndRotatingDeckCarriesOffsetRiderUntilJump(bool profiled)
    {
        if (profiled) host.EnableProfiles();
        for (int i = 1; i <= 60; i++)
        {
            var target = new Pose(M.AxisAngle(V3.Up, i * (1.5707963f / 60f)), new V3(i * 0.1f, 0f, 0f));
            Ride(target);
            var point = target.Apply(new V3(2f, 0f, 0f));
            var rider = world.BodyRef(actor).Pose.pos;
            Assert.Equal(point.x, rider.x, 0.002f);
            Assert.Equal(point.z, rider.z, 0.002f);
            Assert.True(host.StateOf(actor).IsGrounded);
        }
        var rotation = world.BodyRef(deck).Pose.rot;
        Ride(new Pose(rotation, new V3(6.1f, 0f, 0f)), true);
        Assert.Equal(-1, host.Characters.States[0].Parent);
        Assert.False(host.StateOf(actor).IsGrounded);
        Assert.InRange(host.StateOf(actor).Velocity.x, 5.9f, 6.1f);
        Ride(new Pose(rotation, new V3(-10f, 0f, 0f)));
        Assert.InRange(world.BodyRef(actor).Pose.pos.x, 6.1f, 6.4f);
        Assert.True(world.BodyRef(actor).Pose.pos.y > 0.1f);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RetiringAndReusingDeckDoesNotTeleportRider(bool batch)
    {
        int extra = world.AddKinematic(shape, new Pose(Q.Identity, new V3(0f, -10f, 0f)), Filter.Default);
        fixed (PyCharacterHost* h = &host)
        {
            var retired = new PyBodyRetirements(h, world.Bodies.Length, batch ? 2 : 1);
            if (batch)
            {
                retired.Retire(extra);
                world.Remove(extra);
            }
            retired.Retire(deck);
            world.Remove(deck);
            retired.Finish();
        }
        Assert.Equal(-1, host.Characters.PlatformOf(deck));
        Assert.Equal(-1, host.Characters.States[0].Parent);
        Assert.False(host.StateOf(actor).IsGrounded);
        var target = new Pose(Q.Identity, new V3(50f, 0f, 0f));
        Assert.Equal(deck, world.AddKinematic(shape, target, Filter.Default));
        world.UpdateBroadphase();
        Ride(target);
        Assert.Equal(2f, world.BodyRef(actor).Pose.pos.x, 0.001f);
        Assert.False(host.StateOf(actor).IsGrounded);
    }

    [Fact]
    public void DrivenMembershipChangesIgnoreChunkOrderAndMissingTags()
    {
        int a = world.AddKinematic(shape, Pose.Identity, Filter.Default);
        int b = world.AddKinematic(shape, Pose.Identity, Filter.Default);
        fixed (PyDrivenFrame* current = &frame)
        {
            frame.Begin(true);
            frame.Apply(ref world, a, Pose.Identity);
            frame.Apply(ref world, b, Pose.Identity);
            frame.Apply(ref world, deck, Pose.Identity);
            frame.Apply(ref world, actor, world.BodyRef(actor).Pose);
            host.SyncPlatforms(ref world, current);
            Assert.Equal(3, host.Characters.Platforms.Length);
            frame.Begin(false);
            frame.Apply(ref world, b, new Pose(Q.Identity, V3.Right));
            frame.Apply(ref world, deck, Pose.Identity);
            host.SyncPlatforms(ref world, current);
            Assert.Equal(2, host.Characters.Platforms.Length);
            Assert.Equal(-1, host.Characters.PlatformOf(a));
            Assert.Equal(V3.Zero, host.Characters.Tracked(b).Previous.pos);
            Assert.Equal(V3.Right, host.Characters.Tracked(b).Current.pos);
            Assert.Equal(V3.Zero, host.Characters.Tracked(deck).Current.pos);
        }
        host.SyncPlatforms(ref world, null);
        Assert.Equal(0, host.Characters.Platforms.Length);
    }

    [Fact]
    public void OnlyMotionRefreshesBoundsAndWarmTicksAllocateNothing()
    {
        fixed (PyDrivenFrame* current = &frame)
        {
            int stamp = world.BroadphaseStamp;
            frame.Begin(false);
            frame.Apply(ref world, deck, Pose.Identity);
            host.SyncPlatforms(ref world, current);
            Assert.Equal(stamp, world.BroadphaseStamp);
            frame.Begin(false);
            frame.Apply(ref world, deck, new Pose(Q.Identity, V3.Right));
            host.SyncPlatforms(ref world, current);
            Assert.NotEqual(stamp, world.BroadphaseStamp);
            Assert.Equal(1f, world.Bounds[deck].Center.x, 0.0001f);
        }
        for (int i = 1; i <= 30; i++) Ride(new Pose(Q.Identity, new V3(1f + i * 0.1f, 0f, 0f)));
        long initial = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 1; i <= 120; i++) Ride(new Pose(Q.Identity, new V3(4f + i * 0.1f, 0f, 0f)));
        Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - initial);
        Assert.Equal(17f, world.BodyRef(actor).Pose.pos.x, 0.002f);
    }
}
