using Py.Character;
using Unity.Mathematics;
using UnityEngine;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class PlatformerHostTests : IDisposable
{
    World world = World.Create(32);
    PyCharacterHost host = PyCharacterHost.Create();
    readonly PyCharacterAsset character = ScriptableObject.CreateInstance<PyCharacterAsset>();
    readonly PyPlatformerAsset asset = ScriptableObject.CreateInstance<PyPlatformerAsset>();

    public void Dispose()
    {
        host.Dispose();
        world.Dispose();
    }

    int Box(V3 center, V3 half)
    {
        int shape = world.Shapes.AddBox(default, half, Q.Identity);
        int id = world.AddStatic(shape, new Pose(Q.Identity, center), Filter.Default);
        world.UpdateBroadphase();
        return id;
    }

    int Spawn(V3 point) => host.Add(ref world, character.ToDefinition(), new Pose(Q.Identity, point));

    PyPlatformerDefinition Profile => asset.ToDefinition(character.ToDefinition(), character.ToControl());

    PlatformerState State(int body) => host.Platformer->StateOf(host.Characters.CharacterOf(body)).Value;

    void Tick(int actor, PyPlatformerInput input = default, PyPlatformerZone? zone = null, int rope = -1)
    {
        host.Platformer->Begin(host.Count);
        host.Platformer->Set(ref world, ref host.Characters, actor, Profile, input);
        if (zone.HasValue) host.Platformer->Environment.Add(zone.Value);
        if (rope >= 0) host.Platformer->Environment.Add(-V3.Up * 0.5f, rope);
        host.Platformer->Prepare(ref world, ref host.Characters);
        host.BeginInputs();
        var control = character.ToControl();
        for (int i = 0; i < host.Count; i++) host.SetInput(host.Characters.Bodies[i], default, control);
        host.Tick(ref world, world.FixedDelta);
        world.Step();
    }

    [Fact]
    public void ProfileRespectsTheCharacterDimensionsAndClimbingSurface()
    {
        Assert.True(host.Platformer == null);
        character.Radius = 0.8f;
        character.Height = 3f;
        character.JumpSpeed = 17f;
        character.GroundMaxSpeed = 5f;
        asset.CrouchHeight = 0.2f;
        asset.Abilities = PlatformerAbilities.Climb;
        var profile = Profile;
        Assert.Equal(1.6f, profile.CrouchHeight);
        Assert.Equal(1.5f, profile.Settings.CenterHeight);
        Assert.Equal(0.8f, profile.Settings.Radius);
        Assert.Equal(17f, profile.Settings.JumpSpeed);
        Assert.Equal(5f, profile.Settings.GroundMaxSpeed);
        Assert.Equal(PlatformerAbilities.Climb, profile.Settings.Abilities);
        var wall = ScriptableObject.CreateInstance<PyBodyAsset>();
        Assert.Equal(0, wall.ToDefinition(default, Quaternion.identity, Vector3.one).Material.CustomTags);
        wall.Climbable = true;
        wall.Shape = PyShapeKind.Cylinder;
        wall.Response = CollisionResponse.CollideRaiseEvents;
        wall.FrictionCombine = CombinePolicy.Minimum;
        wall.GroupIndex = 4;
        wall.ReportTriggers = true;
        var definition = wall.ToDefinition(default, Quaternion.identity, Vector3.one);
        Assert.True(BodyMath.HasPhysicsTag(definition.Material.CustomTags, profile.Settings.ClimbTag));
        Assert.Equal(CollisionResponse.CollideRaiseEvents, definition.Material.Response);
        Assert.Equal(CombinePolicy.Minimum, definition.Material.FrictionCombine);
        Assert.Equal(4, definition.Filter.GroupIndex);
        Assert.Equal(1, definition.ReportTriggers);
        Assert.Equal(PyShapeKind.Cylinder, definition.Shape);
    }

    [Fact]
    public void CapsuleWinsOverProfileRefreshUntilClearSucceeds()
    {
        Box(-V3.Up * 0.5f, new V3(30f, 0.5f, 30f));
        character.Radius = 0.4f;
        int body = Spawn(V3.Up * 0.01f);
        int stand = world.Bodies[body].Shape;
        host.EnableProfiles();
        Tick(body);
        int low = world.Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 0.6f, 0.4f);
        Assert.True(host.TrySetCapsule(ref world, body, low));
        host.DisableProfiles(ref world);
        Assert.Equal(low, world.Bodies[body].Shape);
        host.EnableProfiles();
        Tick(body);
        Tick(body);
        Assert.Equal(low, world.Bodies[body].Shape);
        int roof = Box(V3.Up * 1.6f, new V3(1f, 0.1f, 1f));
        Assert.False(host.TrySetCapsule(ref world, body, -1));
        Tick(body);
        Assert.Equal(low, world.Bodies[body].Shape);
        world.Remove(roof);
        world.UpdateBroadphase();
        Assert.True(host.TrySetCapsule(ref world, body, -1));
        Tick(body);
        Assert.Equal(stand, world.Bodies[body].Shape);
    }

    [Fact]
    public void CrouchWaitsForClearanceAndReusesItsShapeAcrossReactivation()
    {
        Box(-V3.Up * 0.5f, new V3(30f, 0.5f, 30f));
        int body = Spawn(V3.Up * 0.01f);
        int standing = world.Bodies[body].Shape;
        host.EnableProfiles();
        for (int i = 0; i < 12; i++) Tick(body);
        var crouch = new PyPlatformerInput { Held = PlatformerButtons.Crouch };
        Tick(body, crouch);
        int shortShape = world.Bodies[body].Shape;
        Assert.NotEqual(standing, shortShape);
        Assert.Equal(PlatformerMode.Crouch, State(body).Mode);
        int ceiling = Box(V3.Up * 1.6f, new V3(3f, 0.1f, 3f));
        for (int i = 0; i < 8; i++) Tick(body);
        Assert.Equal(shortShape, world.Bodies[body].Shape);
        world.Remove(ceiling);
        world.UpdateBroadphase();
        Tick(body);
        Assert.Equal(standing, world.Bodies[body].Shape);
        int count = world.Shapes.Shapes.Length;
        for (int i = 0; i < 10; i++)
        {
            Tick(body, crouch);
            Assert.Equal(shortShape, world.Bodies[body].Shape);
            host.DisableProfiles(ref world);
            Assert.True(host.Platformer == null);
            Assert.Equal(standing, world.Bodies[body].Shape);
            host.EnableProfiles();
        }
        Assert.Equal(count, world.Shapes.Shapes.Length);
    }

    [Fact]
    public void HeldInputTriggersOnceAndAPressCanRepeatOnTheNextTick()
    {
        int basic = Spawn(V3.Right * 4f + V3.Up * 3f);
        int actor = Spawn(V3.Up * 3f);
        host.EnableProfiles();
        var held = new PyPlatformerInput { Held = PlatformerButtons.Fly };
        Tick(actor, held);
        Assert.Equal(PlatformerMode.Fly, State(actor).Mode);
        Tick(actor, held);
        Assert.Equal(PlatformerMode.Fly, State(actor).Mode);
        Assert.True(host.StateOf(basic).Velocity.y < 0f);
        host.Remove(ref world, basic);
        Assert.Equal(0, host.Characters.CharacterOf(actor));
        Assert.Equal(PlatformerMode.Fly, State(actor).Mode);
        var press = new PyPlatformerInput { Pressed = PlatformerButtons.Fly };
        Tick(actor, press);
        Assert.Equal(PlatformerMode.Air, State(actor).Mode);
        Tick(actor, press);
        Assert.Equal(PlatformerMode.Fly, State(actor).Mode);
        host.Platformer->Begin(host.Count);
        host.Platformer->Prepare(ref world, ref host.Characters);
        Assert.True(host.Characters.Props[0].EvaluateGrounding);
        Tick(actor);
        Assert.Equal(PlatformerMode.Air, State(actor).Mode);
    }

    [Fact]
    public void WaterGravityAndPadsUseTheAuthoredBounds()
    {
        int actor = Spawn(V3.Up * 3f);
        host.EnableProfiles();
        var zone = new PyPlatformerZoneAuthoring { Size = new Vector3(5f, 5f, 5f) };
        var water = zone.ToZone(new Vector3(0f, 4f, 0f), new Vector3(1f, -1f, 1f));
        Tick(actor, zone: water);
        Assert.Equal(PlatformerMode.Swim, State(actor).Mode);
        Tick(actor);
        Assert.Equal(PlatformerMode.Air, State(actor).Mode);
        zone.Kind = PyPlatformerZoneKind.PointGravity;
        zone.Strength = 17f;
        Tick(actor, zone: zone.ToZone(new Vector3(3f, 4f, 0f), Vector3.one));
        Assert.True(State(actor).Gravity.x > 16f);
        zone.Kind = PyPlatformerZoneKind.DirectionalGravity;
        zone.Gravity = new Vector3(0f, -12f, 0f);
        Tick(actor, zone: zone.ToZone(new Vector3(0f, 4f, 0f), Vector3.one));
        Assert.Equal(-V3.Up * 12f, State(actor).Gravity);
        zone.Kind = PyPlatformerZoneKind.JumpPad;
        zone.LaunchVelocity = new Vector3(0f, 22f, 0f);
        Tick(actor, zone: zone.ToZone(new Vector3(0f, 4f, 0f), Vector3.one));
        Assert.True(host.StateOf(actor).Velocity.y > 21f);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MovingAnchorFollowsAndReleasesBeforeBodyReuse(bool batch)
    {
        int actor = Spawn(new V3(-3f, 4f, 0f));
        int shape = world.Shapes.AddSphere(default, 0.3f);
        int carrier = world.AddKinematic(shape, new Pose(Q.Identity, V3.Up * 10f), Filter.Default);
        world.MotionRef(carrier).Linear = V3.Right * 2f;
        host.EnableProfiles();
        Tick(actor, new PyPlatformerInput { Pressed = PlatformerButtons.Interact }, rope: carrier);
        Assert.Equal(PlatformerMode.Rope, State(actor).Mode);
        Assert.Equal(carrier, State(actor).AnchorBody);
        for (int i = 0; i < 5; i++) Tick(actor, rope: carrier);
        Assert.True(State(actor).Anchor.x > 0.1f);
        if (batch)
        {
            Span<byte> mask = stackalloc byte[] { 0, 1 };
            host.ReleaseBodyReferences(mask);
        }
        else host.ReleaseBodyReferences(carrier);
        Assert.Equal(0, host.Platformer->Environment.Attached.Length);
        world.Remove(carrier);
        Assert.Equal(carrier, world.AddKinematic(shape, new Pose(Q.Identity, V3.Right * 200f), Filter.Default));
        Tick(actor);
        Assert.False(State(actor).Anchored);
        Assert.True(world.Bodies[actor].Pose.pos.x < 1f);
    }

    [Fact]
    public void WarmProfileAndZoneTicksAllocateNothing()
    {
        Box(-V3.Up * 0.5f, new V3(30f, 0.5f, 30f));
        int body = Spawn(V3.Up * 0.01f);
        host.EnableProfiles();
        var zone = new PyPlatformerZoneAuthoring { Kind = PyPlatformerZoneKind.DirectionalGravity }.ToZone(default, Vector3.one);
        for (int pass = 0; pass < 2; pass++)
        {
            long start = GC.GetAllocatedBytesForCurrentThread();
            for (int tick = 0; tick < 128; tick++)
                Tick(body, new PyPlatformerInput { Held = tick % 2 == 0 ? PlatformerButtons.Crouch : default }, zone);
            long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
            if (pass > 0) Assert.Equal(0, bytes);
        }
    }

    [Fact]
    public void MixedCrowdPreservesSharedContactOrderAcrossWorkerRanges()
    {
        const int actors = 132;
        character.PushesDynamicBodies = true;
        var definition = character.ToDefinition();
        var control = character.ToControl();
        var profile = Profile;

        ulong[] Run(int workers)
        {
            var w = World.Create(256);
            var crowd = PyCharacterHost.Create();
            CharacterContext* contexts = stackalloc CharacterContext[workers];
            for (int j = 0; j < workers; j++) contexts[j] = CharacterContext.Create(32, j);
            try
            {
                var trace = new ulong[40];
                int floor = w.Shapes.AddBox(default, new V3(10f, 0.5f, 300f), Q.Identity);
                w.AddStatic(floor, new Pose(Q.Identity, -V3.Up * 0.5f), Filter.Default);
                for (int i = 0; i < actors; i++)
                {
                    var point = new V3(i % 2 == 0 ? -0.8f : 0.8f, 0.01f, i / 2 * 3f);
                    crowd.Add(ref w, definition, new Pose(Q.Identity, point));
                }
                w.UpdateBroadphase();
                crowd.EnableProfiles();
                bool touched = false;
                for (int tick = 0; tick < trace.Length; tick++)
                {
                    crowd.Platformer->Begin(actors);
                    crowd.BeginInputs();
                    for (int i = 0; i < actors; i++)
                    {
                        int id = crowd.Characters.Bodies[i];
                        var move = new float3(i % 2 == 0 ? 1f : -1f, 0f, 0f);
                        crowd.SetInput(id, new PyCharacterInput { Move = move }, control);
                        if (i % 2 == 0)
                            crowd.Platformer->Set(ref w, ref crowd.Characters, id, profile,
                                new PyPlatformerInput { Pressed = tick == 15 ? PlatformerButtons.Dash : default });
                    }
                    crowd.Platformer->Prepare(ref w, ref crowd.Characters);
                    crowd.Characters.BeginTick(w);
                    for (int j = workers - 1; j >= 0; j--)
                    {
                        crowd.Advance(ref w, ref contexts[j], j * actors / workers, (j + 1) * actors / workers, w.FixedDelta);
                        touched |= contexts[j].Deferred.Length > 0;
                    }
                    crowd.Finish(ref w, contexts, workers);
                    w.Step();
                    ulong digest = w.Digest();
                    for (int i = 0; i < actors; i++)
                    {
                        ref var v = ref crowd.Characters.States[i].RelativeVelocity;
                        digest = PyHash.Mix(digest ^ (ulong)crowd.Platformer->StateOf(i).Value.Mode);
                        digest = PyHash.Mix(digest ^ BitConverter.SingleToUInt32Bits(v.x));
                    }
                    trace[tick] = digest;
                }
                Assert.True(touched);
                return trace;
            }
            finally
            {
                for (int j = 0; j < workers; j++) contexts[j].Dispose();
                crowd.Dispose();
                w.Dispose();
            }
        }
        Assert.Equal(Run(1), Run(4));
    }

    [Fact]
    public void ZonePriorityAndAnchorTiesIgnoreInsertionOrder()
    {
        var env = default(PyPlatformerEnvironment);
        try
        {
            var zone = new PyPlatformerZoneAuthoring { Kind = PyPlatformerZoneKind.DirectionalGravity };
            var low = zone.ToZone(default, Vector3.one);
            var high = low;
            high.Priority = 2;
            high.Vector = V3.Right;
            for (int i = 0; i < 2; i++)
            {
                env.Clear();
                env.Add(i == 0 ? high : low);
                env.Add(i == 0 ? low : high);
                env.Add(i == 0 ? V3.Right : -V3.Right, -1);
                env.Add(i == 0 ? -V3.Right : V3.Right, -1);
                env.Add(default, i == 0 ? 4 : 6);
                env.Add(default, i == 0 ? 6 : 4);
                env.Prepare();
                Assert.Equal(V3.Right, Platformer.GravityAt(env.View, default, Filter.Default, -V3.Up));
                Assert.Equal(-V3.Right, env.View.Anchors[0]);
                Assert.Equal(4, env.View.BodyAnchors[0].Body);
                Assert.True(env.HasAnchor(new PlatformerState { Anchor = -V3.Right }));
                Assert.True(env.HasAnchor(new PlatformerState { Anchor = V3.Right }));
                Assert.False(env.HasAnchor(new PlatformerState { Anchor = V3.Up }));
                Assert.True(env.HasAnchor(new PlatformerState { Flags = PlatformerFlags.Anchored, AnchorBody = 6 }));
                Assert.False(env.HasAnchor(new PlatformerState { Flags = PlatformerFlags.Anchored, AnchorBody = 5 }));
            }
        }
        finally
        {
            env.Dispose();
        }
    }
}
