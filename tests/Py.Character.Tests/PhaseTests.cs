using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class PhaseTests
{
    static readonly V3 Floor = new V3(0f, -0.5f, 0f);
    static readonly V3 Big = new V3(100f, 1f, 100f);

    [Fact]
    public void InitializeResetsPerUpdateStateAndKeepsTheRest()
    {
        using var r = new Rig();
        int c = r.Character(default, Q.Identity);
        ref var b = ref r.S(c);
        b.IsGrounded = true;
        b.Parent = 7;
        b.GroundHit = new BasicHit { Body = 3, Normal = V3.Up };
        b.RotationFromParent = Rig.Euler(10f, 0f, 0f);
        b.RelativeVelocity = new V3(1f, 2f, 3f);
        b.ParentVelocity = new V3(4f, 5f, 6f);
        b.ParentLocalAnchorPoint = new V3(1f, 1f, 1f);
        r.Context.Hits.Add(default);
        r.Context.ProjectionHits.Add(default);
        r.Context.Deferred.Add(default);
        r.System.StatefulCounts.Ptr[c] = 2;

        r.Init(c);

        Assert.True(b.WasGroundedBeforeCharacterUpdate);
        Assert.False(b.IsGrounded);
        Assert.Equal(7, b.PreviousParent);
        Assert.Equal(7, b.Parent);
        Assert.False(b.GroundHit.IsValid);
        Near.Eq(b.RotationFromParent, Q.Identity);
        Near.Eq(b.RelativeVelocity, new V3(1f, 2f, 3f));
        Near.Eq(b.ParentVelocity, new V3(4f, 5f, 6f));
        Near.Eq(b.ParentLocalAnchorPoint, new V3(1f, 1f, 1f));
        Near.Eq(b.GroundingUp, V3.Up);
        Assert.Equal(Rig.Dt, b.LastDt);
        Assert.Equal(0, r.Context.Hits.Length);
        Assert.Equal(0, r.Context.ProjectionHits.Length);
        Assert.Equal(0, r.Context.DeferredCount);
        Assert.Equal(2, r.System.StatefulCount(c));
    }

    [Fact]
    public void ParentMovementCarriesCharacterWithPlatform()
    {
        using var r = new Rig();
        int platform = r.Box(Floor, Q.Identity, Big, Motion3.Kinematic, tracked: true);
        int c = r.Character(new V3(50f, 0f, 50f), Q.Identity);
        var initPlatform = r.BodyOf(platform).Pose;
        var initChar = r.S(c).Pose;
        var local = initPlatform.Inverse() * initChar;
        r.Mot(platform).Linear = V3.Right * 5f;
        r.Mot(platform).Angular = new V3(10f, 5f, 7f) * M.DegToRad;
        r.S(c).Parent = platform;

        r.PhysicsStep();
        r.BeginFrame();
        r.Init(c);
        var s = r.Step(c);
        CharacterUpdate.ParentMovement(ref r.Rules, ref r.Env, ref s, false);
        CharacterUpdate.ApplyRotationFromParent(ref s);

        ref var b = ref r.S(c);
        var expected = r.BodyOf(platform).Pose * local;
        Near.Eq(b.Pose.pos, expected.pos);
        Near.Eq(b.Pose.rot, expected.rot, 1e-5f);
        Assert.Equal(platform, b.Parent);
        Assert.Equal(platform, b.PreviousParent);
        Near.Eq(b.ParentVelocity, (b.Pose.pos - initChar.pos) / Rig.Dt);
        Near.Eq(b.RotationFromParent, M.Normalize(M.Conjugate(initChar.rot) * b.Pose.rot), 1e-5f);
    }

    [Fact]
    public void GroundingOnFlatGround()
    {
        using var r = new Rig();
        int floor = r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        ref var b = ref r.S(c);
        Assert.Equal(floor, b.GroundHit.Body);
        Near.Eq(b.GroundHit.Normal, V3.Up);
        Assert.True(b.IsGrounded);
        Assert.Equal(1, r.Context.Hits.Length);
        Assert.Equal(1, r.Context.ProjectionHits.Length);
    }

    [Fact]
    public void GroundingWithNoGround()
    {
        using var r = new Rig();
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        ref var b = ref r.S(c);
        Assert.False(b.GroundHit.IsValid);
        Assert.False(b.IsGrounded);
        Assert.Equal(0, r.Context.Hits.Length);
        Assert.Equal(0, r.Context.ProjectionHits.Length);
    }

    [Fact]
    public void GroundingOnSmallSlope()
    {
        using var r = new Rig();
        var rot = Rig.Euler(30f, 0f, 0f);
        int floor = r.Box(Floor, rot, Big, Motion3.Static);
        int c = r.Character(new V3(0f, 50f, 0f), Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        ref var b = ref r.S(c);
        Assert.Equal(floor, b.GroundHit.Body);
        Near.Eq(b.GroundHit.Normal, rot * V3.Up);
        Assert.True(b.IsGrounded);
        Assert.Equal(1, r.Context.Hits.Length);
        Assert.Equal(1, r.Context.ProjectionHits.Length);
    }

    [Fact]
    public void SteepSlopeIsDetectedButNotGrounded()
    {
        using var r = new Rig();
        var rot = Rig.Euler(70f, 0f, 0f);
        int floor = r.Box(Floor, rot, Big, Motion3.Static);
        int c = r.Character(new V3(0f, 50f, 0f), Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        ref var b = ref r.S(c);
        Assert.Equal(floor, b.GroundHit.Body);
        Near.Eq(b.GroundHit.Normal, rot * V3.Up);
        Assert.False(b.IsGrounded);
        Assert.Equal(0, r.Context.Hits.Length);
        Assert.Equal(0, r.Context.ProjectionHits.Length);
    }

    [Fact]
    public void GroundingOnSlopePeak()
    {
        using var r = new Rig();
        r.Box(default, Rig.Euler(45f, 0f, 0f), new V3(5f, 10f, 10f), Motion3.Static);
        int c = r.Character(new V3(0f, 10f, 0f), Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        ref var b = ref r.S(c);
        Assert.True(b.IsGrounded);
        Near.Eq(b.GroundHit.Normal, V3.Up);
    }

    static StepParams Prevent(bool hasMax, float maxDeg)
    {
        var p = StepParams.Default;
        p.PreventGroundingWhenMovingTowardsNoGrounding = true;
        p.HasMaxDownwardSlopeChangeAngle = hasMax;
        p.MaxDownwardSlopeChangeAngle = maxDeg;
        return p;
    }

    static void GroundThenPrevent(Rig r, int c, V3 velocity, StepParams p)
    {
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        r.S(c).RelativeVelocity = velocity;
        var s = r.Step(c);
        CharacterUpdate.PreventGroundingFromFutureSlopeChange(ref r.Rules, ref r.Env, ref s, p);
    }

    [Fact]
    public void FutureSlopeOnFlatGroundKeepsGrounding()
    {
        using var r = new Rig();
        r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        GroundThenPrevent(r, c, V3.Forward * 10f, Prevent(true, 45f));
        Assert.True(r.S(c).IsGrounded);
    }

    [Fact]
    public void FutureSlopeAtCliffUngrounds()
    {
        using var r = new Rig();
        r.Box(Floor, Q.Identity, new V3(10f, 1f, 10f), Motion3.Static);
        int c = r.Character(new V3(0f, 0f, 4.95f), Q.Identity);
        GroundThenPrevent(r, c, V3.Forward * 10f, Prevent(false, 90f));
        Assert.False(r.S(c).IsGrounded);
    }

    [Fact]
    public void FutureSlopeOverTrianglePeakDependsOnMaxAngle()
    {
        using var r = new Rig();
        r.Box(default, Rig.Euler(45f, 0f, 0f), new V3(5f, 10f, 10f), Motion3.Static);
        var start = new V3(0f, 10f, -0.05f);
        int c = r.Character(start, Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        var placed = r.S(c).Pose;
        GroundThenPrevent(r, c, V3.Forward * 10f, Prevent(true, 100f));
        Assert.True(r.S(c).IsGrounded);

        r.S(c).Pose = placed;
        r.S(c).IsGrounded = false;
        GroundThenPrevent(r, c, V3.Forward * 10f, Prevent(true, 45f));
        Assert.False(r.S(c).IsGrounded);
    }

    [Fact]
    public void SlopeQueryReportsAngleWhenMovementIgnoresTheLimit()
    {
        using var r = new Rig();
        r.Box(default, Rig.Euler(45f, 0f, 0f), new V3(5f, 10f, 10f), Motion3.Static);
        int c = r.Character(new V3(0f, 10f, -0.05f), Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        var p = Prevent(false, 45f);
        GroundThenPrevent(r, c, V3.Forward * 10f, p);
        Assert.True(r.S(c).IsGrounded);
        var s = r.Step(c);
        CharacterUpdate.DetectFutureSlopeChange(ref r.Rules, ref r.Env, ref s, p, 0.05f, 0.05f, 0.25f, out _, out bool found, out float angle);
        Assert.True(found);
        Assert.True(angle < -45f * M.DegToRad);
    }

    [Fact]
    public void GroundPushingPushesDynamicGround()
    {
        using var r = new Rig();
        int floor = r.Box(Floor, Q.Identity, new V3(10f, 1f, 10f), Motion3.Dynamic);
        int c = r.Character(new V3(5f, 0f, 5f), Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        Assert.True(r.S(c).IsGrounded);
        var s = r.Step(c);
        CharacterUpdate.GroundPushing(ref r.Rules, ref r.Env, ref s, r.Rules.GravityVector, 20f);
        Near.Eq(r.Mot(floor).Linear, default, 1e-9f);
        Near.Eq(r.Mot(floor).Angular, default, 1e-9f);
        Assert.Equal(1, r.Context.DeferredCount);
        r.ApplyDeferred();
        Assert.True(M.LengthSq(r.Mot(floor).Linear) > 0f);
        Assert.True(M.LengthSq(r.Mot(floor).Angular) > 0f);
        Assert.True(r.Mot(floor).Linear.y < 0f);
    }

    [Fact]
    public void GroundPushingWakesSleepingDynamicGround()
    {
        using var r = new Rig();
        int floor = r.Box(Floor, Q.Identity, new V3(10f, 1f, 10f), Motion3.Dynamic);
        int c = r.Character(new V3(5f, 0f, 5f), Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var s = r.Step(c);
        CharacterUpdate.GroundPushing(ref r.Rules, ref r.Env, ref s, r.Rules.GravityVector, 20f);
        r.BodyOf(floor).Flags |= BodyFlags.Sleeping;
        Assert.True(r.World.IsSleeping(floor));
        r.ApplyDeferred();
        Assert.False(r.World.IsSleeping(floor));
        Assert.True(r.Mot(floor).Linear.y < 0f);
    }

    [Fact]
    public void GroundPushingLeavesKinematicGroundAlone()
    {
        using var r = new Rig();
        int floor = r.Box(Floor, Q.Identity, new V3(10f, 1f, 10f), Motion3.Kinematic);
        int c = r.Character(new V3(5f, 0f, 5f), Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var s = r.Step(c);
        CharacterUpdate.GroundPushing(ref r.Rules, ref r.Env, ref s, r.Rules.GravityVector, 20f);
        r.ApplyDeferred();
        Near.Eq(r.Mot(floor).Linear, default, 1e-9f);
        Near.Eq(r.Mot(floor).Angular, default, 1e-9f);
    }

    [Fact]
    public void MovementOnFlatGround()
    {
        using var r = new Rig();
        r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var v = V3.Forward * 10f;
        r.S(c).RelativeVelocity = v;
        var before = r.S(c).Pose.pos;
        r.Move(c);
        Near.Eq(r.S(c).RelativeVelocity, v);
        Assert.True(M.Length(r.S(c).Pose.pos - before) > 0.9f * Rig.Dt * 10f);
        Assert.Equal(1, r.Context.Hits.Length);
    }

    [Fact]
    public void MovementIntoWallStops()
    {
        using var r = new Rig();
        r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int wall = r.Box(new V3(0f, 0f, 5f), Rig.Euler(90f, 0f, 0f), Big, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        r.S(c).RelativeVelocity = V3.Forward * 10000f;
        var before = r.S(c).Pose.pos;
        r.Move(c);
        Assert.True(M.Length(r.S(c).RelativeVelocity) < 1e-5f * 10000f);
        Assert.True(M.Length(r.S(c).Pose.pos - before) > 1f);
        Assert.True(r.S(c).Pose.pos.z < 4.5f);
        Assert.Equal(2, r.Context.Hits.Length);
        Assert.Equal(wall, r.Context.Hits.Ptr[1].Hit.Body);
    }

    [Fact]
    public void MovementUpSlopeFollowsSlope()
    {
        using var r = new Rig();
        r.Box(Floor, Rig.Euler(-20f, 0f, 0f), Big, Motion3.Static);
        int c = r.Character(new V3(0f, 10f, 0f), Q.Identity);
        r.MoveToClosestInDirection(c, -V3.Up);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var v = V3.Forward * 10f;
        r.S(c).RelativeVelocity = v;
        var before = r.S(c).Pose.pos;
        r.Move(c);
        Assert.True(M.Length(r.S(c).Pose.pos - before) > 0.9f * Rig.Dt * M.Length(r.S(c).RelativeVelocity));
        Assert.True(r.S(c).RelativeVelocity.y > 0.1f);
        Assert.Equal(1, r.Context.Hits.Length);
    }

    static Rig StepRig()
    {
        var r = new Rig();
        var p = StepParams.Default;
        p.StepHandling = true;
        p.MaxStepHeight = 0.6f;
        p.CharacterWidthForStepGroundingCheck = 1f;
        r.Rules.StepAndSlope = p;
        return r;
    }

    [Fact]
    public void StepUpClimbsStep()
    {
        using var r = StepRig();
        r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int step = r.Box(new V3(0f, 0f, 1.01f), Q.Identity, V3.One, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var v = V3.Forward * 10f;
        r.S(c).RelativeVelocity = v;
        var before = r.S(c).Pose.pos;
        r.Move(c);
        Near.Eq(r.S(c).RelativeVelocity, v);
        Assert.True(M.Length(r.S(c).Pose.pos - before) > 0.18f);
        Assert.True(r.S(c).Pose.pos.y > 0.4f);
        Assert.Equal(2, r.Context.Hits.Length);
        Assert.Equal(step, r.Context.Hits.Ptr[1].Hit.Body);
    }

    [Theory]
    [InlineData(0.2f, 0f, false)]
    [InlineData(0.375f, 0f, false)]
    [InlineData(0.38f, 0f, true)]
    [InlineData(0.5f, 0f, true)]
    [InlineData(0.2f, 90f, false)]
    [InlineData(0.5f, 90f, true)]
    public void StepHeightUsesGroundContactsAtRoundedCapsuleEdges(float limit, float roll, bool canStep)
    {
        using var r = StepRig();
        r.Rules.StepAndSlope.MaxStepHeight = limit;
        const float rise = 0.375f;
        var origin = new V3(3f, 7f, 0f);
        var rotation = Rig.Euler(0f, 0f, roll);
        int floor = r.Box(origin + rotation * Floor, rotation, Big, Motion3.Static);
        int step = r.Box(origin + rotation * new V3(0f, rise * 0.5f, 1f), rotation, new V3(4f, rise, 1f), Motion3.Static);
        int c = r.Character(origin, rotation);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        r.S(c).RelativeVelocity = V3.Forward * 4f;
        r.Move(c);
        Assert.True(r.S(c).IsGrounded);
        Assert.Equal(canStep ? step : floor, r.S(c).GroundHit.Body);
        Assert.Equal(canStep, M.Dot(r.S(c).Pose.pos - origin, rotation * V3.Up) > 0.1f);
    }

    [Theory]
    [InlineData(-2.5f, false)]
    [InlineData(2.5f, true)]
    public void StepProbeUsesCurrentPlatformHeight(float liftSpeed, bool canStep)
    {
        using var r = StepRig();
        r.Rules.StepAndSlope.MaxStepHeight = 0.4f;
        int deck = r.Box(Floor, Q.Identity, Big, Motion3.Kinematic, tracked: true);
        int step = r.Box(new V3(0f, 0.2f, 1f), Q.Identity, new V3(4f, 0.4f, 1f), Motion3.Static);
        int c = r.Character(default, Q.Identity);
        FullFrame(r, c);
        Assert.Equal(deck, r.S(c).Parent);
        r.Mot(deck).Linear = V3.Up * liftSpeed;
        r.S(c).RelativeVelocity = V3.Forward * 4f;
        FullFrame(r, c);
        Assert.Equal(canStep ? step : deck, r.S(c).GroundHit.Body);
        Assert.Equal(canStep ? CharacterConstants.None : deck, r.S(c).Parent);
    }

    [Theory]
    [InlineData(-55f)]
    [InlineData(55f)]
    public void StepLimitDoesNotClipTravelAlongWalkableSlopes(float pitch)
    {
        using var r = StepRig();
        r.Rules.StepAndSlope.MaxStepHeight = 0.05f;
        var rotation = Rig.Euler(pitch, 0f, 0f);
        var normal = rotation * V3.Up;
        r.Box(-normal * 0.5f, rotation, Big, Motion3.Static);
        int c = r.Character(normal * 0.505f - V3.Up * 0.5f, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        Assert.True(r.S(c).IsGrounded);
        var before = r.S(c).Pose.pos;
        r.S(c).RelativeVelocity = rotation * V3.Forward * 10f;
        r.Move(c);
        Near.Eq(r.S(c).Pose.pos - before, rotation * V3.Forward * (10f * Rig.Dt), 0.001f);
    }

    [Fact]
    public void StepDownSnapsToLowerGround()
    {
        using var r = StepRig();
        int floor = r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int step = r.Box(default, Q.Identity, V3.One, Motion3.Static);
        var props = CharacterProperties.Default;
        props.GroundSnappingDistance = 0.6f;
        int c = r.Character(new V3(0f, 0.5f, 0.5f), Q.Identity, props);

        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        Assert.True(r.S(c).Pose.pos.y > 0.4f);
        Assert.True(r.S(c).IsGrounded);
        Assert.Equal(step, r.S(c).GroundHit.Body);
        var v = V3.Forward * (0.6f / Rig.Dt);
        r.S(c).RelativeVelocity = v;
        r.Move(c);
        r.Sync();

        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        Near.Eq(r.S(c).RelativeVelocity, v);
        Assert.True(r.S(c).Pose.pos.y < 0.02f);
        Assert.True(r.S(c).IsGrounded);
        Assert.Equal(floor, r.S(c).GroundHit.Body);
        Assert.Equal(1, r.Context.Hits.Length);
    }

    [Fact]
    public void MovementPushesDynamicBody()
    {
        using var r = new Rig();
        r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = r.Character(new V3(-0.25f, 0.01f, -100f), Q.Identity);
        int box = r.Box(new V3(0f, 1f, 0f), Rig.Euler(0f, 45f, 0f), new V3(2f, 2f, 2f), Motion3.Dynamic);
        r.MoveToClosestInDirection(c, V3.Forward);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        r.S(c).RelativeVelocity = V3.Forward * 10f;
        r.Move(c);
        r.ApplyDeferred();
        Assert.True(r.S(c).RelativeVelocity.x < -0.1f);
        Assert.True(r.Mot(box).Linear.x > 0.1f);
        Assert.True(M.LengthSq(r.Mot(box).Angular) > 0f);
        Assert.Equal(2, r.Context.Hits.Length);
        Assert.Equal(box, r.Context.Hits.Ptr[1].Hit.Body);
    }

    [Theory]
    [InlineData(Motion3.Kinematic, false)]
    [InlineData(Motion3.Kinematic, true)]
    [InlineData(Motion3.Dynamic, false)]
    [InlineData(Motion3.Dynamic, true)]
    public void PlatformDetectionNeedsTrackedTransform(Motion3 motion, bool tracked)
    {
        using var r = new Rig();
        int platform = r.Box(Floor, Q.Identity, Big, motion, tracked);
        int c = r.Character(new V3(10f, 0f, 10f), Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        var s = r.Step(c);
        CharacterUpdate.MovingPlatformDetection(ref r.Env, ref s);
        ref var b = ref r.S(c);
        if (tracked)
        {
            Assert.Equal(platform, b.Parent);
            Near.Eq(b.ParentLocalAnchorPoint, new V3(10f, 0.5f, 10f), 0.02f);
        }
        else
        {
            Assert.Equal(CharacterConstants.None, b.Parent);
            Near.Eq(b.ParentLocalAnchorPoint, default);
        }
    }

    void FullFrame(Rig r, int c)
    {
        r.PhysicsStep();
        r.BeginFrame();
        r.Full(c);
        r.ApplyDeferred();
        r.Sync();
    }

    [Fact]
    public void ParentMomentumLinear()
    {
        using var r = new Rig();
        int platform = r.Box(Floor, Q.Identity, Big, Motion3.Kinematic, tracked: true);
        int c = r.Character(new V3(0f, 0.01f, 0f), Q.Identity);
        r.S(c).RelativeVelocity = V3.Forward * 15f;
        r.Mot(platform).Linear = V3.Forward * 10f;
        r.Rules.GravityVector = default;

        FullFrame(r, c);
        ref var b = ref r.S(c);
        Assert.Equal(platform, b.Parent);
        Assert.Equal(CharacterConstants.None, b.PreviousParent);
        Near.Eq(b.RelativeVelocity, V3.Forward * 5f, 0.05f);
        Near.Eq(b.ParentVelocity, V3.Forward * 10f, 0.05f);

        FullFrame(r, c);
        Assert.Equal(platform, b.Parent);
        Assert.Equal(platform, b.PreviousParent);
        Near.Eq(b.RelativeVelocity, V3.Forward * 5f, 0.05f);
        Near.Eq(b.ParentVelocity, V3.Forward * 10f, 0.05f);

        r.System.RemovePlatform(platform);
        r.World.Remove(platform);
        r.Sync();
        FullFrame(r, c);
        Assert.Equal(CharacterConstants.None, b.Parent);
        Assert.Equal(platform, b.PreviousParent);
        Near.Eq(b.RelativeVelocity, V3.Forward * 15f, 0.05f);
        Near.Eq(b.ParentVelocity, default, 0.05f);

        FullFrame(r, c);
        Assert.Equal(CharacterConstants.None, b.Parent);
        Assert.Equal(CharacterConstants.None, b.PreviousParent);
    }

    [Fact]
    public void ParentMomentumAngular()
    {
        using var r = new Rig();
        int platform = r.Box(Floor, Q.Identity, Big, Motion3.Kinematic, tracked: true);
        int c = r.Character(new V3(10f, 0.01f, 10f), Q.Identity);
        var initial = V3.Forward * 15f;
        r.S(c).RelativeVelocity = initial;
        r.Mot(platform).Angular = V3.Up * (300f * M.DegToRad);
        r.Rules.GravityVector = default;

        FullFrame(r, c);
        ref var b = ref r.S(c);
        Assert.Equal(platform, b.Parent);
        Near.Eq(b.RelativeVelocity + b.ParentVelocity, initial, 0.1f);
        Assert.True(M.Length(b.ParentVelocity) > 10f);

        FullFrame(r, c);
        Assert.Equal(platform, b.PreviousParent);
        var relBefore = b.RelativeVelocity;

        r.System.RemovePlatform(platform);
        r.World.Remove(platform);
        r.Sync();
        FullFrame(r, c);
        Assert.Equal(CharacterConstants.None, b.Parent);
        Assert.True(M.Length(b.RelativeVelocity - relBefore) > 1f);
        Near.Eq(b.ParentVelocity, default);
    }

    [Fact]
    public void StatefulHitsEnterStayExit()
    {
        using var r = new Rig();
        int floor = r.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = r.Character(default, Q.Identity);
        FullFrame(r, c);
        Assert.Equal(1, r.System.StatefulCount(c));
        Assert.Equal(HitState.Enter, r.System.StatefulAt(c, 0).State);
        Assert.Equal(floor, r.System.StatefulAt(c, 0).Hit.Hit.Body);
        FullFrame(r, c);
        Assert.Equal(1, r.System.StatefulCount(c));
        Assert.Equal(HitState.Stay, r.System.StatefulAt(c, 0).State);
        r.World.Remove(floor);
        r.Sync();
        FullFrame(r, c);
        Assert.Equal(1, r.System.StatefulCount(c));
        Assert.Equal(HitState.Exit, r.System.StatefulAt(c, 0).State);
        FullFrame(r, c);
        Assert.Equal(0, r.System.StatefulCount(c));
    }
}
