using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class ControlTests
{
    static readonly V3 Floor = new V3(0f, -0.5f, 0f);
    static readonly V3 Big = new V3(200f, 1f, 200f);

    sealed class Scene : IDisposable
    {
        public Rig R = new Rig();
        public Buf<BasicInput> Inputs = new Buf<BasicInput>(8);
        public BasicRules Rules;

        public Scene() { Rules = BasicRules.Create(Inputs); }

        public int Add(V3 pos, Q rot)
        {
            int c = R.Character(pos, rot);
            Inputs.Add(default);
            Rules.Inputs = Inputs;
            return c;
        }

        public void Run(int ticks)
        {
            for (int i = 0; i < ticks; i++) R.Tick(ref Rules);
        }

        public void Dispose()
        {
            Inputs.Dispose();
            R.Dispose();
        }
    }

    [Fact]
    public void WalksToTargetSpeedOnFlatGround()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(60);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Near.Eq(b.RelativeVelocity, V3.Forward * 10f, 0.01f);
        Near.Eq(b.Pose.pos.y, CharacterConstants.CollisionOffset, 0.002f);
        Assert.True(b.Pose.pos.z > 8f);
    }

    [Fact]
    public void ExternalAccelerationPushesOnceAndClears()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Run(5);
        s.R.S(c).ExternalAcceleration = V3.Right * 100f;
        s.Run(1);
        ref var b = ref s.R.S(c);
        Assert.Equal(default(V3), b.ExternalAcceleration);
        Assert.True(b.RelativeVelocity.x > 1f);
        float x = b.Pose.pos.x;
        Assert.True(x > 0f);
        s.Run(60);
        Assert.True(s.R.S(c).IsGrounded);
        Near.Eq(s.R.S(c).RelativeVelocity, default, 0.01f);
        Assert.True(s.R.S(c).Pose.pos.x > x);
    }

    [Fact]
    public void JumpsAndLands()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Run(5);
        s.Inputs.Ptr[c].Jump = true;
        s.Run(1);
        s.Inputs.Ptr[c].Jump = false;
        ref var b = ref s.R.S(c);
        Assert.False(b.IsGrounded);
        float peak = 0f;
        int landed = -1;
        for (int i = 0; i < 100 && landed < 0; i++)
        {
            s.Run(1);
            peak = MathF.Max(peak, b.Pose.pos.y);
            if (b.IsGrounded) landed = i;
        }
        Assert.InRange(peak, 1.4f, 1.8f);
        Assert.InRange(landed, 25, 45);
        Near.Eq(b.Pose.pos.y, CharacterConstants.CollisionOffset, 0.002f);
    }

    [Fact]
    public void WallStopsWalking()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        s.R.Box(new V3(0f, 1f, 5f), Q.Identity, new V3(20f, 4f, 1f), Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(120);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Assert.InRange(b.Pose.pos.z, 3.9f, 4.0f);
        Assert.True(M.Length(b.RelativeVelocity) < 0.5f);
    }

    [Fact]
    public void SlidesAlongAngledWall()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        s.R.Box(new V3(0f, 1f, 5f), Rig.Euler(0f, 45f, 0f), new V3(40f, 4f, 1f), Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(120);
        ref var b = ref s.R.S(c);
        Assert.True(b.Pose.pos.x < -3f);
        Assert.True(M.Length(b.RelativeVelocity) > 3f);
    }

    [Fact]
    public void ClimbsStairsWithStepHandling()
    {
        using var s = new Scene();
        var p = StepParams.Default;
        p.StepHandling = true;
        p.MaxStepHeight = 0.5f;
        s.Rules.Base.StepAndSlope = p;
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        for (int i = 0; i < 6; i++)
            s.R.Box(new V3(0f, 0.15f + 0.15f * i, 3f + 0.6f * i), Q.Identity, new V3(4f, 0.3f + 0.3f * i, 0.6f), Motion3.Static);
        s.R.Box(new V3(0f, 0.9f, 11.3f), Q.Identity, new V3(4f, 1.8f, 10f), Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(60);
        ref var b = ref s.R.S(c);
        Assert.True(b.Pose.pos.z > 7f);
        Assert.True(b.IsGrounded);
        Near.Eq(b.Pose.pos.y, 1.8f + CharacterConstants.CollisionOffset, 0.002f);
    }

    [Fact]
    public void WithoutStepHandlingStepsBlock()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        s.R.Box(new V3(0f, 0.2f, 3f), Q.Identity, new V3(4f, 0.4f, 1f), Motion3.Static);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(60);
        Assert.True(s.R.S(c).Pose.pos.z < 2.5f);
        Assert.True(s.R.S(c).Pose.pos.y < 0.05f);
    }

    [Fact]
    public void SlidesDownSteepSlope()
    {
        using var s = new Scene();
        s.R.Box(Floor, Rig.Euler(70f, 0f, 0f), Big, Motion3.Static);
        int c = s.Add(new V3(0f, 50f, 0f), Q.Identity);
        s.R.MoveToClosestInDirection(c, -V3.Up);
        float y0 = s.R.S(c).Pose.pos.y;
        s.Run(30);
        Assert.False(s.R.S(c).IsGrounded);
        Assert.True(s.R.S(c).Pose.pos.y < y0 - 1f);
    }

    [Fact]
    public void StandsStillOnWalkableSlope()
    {
        using var s = new Scene();
        s.R.Box(Floor, Rig.Euler(30f, 0f, 0f), Big, Motion3.Static);
        int c = s.Add(new V3(0f, 50f, 0f), Q.Identity);
        s.R.MoveToClosestInDirection(c, -V3.Up);
        var p0 = s.R.S(c).Pose.pos;
        s.Run(60);
        Assert.True(s.R.S(c).IsGrounded);
        Assert.True(M.Length(s.R.S(c).Pose.pos - p0) < 0.02f);
    }

    [Fact]
    public void RidesMovingPlatform()
    {
        using var s = new Scene();
        int platform = s.R.Box(Floor, Q.Identity, new V3(20f, 1f, 20f), Motion3.Kinematic, tracked: true);
        int c = s.Add(new V3(0f, 0.01f, 0f), Q.Identity);
        s.R.Mot(platform).Linear = V3.Right * 5f;
        s.Run(50);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Assert.Equal(platform, b.Parent);
        float lag = s.R.BodyOf(platform).Pose.pos.x - b.Pose.pos.x;
        Assert.InRange(lag, 0.2f, 0.45f);
        s.Run(50);
        Near.Eq(s.R.BodyOf(platform).Pose.pos.x - b.Pose.pos.x, lag, 0.01f);
        Near.Eq(b.ParentVelocity, V3.Right * 5f, 0.01f);
        Near.Eq(b.RelativeVelocity, default, 0.01f);
    }

    [Fact]
    public void RidesRotatingPlatformAndTurnsWithIt()
    {
        using var s = new Scene();
        int platform = s.R.Box(Floor, Q.Identity, new V3(20f, 1f, 20f), Motion3.Kinematic, tracked: true);
        int c = s.Add(new V3(5f, 0.01f, 0f), Q.Identity);
        s.R.Mot(platform).Angular = V3.Up * (M.Pi * 0.5f);
        s.Run(50);
        ref var b = ref s.R.S(c);
        Assert.Equal(platform, b.Parent);
        var p0 = s.R.BodyOf(platform).Pose;
        var local = p0.Inverse() * b.Pose;
        s.Run(50);
        var p1 = s.R.BodyOf(platform).Pose;
        var expected = p1 * local;
        Assert.Equal(platform, b.Parent);
        Near.Eq(b.Pose.pos, expected.pos, 0.02f);
        Near.Eq(b.Pose.rot * V3.Forward, expected.rot * V3.Forward, 0.01f);
        Near.Eq(M.Length(new V3(b.Pose.pos.x, 0f, b.Pose.pos.z)), M.Length(new V3(expected.pos.x, 0f, expected.pos.z)), 0.02f);
    }

    [Fact]
    public void JumpingOffMovingPlatformKeepsMomentum()
    {
        using var s = new Scene();
        int platform = s.R.Box(Floor, Q.Identity, new V3(20f, 1f, 20f), Motion3.Kinematic, tracked: true);
        int c = s.Add(new V3(0f, 0.01f, 0f), Q.Identity);
        s.R.Mot(platform).Linear = V3.Right * 5f;
        s.Run(60);
        s.Inputs.Ptr[c].Jump = true;
        s.Run(1);
        s.Inputs.Ptr[c].Jump = false;
        s.Run(2);
        ref var b = ref s.R.S(c);
        Assert.Equal(CharacterConstants.None, b.Parent);
        Near.Eq(b.RelativeVelocity.x, 5f, 0.05f);
        Near.Eq(b.ParentVelocity, default, 1e-6f);
    }

    [Fact]
    public void CharactersDoNotPassThroughEachOther()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int a = s.Add(new V3(0f, 0f, -3f), Q.Identity);
        int b = s.Add(new V3(0f, 0f, 3f), Q.Identity);
        s.Inputs.Ptr[a].Move = V3.Forward;
        s.Inputs.Ptr[b].Move = -V3.Forward;
        s.Run(120);
        float gap = s.R.S(b).Pose.pos.z - s.R.S(a).Pose.pos.z;
        Assert.InRange(gap, 0.95f, 1.2f);
        Near.Eq(s.R.S(a).Pose.pos.z, -s.R.S(b).Pose.pos.z, 0.05f);
    }

    [Fact]
    public void PushesDynamicBoxAcrossFloor()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int box = s.R.Box(new V3(0f, 0.5f, 2f), Q.Identity, V3.One, Motion3.Dynamic, mass: 1f);
        int c = s.Add(default, Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(80);
        Assert.True(s.R.BodyOf(box).Pose.pos.z > 4f);
        Assert.True(s.R.S(c).Pose.pos.z < s.R.BodyOf(box).Pose.pos.z);
    }

    [Fact]
    public void HeavyBoxResistsLightCharacter()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int light = s.R.Box(new V3(-3f, 0.5f, 2f), Q.Identity, V3.One, Motion3.Dynamic, mass: 1f);
        int heavy = s.R.Box(new V3(3f, 0.5f, 2f), Q.Identity, V3.One, Motion3.Dynamic, mass: 1000f);
        int a = s.Add(new V3(-3f, 0f, 0f), Q.Identity);
        int b = s.Add(new V3(3f, 0f, 0f), Q.Identity);
        s.Inputs.Ptr[a].Move = V3.Forward;
        s.Inputs.Ptr[b].Move = V3.Forward;
        s.Run(60);
        float lightMoved = s.R.BodyOf(light).Pose.pos.z - 2f;
        float heavyMoved = s.R.BodyOf(heavy).Pose.pos.z - 2f;
        Assert.True(lightMoved > 10f * heavyMoved);
    }

    [Fact]
    public void WalksOnCeilingWithCustomGravityAndUp()
    {
        using var s = new Scene();
        s.R.Box(new V3(0f, 10.5f, 0f), Q.Identity, Big, Motion3.Static);
        var upsideDown = Rig.Euler(180f, 0f, 0f);
        int c = s.Add(new V3(0f, 9f, 0f), upsideDown);
        s.Rules.Base.GravityVector = new V3(0f, 30f, 0f);
        s.Run(40);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Near.Eq(b.GroundingUp, -V3.Up, 1e-5f);
        Near.Eq(b.GroundHit.Normal, -V3.Up, 1e-3f);
        Near.Eq(b.Pose.pos.y, 10f - CharacterConstants.CollisionOffset, 0.002f);
        s.Inputs.Ptr[c].Move = V3.Right;
        s.Run(60);
        Assert.True(b.IsGrounded);
        Assert.True(b.Pose.pos.x > 5f);
    }

    [Theory]
    [InlineData(1f)]
    [InlineData(-1f)]
    public void WalksOnSideWallAfterUpAlignsWithWorldForward(float side)
    {
        using var s = new Scene();
        var up = V3.Forward * side;
        s.R.Box(-up * 0.5f, Q.Identity, new V3(200f, 200f, 1f), Motion3.Static);
        var rotation = Q.Identity;
        CharacterControl.SlerpCharacterUpTowardsDirection(ref rotation, 1f, up, 1e9f);
        int c = s.Add(up, rotation);
        s.Rules.Base.GravityVector = -up * 30f;
        s.Run(40);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Near.Eq(b.GroundingUp, up, 1e-5f);
        Near.Eq(b.GroundHit.Normal, up, 1e-3f);
        Near.Eq(M.Dot(b.Pose.pos, up), CharacterConstants.CollisionOffset, 0.002f);
        s.Inputs.Ptr[c].Move = V3.Right;
        s.Run(60);
        Assert.True(b.IsGrounded);
        Near.Eq(M.Dot(b.Pose.pos, up), CharacterConstants.CollisionOffset, 0.002f);
        Assert.True(b.Pose.pos.x > 5f);
    }

    [Fact]
    public void FallsOntoGroundAndBecomesGrounded()
    {
        using var s = new Scene();
        s.R.Box(Floor, Q.Identity, Big, Motion3.Static);
        int c = s.Add(new V3(0f, 5f, 0f), Q.Identity);
        bool became = false;
        for (int i = 0; i < 60; i++)
        {
            s.Run(1);
            became |= s.R.S(c).HasBecomeGrounded;
        }
        Assert.True(became);
        Assert.True(s.R.S(c).IsGrounded);
        Near.Eq(s.R.S(c).Pose.pos.y, CharacterConstants.CollisionOffset, 0.002f);
        Near.Eq(s.R.S(c).RelativeVelocity, default, 1e-3f);
    }

    [Fact]
    public void AirControlDoesNotPushIntoWalls()
    {
        using var s = new Scene();
        s.R.Box(new V3(0f, 0f, 1.5f), Q.Identity, new V3(10f, 40f, 1f), Motion3.Static);
        int c = s.Add(new V3(0f, 10f, 0.49f), Q.Identity);
        s.Inputs.Ptr[c].Move = V3.Forward;
        s.Run(5);
        Assert.True(MathF.Abs(s.R.S(c).RelativeVelocity.z) < 1e-4f);
    }
}
