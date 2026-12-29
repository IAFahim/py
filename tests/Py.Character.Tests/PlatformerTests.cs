using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe sealed class PlatformerScene : IDisposable
{
    public Rig R = new Rig();
    public PlatformerSystem P = PlatformerSystem.Create();
    public VolumeSet Volumes = VolumeSet.Create();
    public Buf<JumpPad> Pads = new Buf<JumpPad>(4);
    public Buf<V3> Anchors = new Buf<V3>(4);
    public int CrouchShape;

    public PlatformerScene()
    {
        CrouchShape = R.World.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 0.7f, 0f), 0.5f);
    }

    public PlatformerEnv Env => PlatformerEnv.From(Volumes, Pads, Anchors);

    public int Add(V3 pos)
    {
        int c = R.Character(pos, Q.Identity);
        P.Add(V3.Up);
        return c;
    }

    public int Static(V3 pos, V3 size, byte tags = 0)
    {
        int shape = R.World.Shapes.AddBox(default, size * 0.5f, Q.Identity);
        ushort mat = 0;
        if (tags != 0)
        {
            var m = Material.Default;
            m.CustomTags = tags;
            mat = R.World.AddMaterial(m);
        }
        int body = R.World.AddStatic(shape, new Pose(Q.Identity, pos), Filter.Default, mat);
        R.Sync();
        return body;
    }

    public void Floor(float top = 0f) => Static(new V3(0f, top - 0.5f, 0f), new V3(200f, 1f, 200f));

    public ref PlatformerInput In(int c) => ref P.Inputs.Ptr[c];

    public ref PlatformerState St(int c) => ref P.States.Ptr[c];

    public ref CharacterState S(int c) => ref R.S(c);

    public void Step()
    {
        R.PhysicsStep();
        P.Tick(ref R.World, ref R.System, ref R.Context, Env, Rig.Dt);
        R.World.UpdateBroadphase();
    }

    public void Run(int ticks)
    {
        for (int i = 0; i < ticks; i++) Step();
    }

    public void Press(int c, PlatformerButtons b)
    {
        In(c).Buttons |= b;
        Step();
        In(c).Buttons &= ~b;
    }

    public void Dispose()
    {
        Pads.Dispose();
        Anchors.Dispose();
        Volumes.Dispose();
        P.Dispose();
        R.Dispose();
    }
}

public unsafe class PlatformerTests
{
    static float CoyoteJumpSpeed(int ticksAfterEdge, float? bufferTime = null)
    {
        using var s = new PlatformerScene();
        s.Static(new V3(0f, -0.5f, 0f), new V3(10f, 1f, 10f));
        s.Static(new V3(0f, -20.5f, 0f), new V3(200f, 1f, 200f));
        if (bufferTime.HasValue) s.P.Params.JumpBufferTime = bufferTime.Value;
        s.P.Params.AirJumps = 0;
        int c = s.Add(new V3(0f, 0f, 1f));
        s.In(c).Move = V3.Forward;
        int guard = 0;
        while (s.S(c).IsGrounded || guard < 5)
        {
            s.Step();
            Assert.True(++guard < 200);
        }
        for (int k = 1; k < ticksAfterEdge; k++) s.Step();
        Assert.False(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        return s.S(c).RelativeVelocity.y;
    }

    [Fact]
    public void CoyoteJumpWorksJustAfterLeavingALedgeAndNotLater()
    {
        Assert.True(CoyoteJumpSpeed(3) > 8f);
        Assert.True(CoyoteJumpSpeed(7) > 8f);
        Assert.True(CoyoteJumpSpeed(12) < 0f);
    }

    static bool BufferedJumpFires(float pressHeight, float? bufferTime = null)
    {
        using var s = new PlatformerScene();
        s.Floor();
        if (bufferTime.HasValue) s.P.Params.JumpBufferTime = bufferTime.Value;
        s.P.Params.AirJumps = 0;
        int c = s.Add(new V3(0f, 4f, 0f));
        s.Run(2);
        int guard = 0;
        while (s.S(c).Pose.pos.y > pressHeight)
        {
            s.Step();
            Assert.True(++guard < 200);
        }
        Assert.False(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        Assert.True(s.S(c).RelativeVelocity.y <= 0f);
        bool landed = s.S(c).IsGrounded;
        for (int i = 0; i < 40; i++)
        {
            s.Step();
            if (s.S(c).RelativeVelocity.y > 5f) return true;
            landed |= s.S(c).IsGrounded;
        }
        Assert.True(landed);
        return false;
    }

    [Fact]
    public void BufferedJumpFiresOnLandingOnlyWhenPressedShortlyBefore()
    {
        Assert.True(BufferedJumpFires(0.5f));
        Assert.False(BufferedJumpFires(3.5f));
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.15f)]
    public void GroundedJumpDoesNotDependOnRetainingThePress(float bufferTime) => CheckGroundedJump(bufferTime);

    static void CheckGroundedJump(float bufferTime)
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.JumpBufferTime = bufferTime;
        s.P.Params.AirJumps = 0;
        int c = s.Add(default);
        s.Run(5);
        Assert.True(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        Assert.True(s.S(c).RelativeVelocity.y > 8f);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.Equal(0f, s.St(c).JumpBuffer);
    }

    [Theory]
    [InlineData(3, true)]
    [InlineData(12, false)]
    public void ZeroBufferKeepsTheConfiguredCoyoteWindow(int ticksAfterEdge, bool canJump)
    {
        float speed = CoyoteJumpSpeed(ticksAfterEdge, 0f);
        Assert.True(canJump ? speed > 8f : speed < 0f, $"vertical speed {speed}");
    }

    [Fact]
    public void LegalJumpPressesAreIndependentOfTheBufferWindow()
    {
        foreach (float duration in new[] { 0f, 0.01f, 0.05f, 0.15f, 0.3f })
        {
            CheckGroundedJump(duration);
            float shortCoyote = CoyoteJumpSpeed(3, duration);
            Assert.True(shortCoyote > 8f, $"buffer {duration}: short coyote velocity {shortCoyote}");
            float expiredCoyote = CoyoteJumpSpeed(12, duration);
            Assert.True(expiredCoyote < 0f, $"buffer {duration}: expired coyote velocity {expiredCoyote}");
        }

        Assert.False(BufferedJumpFires(0.5f, 0f));
        Assert.False(BufferedJumpFires(0.5f, 0.01f));
        Assert.True(BufferedJumpFires(0.5f, 0.15f));
        Assert.True(BufferedJumpFires(0.5f, 0.3f));
        Assert.False(BufferedJumpFires(3.5f, 0.15f));
    }

    [Fact]
    public void ZeroBufferDoesNotRememberAnEarlyAirbornePress()
    {
        Assert.False(BufferedJumpFires(0.5f, 0f));
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.15f)]
    public void GroundedRollCanJumpOnTheCurrentPress(float bufferTime)
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.JumpBufferTime = bufferTime;
        s.P.Params.AirJumps = 0;
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int c = s.Add(default);
        s.Run(5);
        s.Press(c, PlatformerButtons.Roll);
        Assert.Equal(PlatformerMode.Roll, s.St(c).Mode);
        Assert.True(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.True(s.S(c).RelativeVelocity.y > 8f);
        Assert.Equal(0f, s.St(c).JumpBuffer);
    }

    static int AirJumps(byte allowed)
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.AirJumps = allowed;
        int c = s.Add(default);
        s.Run(5);
        Assert.True(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        Assert.True(s.S(c).RelativeVelocity.y > 8f);
        int jumps = 0;
        for (int k = 0; k < 3; k++)
        {
            s.Run(6);
            Assert.False(s.S(c).IsGrounded);
            float before = s.S(c).RelativeVelocity.y;
            s.Press(c, PlatformerButtons.Jump);
            if (s.S(c).RelativeVelocity.y > before + 3f) jumps++;
        }
        return jumps;
    }

    [Fact]
    public void DoubleJumpCountsAirJumps()
    {
        Assert.Equal(0, AirJumps(0));
        Assert.Equal(1, AirJumps(1));
        Assert.Equal(2, AirJumps(2));
    }

    [Fact]
    public void HeldJumpGoesHigherThanATap()
    {
        float Peak(int holdTicks)
        {
            using var s = new PlatformerScene();
            s.Floor();
            int c = s.Add(default);
            s.Run(5);
            s.In(c).Buttons = PlatformerButtons.Jump;
            float peak = 0f;
            for (int i = 0; i < 60; i++)
            {
                if (i == holdTicks) s.In(c).Buttons = PlatformerButtons.None;
                s.Step();
                peak = MathF.Max(peak, s.S(c).Pose.pos.y);
            }
            return peak;
        }
        float tap = Peak(1), hold = Peak(30);
        Near.Eq(tap, 10f * 10f / 60f, 0.15f);
        Assert.True(hold > tap + 0.6f, $"tap {tap} hold {hold}");
    }

    [Fact]
    public void CapsuleChecksWidthAndHeightAtTheCurrentFeetAndRetries()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int a = s.Add(default);
        int b = s.Add(V3.Right * 5f);
        int first = s.R.Body(a);
        int second = s.R.Body(b);
        int wide = s.R.World.Shapes.AddCapsule(V3.Up * 0.8f, V3.Up * 0.8f, 0.8f);
        int wall = s.Static(V3.Right * 0.8f + V3.Up, new V3(0.2f, 2f, 2f));
        bool Set(int id, int shape) => s.R.System.TrySetCapsule(ref s.R.World, id, shape);
        ulong before = s.R.World.Digest();
        Assert.False(Set(first, wide));
        Assert.False(Set(wall, wide));
        Assert.False(Set(-1, wide));
        Assert.False(Set(first, int.MaxValue));
        Assert.False(Set(first, s.R.BodyOf(wall).Shape));
        Assert.Equal(before, s.R.World.Digest());
        Assert.True(Set(second, wide));
        Assert.True(Set(first, s.CrouchShape));
        Assert.Equal(wide, s.R.BodyOf(second).Shape);
        Assert.Equal(default, s.S(a).Pose.pos);
        Assert.Equal(s.CrouchShape, s.R.System.Colliders[a].Shape);
        ulong low = s.R.World.Digest();
        Assert.NotEqual(before, low);
        Assert.True(Set(first, s.CrouchShape));
        Assert.Equal(low, s.R.World.Digest());
        s.Static(V3.Up * 1.8f, new V3(2f, 0.2f, 2f));
        Assert.False(Set(first, -1));
        Assert.Equal(s.CrouchShape, s.R.BodyOf(first).Shape);
        s.S(a).Pose.pos = V3.Forward * 5f;
        s.R.Sync();
        Assert.True(Set(first, -1));
        Assert.Equal(s.R.Capsule, s.R.BodyOf(first).Shape);
        Assert.True(Set(first, wide));
        Assert.Equal(V3.Forward * 5f, s.R.BodyOf(first).Pose.pos);
        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 128; i++)
        {
            if (!Set(first, s.CrouchShape) || !Set(first, wide) || !Set(first, -1)) throw new InvalidOperationException();
        }
        Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - start);
    }

    [Fact]
    public void CapsuleOverridesGeometryWhileCrouchChoosesTheRestoreTarget()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int c = s.Add(default);
        int id = s.R.Body(c);
        s.Run(3);
        int low = s.R.World.Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 0.6f, 0.4f);
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, id, low));
        s.In(c).Buttons = PlatformerButtons.Crouch;
        s.Run(2);
        Assert.True(s.St(c).Crouched);
        Assert.Equal(low, s.R.BodyOf(id).Shape);
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, id, -1));
        Assert.Equal(s.CrouchShape, s.R.BodyOf(id).Shape);
        s.Static(V3.Up * 1.8f, new V3(3f, 0.2f, 3f));
        s.In(c).Buttons = default;
        s.Run(3);
        Assert.True(s.St(c).Crouched);
        Assert.Equal(s.CrouchShape, s.R.BodyOf(id).Shape);
    }

    [Fact]
    public void CrouchUnderALowCeilingStaysCrouched()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 2f, 4f), new V3(6f, 1f, 4f));
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int c = s.Add(default);
        s.Run(3);
        s.In(c).Buttons = PlatformerButtons.Crouch;
        s.In(c).Move = V3.Forward;
        s.Run(2);
        Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(c)).Shape);
        Assert.Equal(PlatformerMode.Crouch, s.St(c).Mode);
        while (s.S(c).Pose.pos.z < 4f) s.Step();
        s.In(c).Buttons = PlatformerButtons.None;
        s.In(c).Move = default;
        for (int i = 0; i < 40; i++)
        {
            s.Step();
            Assert.True(s.St(c).Crouched);
            Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(c)).Shape);
            Assert.True(s.S(c).Pose.pos.y < 0.05f && s.S(c).Pose.pos.y > -0.01f);
        }
        s.In(c).Move = V3.Forward;
        for (int i = 0; i < 100 && s.St(c).Crouched; i++) s.Step();
        Assert.False(s.St(c).Crouched);
        Assert.Equal(s.R.Capsule, s.R.BodyOf(s.R.Body(c)).Shape);
        Assert.True(s.S(c).Pose.pos.z > 5.9f);
        Assert.True(s.S(c).IsGrounded);
    }

    [Fact]
    public void DashCoversItsDistance()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int c = s.Add(default);
        s.Run(5);
        float z0 = s.S(c).Pose.pos.z;
        s.Press(c, PlatformerButtons.Dash);
        Assert.Equal(PlatformerMode.Dash, s.St(c).Mode);
        s.Run(7);
        var p = s.P.Params;
        Near.Eq(s.S(c).Pose.pos.z - z0, p.DashSpeed * p.DashDuration, 0.06f);
        Near.Eq(s.S(c).Pose.pos.x, 0f, 1e-4f);
        s.Step();
        Assert.NotEqual(PlatformerMode.Dash, s.St(c).Mode);
        Assert.True(M.Length(s.S(c).RelativeVelocity) <= p.DashEndSpeed + 1e-3f);
        float z1 = s.S(c).Pose.pos.z;
        s.Press(c, PlatformerButtons.Dash);
        Assert.NotEqual(PlatformerMode.Dash, s.St(c).Mode);
        Assert.True(s.S(c).Pose.pos.z - z1 < 0.3f);
    }

    [Fact]
    public void WallRunThenWallJump()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(1.5f, 5f, 0f), new V3(1f, 10f, 60f));
        int c = s.Add(new V3(0.2f, 0f, -25f));
        s.In(c).Move = V3.Forward;
        s.Run(40);
        Assert.True(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Jump);
        int running = 0;
        for (int i = 0; i < 35; i++)
        {
            s.Step();
            if (s.St(c).Mode == PlatformerMode.WallRun) running++;
        }
        Assert.True(running >= 30, $"wall ran {running} ticks");
        Assert.Equal(PlatformerMode.WallRun, s.St(c).Mode);
        Assert.True(s.S(c).Pose.pos.y > 1f, $"height {s.S(c).Pose.pos.y}");
        Assert.True(s.S(c).RelativeVelocity.z > 8f);
        float x = s.S(c).Pose.pos.x;
        s.Press(c, PlatformerButtons.Jump);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.True(s.S(c).RelativeVelocity.x < -5f);
        Assert.True(s.S(c).RelativeVelocity.y > 5f);
        s.Run(10);
        Assert.True(s.S(c).Pose.pos.x < x - 1f);
        Assert.NotEqual(PlatformerMode.WallRun, s.St(c).Mode);
    }

    [Fact]
    public void DisabledAbilitiesNeverStart()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(1.5f, 5f, 0f), new V3(1f, 10f, 60f));
        s.P.Params.Abilities = PlatformerAbilities.All & ~(PlatformerAbilities.WallRun | PlatformerAbilities.Fly | PlatformerAbilities.Dash);
        int c = s.Add(new V3(0.2f, 0f, -25f));
        s.In(c).Move = V3.Forward;
        s.Run(40);
        s.Press(c, PlatformerButtons.Fly);
        s.Press(c, PlatformerButtons.Dash);
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 60; i++)
        {
            s.Step();
            var m = s.St(c).Mode;
            Assert.True(m == PlatformerMode.Ground || m == PlatformerMode.Air, $"mode {m}");
        }
    }

    [Fact]
    public void LedgeGrabHangAndClimbUp()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 1.5f, 3f), new V3(6f, 3f, 2f));
        int c = s.Add(new V3(0f, 0f, 0.5f));
        s.Run(3);
        s.In(c).Move = V3.Forward;
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 60 && s.St(c).Mode != PlatformerMode.LedgeHang; i++) s.Step();
        Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
        s.In(c).Move = default;
        s.Run(2);
        var hang = s.S(c).Pose.pos;
        Near.Eq(hang.y, 3f - s.P.Params.LedgeHandHeight, 0.02f);
        for (int i = 0; i < 30; i++)
        {
            s.Step();
            Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
            Near.Eq(s.S(c).Pose.pos, hang, 1e-3f);
        }
        s.Press(c, PlatformerButtons.Jump);
        Assert.Equal(PlatformerMode.LedgeClimb, s.St(c).Mode);
        for (int i = 0; i < 120 && s.St(c).Mode == PlatformerMode.LedgeClimb; i++) s.Step();
        s.Run(5);
        Assert.Equal(PlatformerMode.Ground, s.St(c).Mode);
        Assert.True(s.S(c).IsGrounded);
        Near.Eq(s.S(c).Pose.pos.y, 3f + CharacterConstants.CollisionOffset, 0.01f);
        Assert.True(s.S(c).Pose.pos.z > 2.4f);
    }

    [Fact]
    public void ClimbsALadderOntoItsTop()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 2f, 3.5f), new V3(4f, 4f, 3f), 1);
        s.P.Params.ClimbTag = 1;
        int c = s.Add(default);
        s.Run(3);
        s.In(c).Move = V3.Forward;
        bool climbed = false;
        float maxY = 0f;
        var log = new System.Text.StringBuilder();
        for (int i = 0; i < 200; i++)
        {
            s.Step();
            if (i % 5 == 0) log.Append($"{i}:{s.St(c).Mode}:{s.S(c).Pose.pos.y:F2}:{s.S(c).Pose.pos.z:F2} ");
            if (s.St(c).Mode == PlatformerMode.Climb)
            {
                climbed = true;
                Assert.True(s.S(c).Pose.pos.z < 2f, $"tick {i} at {s.S(c).Pose.pos.y} {s.S(c).Pose.pos.z}");
            }
            maxY = MathF.Max(maxY, s.S(c).Pose.pos.y);
            if (climbed && s.St(c).Mode == PlatformerMode.Ground && s.S(c).Pose.pos.y > 3.9f) s.In(c).Move = default;
        }
        Assert.True(climbed);
        Assert.True(s.S(c).IsGrounded);
        Assert.True(MathF.Abs(s.S(c).Pose.pos.y - 4.01f) < 0.01f, log.ToString());
        Assert.True(s.S(c).Pose.pos.z > 2.5f);
        Assert.True(maxY < 4.5f);
    }

    [Fact]
    public void NoClimbingWithoutTheClimbTag()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 2f, 3.5f), new V3(4f, 4f, 3f));
        s.P.Params.ClimbTag = 1;
        int c = s.Add(default);
        s.In(c).Move = V3.Forward;
        for (int i = 0; i < 100; i++)
        {
            s.Step();
            Assert.NotEqual(PlatformerMode.Climb, s.St(c).Mode);
        }
        Assert.True(s.S(c).Pose.pos.y < 0.05f);
    }

    [Fact]
    public void FloatsAndSwimsUpOutOfWater()
    {
        using var s = new PlatformerScene();
        s.Floor(-6f);
        s.Volumes.Water.Add(new WaterVolume { Region = new Aabb(new V3(-20f, -6f, -20f), new V3(20f, 0f, 20f)), Up = V3.Up, Surface = 0f, Density = 1000f, Filter = Filter.Default });
        int c = s.Add(new V3(0f, -5f, 0f));
        s.Run(3);
        Assert.Equal(PlatformerMode.Swim, s.St(c).Mode);
        s.In(c).Buttons = PlatformerButtons.Jump;
        float rise = 0f;
        for (int i = 0; i < 150; i++)
        {
            s.Step();
            rise = MathF.Max(rise, s.S(c).RelativeVelocity.y);
            Assert.True(s.St(c).Mode == PlatformerMode.Swim, $"tick {i} mode {s.St(c).Mode} y {s.S(c).Pose.pos.y}");
        }
        Assert.True(rise > 2f && rise < 5f, $"rise {rise}");
        float centre = s.S(c).Pose.pos.y + 1f;
        Assert.True(centre < 0f && centre > -s.P.Params.SwimJumpDepth, $"centre {centre}");
        s.In(c).Buttons = PlatformerButtons.None;
        s.Step();
        s.Press(c, PlatformerButtons.Jump);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        float peak = -10f;
        bool back = false;
        for (int i = 0; i < 120; i++)
        {
            s.Step();
            peak = MathF.Max(peak, s.S(c).Pose.pos.y + 1f);
            back |= s.St(c).Mode == PlatformerMode.Swim;
        }
        Assert.True(peak > 1f, $"peak centre {peak}");
        Assert.True(back);
        s.Run(250);
        centre = s.S(c).Pose.pos.y + 1f;
        Assert.True(centre < 0f && centre > -0.6f, $"floats at centre {centre}");
        Near.Eq(s.S(c).RelativeVelocity.y, 0f, 0.05f);
    }

    [Fact]
    public void FliesWithoutGravity()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int c = s.Add(default);
        s.Run(3);
        s.Press(c, PlatformerButtons.Fly);
        Assert.Equal(PlatformerMode.Fly, s.St(c).Mode);
        s.In(c).Buttons = PlatformerButtons.Jump;
        s.Run(50);
        Assert.True(s.S(c).Pose.pos.y > 5f);
        s.In(c).Buttons = PlatformerButtons.None;
        s.In(c).Move = V3.Right;
        s.Run(60);
        float y = s.S(c).Pose.pos.y;
        s.Run(20);
        Near.Eq(s.S(c).Pose.pos.y, y, 0.01f);
        Near.Eq(s.S(c).RelativeVelocity, V3.Right * s.P.Params.FlyMaxSpeed, 0.05f);
        s.In(c).Move = default;
        s.Press(c, PlatformerButtons.Fly);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        s.Run(150);
        Assert.True(s.S(c).IsGrounded);
    }

    [Fact]
    public void JumpPadMaterialLaunchesToItsHeight()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, -0.4f, 0f), new V3(2f, 1f, 2f), 2);
        s.P.Params.JumpPadTag = 2;
        int c = s.Add(new V3(0f, 0.2f, 0f));
        float peak = 0f;
        for (int i = 0; i < 80; i++)
        {
            s.Step();
            peak = MathF.Max(peak, s.S(c).Pose.pos.y);
        }
        float expected = 0.1f + s.P.Params.JumpPadSpeed * s.P.Params.JumpPadSpeed / 60f;
        Near.Eq(peak, expected, 0.4f);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void OnlyTheTaggedTerrainSurfaceActsAsAJumpPad(bool heightfield)
    {
        using var s = new PlatformerScene();
        var tagged = Material.Default;
        tagged.CustomTags = 2;
        ushort pad = s.R.World.AddMaterial(tagged);
        int terrain = heightfield
            ? s.R.World.Shapes.AddHeightfield([0, 0, 0, 0, 0, 0], 2, 3, new V3(24, 1, 12), [pad, 0])
            : s.R.World.Shapes.AddMesh([new(-12, 0, -12), new(-12, 0, 12), new(12, 0, -12), new(12, 0, 12)],
                [0, 1, 2, 2, 1, 3], [pad, 0]);
        var pose = heightfield ? new Pose(Q.Identity, new V3(-12, 0, -12)) : Pose.Identity;
        s.R.World.AddStatic(terrain, pose, Filter.Default);
        s.R.Sync();
        s.P.Params.JumpPadTag = 2;
        int launch = s.Add(new V3(0, 0.2f, -6));
        int stay = s.Add(new V3(0, 0.2f, 6));
        float peak = 0f;
        for (int i = 0; i < 60; i++)
        {
            s.Step();
            peak = MathF.Max(peak, s.S(launch).Pose.pos.y);
        }
        Assert.True(peak > 1f);
        Assert.True(s.S(stay).IsGrounded);
        Assert.Equal((ushort)0, s.S(stay).GroundHit.Material);
        Assert.InRange(s.S(stay).Pose.pos.y, -0.05f, 0.25f);
    }

    [Fact]
    public void JumpPadRegionLaunchesAlongItsVelocity()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Pads.Add(new JumpPad { Region = new Aabb(new V3(-1f, -0.1f, -1f), new V3(1f, 0.5f, 1f)), Velocity = new V3(0f, 15f, 5f) });
        int c = s.Add(default);
        float peak = 0f;
        for (int i = 0; i < 60; i++)
        {
            s.Step();
            peak = MathF.Max(peak, s.S(c).Pose.pos.y);
        }
        Near.Eq(peak, 15f * 15f / 60f, 0.4f);
        Assert.True(s.S(c).Pose.pos.z > 4f);
    }

    [Fact]
    public void RopeSwingsAndReleaseKeepsMomentum()
    {
        using var s = new PlatformerScene();
        s.Floor(-50f);
        var anchor = new V3(0f, 10f, 0f);
        s.Anchors.Add(anchor);
        s.Anchors.Add(new V3(30f, 10f, 0f));
        int c = s.Add(new V3(-6f, 6f, 0f));
        s.Press(c, PlatformerButtons.Interact);
        Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
        Near.Eq(s.St(c).Anchor, anchor, 1e-6f);
        float len = s.St(c).RopeLength;
        Near.Eq(len, MathF.Sqrt(36f + 9f), 1e-3f);
        float maxX = -10f;
        int crossed = 0;
        float prevVx = 0f;
        for (int i = 0; i < 200; i++)
        {
            s.Step();
            var centre = s.S(c).Pose.pos + V3.Up;
            Assert.True(M.Length(centre - anchor) <= len + 1e-3f);
            float vx = s.S(c).RelativeVelocity.x;
            if (prevVx > 0f && vx <= 0f && crossed == 0) crossed = i;
            prevVx = vx;
            if (crossed == 0) maxX = MathF.Max(maxX, s.S(c).Pose.pos.x);
        }
        Assert.True(crossed > 0);
        Assert.True(maxX > 4.5f, $"swung to {maxX}");
        Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
        while (!(s.S(c).Pose.pos.x > -0.5f && s.S(c).RelativeVelocity.x > 0f)) s.Step();
        var v = s.S(c).RelativeVelocity;
        Assert.True(v.x > 5f);
        s.Press(c, PlatformerButtons.Interact);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Near.Eq(s.S(c).RelativeVelocity, v, 1e-4f);
        float x = s.S(c).Pose.pos.x;
        s.Run(10);
        Near.Eq(s.S(c).Pose.pos.x - x, v.x * 10f * Rig.Dt, 0.05f);
        Assert.True(M.Length(s.S(c).Pose.pos + V3.Up - anchor) > len + 0.5f);
    }

    [Fact]
    public void WalksAllTheWayAroundASmallPlanet()
    {
        using var s = new PlatformerScene();
        const float Radius = 5f;
        int sphere = s.R.World.Shapes.AddSphere(V3.Zero, Radius);
        s.R.World.AddStatic(sphere, Pose.Identity, Filter.Default);
        s.R.Sync();
        s.Volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = V3.Zero, Radius = 100f, Strength = 30f, Falloff = Falloff.Constant, Filter = Filter.Default });
        int c = s.Add(new V3(0f, Radius + 0.01f, 0f));
        s.Run(5);
        float angle = 0f;
        float prev = MathF.Atan2(s.S(c).Pose.pos.z, s.S(c).Pose.pos.y);
        int grounded = 0, ticks = 0;
        while (angle < 2f * MathF.PI + 0.3f)
        {
            var up = s.St(c).Up;
            s.In(c).Move = M.Normalize(M.Cross(V3.Right, up));
            s.Step();
            ticks++;
            Assert.True(ticks < 600, $"stuck at angle {angle}");
            var p = s.S(c).Pose.pos;
            float a = MathF.Atan2(p.z, p.y);
            float d = a - prev;
            if (d > MathF.PI) d -= 2f * MathF.PI;
            if (d < -MathF.PI) d += 2f * MathF.PI;
            angle += d;
            prev = a;
            Assert.True(MathF.Abs(M.Length(p) - Radius) < 0.1f, $"off the surface at {M.Length(p)} tick {ticks} angle {angle} grounded {s.S(c).IsGrounded}");
            Assert.True(MathF.Abs(p.x) < 0.05f);
            Assert.True(M.Dot(s.St(c).Up, M.Normalize(p)) > 0.995f);
            Assert.True(M.Dot(s.S(c).Pose.rot * V3.Up, s.St(c).Up) > 0.9999f);
            if (s.S(c).IsGrounded) grounded++;
        }
        Assert.True(grounded >= ticks - 2, $"grounded {grounded}/{ticks}");
    }

    [Fact]
    public void GravityAtAndWaterDepthMatchTheVolumes()
    {
        var v = VolumeSet.Create();
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(0f, -10f, 0f), Radius = 20f, Strength = 9f, Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-1f), new V3(1f)), Gravity = new V3(1f, 0f, 0f), Additive = 1, Filter = Filter.Default });
        v.Water.Add(new WaterVolume { Region = new Aabb(new V3(-5f), new V3(5f)), Up = V3.Up, Surface = 2f, Filter = Filter.Default });
        var pads = new Buf<JumpPad>(1);
        var anchors = new Buf<V3>(1);
        var env = PlatformerEnv.From(v, pads, anchors);
        Near.Eq(Platformer.GravityAt(env, V3.Zero, Filter.Default, new V3(0f, -30f, 0f)), new V3(1f, -9f, 0f), 1e-5f);
        Near.Eq(Platformer.GravityAt(env, new V3(0f, 30f, 0f), Filter.Default, new V3(0f, -30f, 0f)), new V3(0f, -30f, 0f), 1e-6f);
        Assert.True(Platformer.WaterDepth(env, new V3(0f, -1f, 0f), Filter.Default, out float d));
        Near.Eq(d, 3f, 1e-6f);
        Assert.False(Platformer.WaterDepth(env, new V3(0f, 3f, 0f), Filter.Default, out _));
        Assert.False(Platformer.WaterDepth(env, new V3(9f, 0f, 0f), Filter.Default, out _));
        pads.Dispose();
        anchors.Dispose();
        v.Dispose();
    }

    [Fact]
    public void ApplyShapesIsANoOpWithoutCrouchShapes()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int c = s.Add(default);
        s.In(c).Buttons = PlatformerButtons.Crouch;
        s.Run(5);
        Assert.True(s.St(c).Crouched);
        Assert.Equal(s.R.Capsule, s.R.BodyOf(s.R.Body(c)).Shape);
        Assert.True(s.P.Count == 1);
        s.P.Remove(0);
        Assert.Equal(0, s.P.Count);
    }
}
