using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class PlatformerMovementTests
{
    static void Step(PlatformerScene s, in PlatformerEnv env)
    {
        s.R.PhysicsStep();
        s.P.Tick(ref s.R.World, ref s.R.System, ref s.R.Context, env, Rig.Dt);
        s.R.World.UpdateBroadphase();
    }

    static void Press(PlatformerScene s, int c, PlatformerButtons b, in PlatformerEnv env)
    {
        s.In(c).Buttons |= b;
        Step(s, env);
        s.In(c).Buttons &= ~b;
    }

    static (int ticks, float distance, float maxFall) Fall(bool glide)
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.AirJumps = 0;
        int c = s.Add(new V3(0f, 20f, 0f));
        s.In(c).Move = V3.Forward;
        if (glide) s.In(c).Buttons = PlatformerButtons.Jump;
        int ticks = 0;
        float maxFall = 0f;
        while (!s.S(c).IsGrounded)
        {
            s.Step();
            ticks++;
            if (glide && ticks > 1 && !s.S(c).IsGrounded) Assert.Equal(PlatformerMode.Glide, s.St(c).Mode);
            if (ticks > 30) maxFall = MathF.Max(maxFall, -s.S(c).RelativeVelocity.y);
            Assert.True(ticks < 2000);
        }
        return (ticks, s.S(c).Pose.pos.z, maxFall);
    }

    [Fact]
    public void GlidingFallsSlowerAndTravelsFartherThanAPlainFall()
    {
        var plain = Fall(false);
        var glide = Fall(true);
        var p = PlatformerParams.Default;
        Assert.True(glide.ticks > plain.ticks * 4, $"glide {glide.ticks} plain {plain.ticks}");
        Assert.True(glide.distance > plain.distance * 4f, $"glide {glide.distance} plain {plain.distance}");
        Assert.True(glide.maxFall <= p.GlideFallSpeed + 1e-4f, $"fell at {glide.maxFall}");
        Near.Eq(glide.maxFall, p.GlideFallSpeed, 1e-3f);
        float expectedTicks = 20f / p.GlideFallSpeed / Rig.Dt;
        Assert.True(MathF.Abs(glide.ticks - expectedTicks) < 25f, $"{glide.ticks} vs {expectedTicks}");
        Assert.True(plain.maxFall > 15f);
    }

    [Fact]
    public void GlideTurnsTowardTheInputAtItsTurnRate()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int c = s.Add(new V3(0f, 30f, 0f));
        s.In(c).Move = V3.Forward;
        s.In(c).Buttons = PlatformerButtons.Jump;
        s.Run(40);
        Assert.Equal(PlatformerMode.Glide, s.St(c).Mode);
        Near.Eq(s.St(c).Normal, V3.Forward, 1e-4f);
        s.In(c).Move = V3.Right;
        s.Run(10);
        float turn = MathF.Atan2(s.St(c).Normal.x, s.St(c).Normal.z);
        Near.Eq(turn, s.P.Params.GlideTurnRate * Rig.Dt * 10f, 1e-3f);
        s.Run(200);
        Near.Eq(s.St(c).Normal, V3.Right, 1e-4f);
        Near.Eq(s.S(c).RelativeVelocity.x, s.P.Params.GlideSpeed, 0.05f);
        s.In(c).Buttons = PlatformerButtons.None;
        s.Step();
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
    }

    [Fact]
    public void GlideNeedsItsAbilityAndAHeldJumpWhileFalling()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.Abilities &= ~PlatformerAbilities.Glide;
        int c = s.Add(new V3(0f, 10f, 0f));
        s.In(c).Buttons = PlatformerButtons.Jump;
        for (int i = 0; i < 30; i++)
        {
            s.Step();
            Assert.NotEqual(PlatformerMode.Glide, s.St(c).Mode);
        }
        using var t = new PlatformerScene();
        t.Floor();
        int d = t.Add(default);
        t.Run(5);
        t.In(d).Buttons = PlatformerButtons.Jump;
        for (int i = 0; i < 15; i++)
        {
            t.Step();
            Assert.True(t.S(d).RelativeVelocity.y > 0f);
            Assert.NotEqual(PlatformerMode.Glide, t.St(d).Mode);
        }
        for (int i = 0; i < 60 && t.St(d).Mode != PlatformerMode.Glide; i++) t.Step();
        Assert.Equal(PlatformerMode.Glide, t.St(d).Mode);
    }

    static float ExpectedRollDistance(in PlatformerParams p, out int ticks)
    {
        float speed = p.RollSpeed, time = 0f, distance = 0f;
        ticks = 0;
        while (true)
        {
            speed = MathF.Max(0f, speed - p.RollFriction * Rig.Dt);
            distance += speed * Rig.Dt;
            ticks++;
            if (speed <= 0f || (time >= p.RollDuration && speed <= p.RollSpeed)) return distance;
            time += Rig.Dt;
        }
    }

    [Fact]
    public void RollCoversItsDistanceWithTheCrouchCapsuleThenStands()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int c = s.Add(default);
        s.Run(5);
        float z0 = s.S(c).Pose.pos.z;
        s.Press(c, PlatformerButtons.Roll);
        int ticks = 1;
        Assert.Equal(PlatformerMode.Roll, s.St(c).Mode);
        while (s.St(c).Mode == PlatformerMode.Roll)
        {
            Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(c)).Shape);
            Assert.True(s.S(c).IsGrounded);
            s.Step();
            ticks++;
            Assert.True(ticks < 200);
        }
        float expected = ExpectedRollDistance(s.P.Params, out int expectedTicks);
        Assert.Equal(expectedTicks, ticks);
        Near.Eq(s.S(c).Pose.pos.z - z0, expected, 0.02f);
        Near.Eq(s.S(c).Pose.pos.x, 0f, 1e-4f);
        Assert.Equal(PlatformerMode.Ground, s.St(c).Mode);
        Assert.False(s.St(c).Crouched);
        Assert.Equal(s.R.Capsule, s.R.BodyOf(s.R.Body(c)).Shape);
        s.Press(c, PlatformerButtons.Roll);
        Assert.NotEqual(PlatformerMode.Roll, s.St(c).Mode);
        s.Run(40);
        s.Press(c, PlatformerButtons.Roll);
        Assert.Equal(PlatformerMode.Roll, s.St(c).Mode);
    }

    [Fact]
    public void RollUnderALowCeilingEndsCrouched()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 2f, 4f), new V3(6f, 1f, 4f));
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int c = s.Add(default);
        s.Run(5);
        s.Press(c, PlatformerButtons.Roll);
        for (int i = 0; i < 100 && s.St(c).Mode == PlatformerMode.Roll; i++) s.Step();
        Assert.True(s.S(c).Pose.pos.z > 3f && s.S(c).Pose.pos.z < 5.5f, $"z {s.S(c).Pose.pos.z}");
        for (int i = 0; i < 30; i++)
        {
            s.Step();
            Assert.Equal(PlatformerMode.Crouch, s.St(c).Mode);
            Assert.True(s.St(c).Crouched);
            Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(c)).Shape);
            Assert.True(s.S(c).Pose.pos.y < 0.05f);
        }
    }

    [Fact]
    public void RollKeepsMomentumDownASlope()
    {
        using var s = new PlatformerScene();
        s.Floor(-30f);
        float angle = 25f * M.DegToRad;
        var rot = M.AxisAngle(V3.Right, angle);
        var n = rot * V3.Up;
        var downhill = rot * V3.Forward;
        int shape = s.R.World.Shapes.AddBox(default, new V3(4f, 0.5f, 30f), Q.Identity);
        s.R.World.AddStatic(shape, new Pose(rot, -n * 0.5f), Filter.Default);
        s.R.Sync();
        Assert.True(downhill.y < 0f);
        int c = s.Add(-downhill * 12f + n * 0.05f);
        s.Run(10);
        Assert.True(s.S(c).IsGrounded);
        s.Press(c, PlatformerButtons.Roll);
        float maxSpeed = 0f;
        int ticks = 1;
        for (; ticks < 40 && s.St(c).Mode == PlatformerMode.Roll; ticks++)
        {
            s.Step();
            maxSpeed = MathF.Max(maxSpeed, M.Length(s.S(c).RelativeVelocity));
        }
        ExpectedRollDistance(s.P.Params, out int flatTicks);
        Assert.True(ticks > flatTicks + 10, $"rolled {ticks} ticks, flat {flatTicks}");
        Assert.True(maxSpeed > s.P.Params.RollSpeed + 2f, $"max speed {maxSpeed}");
        Assert.True(M.Dot(s.S(c).RelativeVelocity, downhill) > 0.99f * M.Length(s.S(c).RelativeVelocity));
    }

    static int Grab(PlatformerScene s, V3 start)
    {
        int c = s.Add(start);
        s.Run(3);
        s.In(c).Move = V3.Forward;
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 60 && s.St(c).Mode != PlatformerMode.LedgeHang; i++) s.Step();
        Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
        s.In(c).Move = default;
        s.Run(2);
        return c;
    }

    [Fact]
    public void ShimmiesAlongALedgeAndStopsAtItsEnd()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 1.5f, 3f), new V3(6f, 3f, 2f));
        int c = Grab(s, new V3(0f, 0f, 0.5f));
        var hang = s.S(c).Pose.pos;
        float speed = s.P.Params.ShimmySpeed;
        s.In(c).Move = V3.Right;
        s.Run(25);
        Near.Eq(s.S(c).Pose.pos.x - hang.x, speed * 25f * Rig.Dt, 0.01f);
        float prev = s.S(c).Pose.pos.x;
        for (int i = 0; i < 100; i++)
        {
            s.Step();
            Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
            Near.Eq(s.S(c).Pose.pos.y, hang.y, 1e-3f);
            Near.Eq(s.S(c).Pose.pos.z, hang.z, 1e-3f);
            Assert.True(s.S(c).Pose.pos.x >= prev - 1e-5f);
            prev = s.S(c).Pose.pos.x;
        }
        float end = s.S(c).Pose.pos.x;
        Assert.True(end > 3f - s.P.Params.ShimmyLead - 0.06f && end <= 3f - s.P.Params.ShimmyLead + 1e-3f, $"stopped at {end}");
        s.In(c).Move = -V3.Right;
        s.Run(60);
        Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
        Near.Eq(s.S(c).Pose.pos.x, end - speed * 60f * Rig.Dt, 0.01f);
        s.In(c).Move = default;
        float x = s.S(c).Pose.pos.x;
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 120 && s.St(c).Mode == PlatformerMode.LedgeClimb; i++) s.Step();
        s.Run(5);
        Assert.Equal(PlatformerMode.Ground, s.St(c).Mode);
        Near.Eq(s.S(c).Pose.pos.y, 3f + CharacterConstants.CollisionOffset, 0.01f);
        Near.Eq(s.S(c).Pose.pos.x, x, 0.01f);
    }

    [Fact]
    public void ShimmyStopsAtAnInsideCornerAndDropsAnywhere()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Static(new V3(0f, 1.5f, 3f), new V3(6f, 3f, 2f));
        s.Static(new V3(-2f, 3f, 1f), new V3(1f, 6f, 2f));
        int c = Grab(s, new V3(0f, 0f, 0.5f));
        var hang = s.S(c).Pose.pos;
        s.In(c).Move = -V3.Right;
        s.Run(80);
        Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
        float stop = -1.5f + s.P.Params.Radius;
        Assert.True(s.S(c).Pose.pos.x > stop && s.S(c).Pose.pos.x < stop + 0.06f, $"stopped at {s.S(c).Pose.pos.x}");
        Near.Eq(s.S(c).Pose.pos.y, hang.y, 1e-3f);
        s.In(c).Move = default;
        s.Press(c, PlatformerButtons.Crouch);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        s.Run(60);
        Assert.True(s.S(c).IsGrounded);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ReusedBodyCannotPullAHangingOrClimbingActor(bool climb)
    {
        using var s = new PlatformerScene();
        s.Floor();
        int body = s.R.Box(new V3(0f, 1.5f, 3f), Q.Identity, new V3(6f, 3f, 2f), Motion3.Kinematic);
        int c = Grab(s, new V3(0f, 0f, 0.5f));
        if (climb) s.Press(c, PlatformerButtons.Jump);
        Assert.Equal(climb ? PlatformerMode.LedgeClimb : PlatformerMode.LedgeHang, s.St(c).Mode);
        Assert.Equal(body, s.St(c).AnchorBody);
        var before = s.S(c).Pose.pos;
        s.P.ReleaseBodyReferences(ref s.R.System, body);
        s.R.World.Remove(body);
        int fresh = s.R.Box(new V3(80f, 1.5f, 3f), Q.Identity, new V3(6f, 3f, 2f), Motion3.Kinematic);
        Assert.Equal(body, fresh);
        s.Step();
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.False(s.St(c).Anchored);
        Assert.True(M.Distance(s.S(c).Pose.pos, before) < 0.5f);
    }

    [Fact]
    public void ReusedBodyCannotCaptureOrReactToAnOldRope()
    {
        using var s = new PlatformerScene();
        int ship = s.R.Box(new V3(0f, 12f, 0f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic);
        var anchors = new Buf<RopeAnchor>(2);
        try
        {
            anchors.Add(new RopeAnchor { Body = ship, Point = -V3.Up * 0.5f });
            int c = s.Add(new V3(-4f, 6f, 0f));
            Press(s, c, PlatformerButtons.Interact, PlatformerEnv.From(s.Volumes, s.Pads, s.Anchors, anchors));
            Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
            s.P.ReleaseBodyReferences(ref s.R.System, ship, ref anchors);
            s.R.World.Remove(ship);
            int replacement = s.R.Box(new V3(2f, 12f, 0f), Q.Identity, new V3(1f), Motion3.Dynamic);
            Assert.Equal(ship, replacement);
            var env = PlatformerEnv.From(s.Volumes, s.Pads, s.Anchors, anchors);
            Step(s, env);
            Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
            Assert.False(s.St(c).Anchored);
            Near.Eq(s.R.Mot(replacement).Linear, default);
            Press(s, c, PlatformerButtons.Interact, env);
            Assert.False(s.St(c).Anchored);
            Assert.Equal(0, anchors.Length);
        }
        finally
        {
            anchors.Dispose();
        }
    }

    [Fact]
    public void HangsOnAMovingKinematicLedgeAndMovesWithIt()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int body = s.R.Box(new V3(0f, 1.5f, 3f), Q.Identity, new V3(6f, 3f, 2f), Motion3.Kinematic);
        int c = Grab(s, new V3(0f, 0f, 0.5f));
        Assert.True(s.St(c).Anchored);
        Assert.Equal(body, s.St(c).AnchorBody);
        var local = s.R.BodyOf(body).Pose.InverseApply(s.S(c).Pose.pos);
        s.R.Mot(body).Linear = new V3(1.5f, 0.6f, 0f);
        s.R.Mot(body).Angular = new V3(0f, 0.4f, 0f);
        for (int i = 0; i < 60; i++)
        {
            s.Step();
            Assert.Equal(PlatformerMode.LedgeHang, s.St(c).Mode);
            Near.Eq(s.R.BodyOf(body).Pose.InverseApply(s.S(c).Pose.pos), local, 2e-3f);
        }
        var bp = s.R.BodyOf(body).Pose;
        Assert.True(bp.pos.x > 1.7f && bp.pos.y > 2.1f);
        var face = s.S(c).Pose.rot * V3.Forward;
        Assert.True(M.Dot(face, -s.St(c).Normal) > 0.99f);
        Near.Eq(s.St(c).Normal, bp.rot * -V3.Forward, 1e-3f);
        var at = s.S(c).Pose.pos;
        var omega = bp.rot * s.R.Mot(body).Angular;
        var pv = s.R.Mot(body).Linear + M.Cross(omega, s.St(c).Anchor - bp.pos);
        s.Press(c, PlatformerButtons.Crouch);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.False(s.St(c).Anchored);
        Near.Eq(s.S(c).RelativeVelocity, pv, 0.05f);
    }

    [Fact]
    public void ClimbsOntoAMovingLedge()
    {
        using var s = new PlatformerScene();
        s.Floor();
        int body = s.R.Box(new V3(0f, 1.5f, 3f), Q.Identity, new V3(6f, 3f, 2f), Motion3.Kinematic, true);
        int c = Grab(s, new V3(0f, 0f, 0.5f));
        s.R.Mot(body).Linear = new V3(1f, 0f, 0f);
        s.Run(10);
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 120 && s.St(c).Mode == PlatformerMode.LedgeClimb; i++) s.Step();
        s.Run(10);
        Assert.Equal(PlatformerMode.Ground, s.St(c).Mode);
        Assert.Equal(body, s.S(c).GroundHit.Body);
        var local = s.R.BodyOf(body).Pose.InverseApply(s.S(c).Pose.pos);
        s.Run(30);
        Near.Eq(s.R.BodyOf(body).Pose.InverseApply(s.S(c).Pose.pos), local, 0.02f);
    }

    [Fact]
    public void RopeOnAMovingBodyFollowsIt()
    {
        using var s = new PlatformerScene();
        s.Floor(-80f);
        int ship = s.R.Box(new V3(0f, 12f, 0f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic);
        var bodyAnchors = new Buf<RopeAnchor>(2);
        bodyAnchors.Add(new RopeAnchor { Body = ship, Point = new V3(0f, -0.5f, 0f) });
        var env = PlatformerEnv.From(s.Volumes, s.Pads, s.Anchors, bodyAnchors);
        int c = s.Add(new V3(-4f, 6f, 0f));
        Press(s, c, PlatformerButtons.Interact, env);
        Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
        Assert.True(s.St(c).Anchored);
        float len = s.St(c).RopeLength;
        Near.Eq(len, MathF.Sqrt(16f + 4.5f * 4.5f), 1e-3f);
        s.R.Mot(ship).Linear = new V3(3f, 0f, 0f);
        float x0 = s.S(c).Pose.pos.x, s0 = s.R.BodyOf(ship).Pose.pos.x;
        for (int i = 0; i < 200; i++)
        {
            Step(s, env);
            Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
            var anchor = s.R.BodyOf(ship).Pose.Apply(new V3(0f, -0.5f, 0f));
            Near.Eq(s.St(c).Anchor, anchor, 1e-4f);
            Assert.True(M.Length(s.S(c).Pose.pos + V3.Up - anchor) <= len + 1e-3f);
        }
        float shipMoved = s.R.BodyOf(ship).Pose.pos.x - s0;
        Near.Eq(shipMoved, 12f, 0.01f);
        Assert.True(MathF.Abs(s.S(c).Pose.pos.x - x0 - shipMoved) < len + 0.1f);
        Assert.True(s.S(c).Pose.pos.x - x0 > 6f);
        s.R.World.Remove(ship);
        s.R.Sync();
        Step(s, env);
        Assert.Equal(PlatformerMode.Air, s.St(c).Mode);
        Assert.False(s.St(c).Anchored);
        bodyAnchors.Dispose();
    }

    static float PullBox(float boxMass, float characterMass, Motion3 motion)
    {
        using var s = new PlatformerScene();
        s.Floor(-80f);
        int box = s.R.Box(new V3(0f, 10f, 0f), Q.Identity, new V3(1f, 1f, 1f), motion, false, boxMass);
        var bodyAnchors = new Buf<RopeAnchor>(2);
        bodyAnchors.Add(new RopeAnchor { Body = box, Point = new V3(0f, -0.5f, 0f) });
        var env = PlatformerEnv.From(s.Volumes, s.Pads, s.Anchors, bodyAnchors);
        int c = s.Add(new V3(-5f, 6f, 0f));
        s.R.P(c).Mass = characterMass;
        Press(s, c, PlatformerButtons.Interact, env);
        Assert.Equal(PlatformerMode.Rope, s.St(c).Mode);
        float len = s.St(c).RopeLength;
        float x0 = s.R.BodyOf(box).Pose.pos.x;
        for (int i = 0; i < 20; i++)
        {
            Step(s, env);
            var anchor = s.R.BodyOf(box).Pose.Apply(new V3(0f, -0.5f, 0f));
            Assert.True(M.Length(s.S(c).Pose.pos + V3.Up - anchor) <= len + 0.15f);
        }
        bodyAnchors.Dispose();
        return s.R.BodyOf(box).Pose.pos.x - x0;
    }

    [Fact]
    public void RopePullsALightDynamicBodyAndNotAHeavyOne()
    {
        float light = PullBox(2f, 80f, Motion3.Dynamic);
        float medium = PullBox(20f, 80f, Motion3.Dynamic);
        float heavy = PullBox(1e6f, 80f, Motion3.Dynamic);
        float kinematic = PullBox(1f, 80f, Motion3.Kinematic);
        Assert.True(light < -0.3f, $"light moved {light}");
        Assert.True(medium < 0f && medium > light, $"medium {medium} light {light}");
        Assert.True(MathF.Abs(heavy) < 1e-3f, $"heavy moved {heavy}");
        Assert.Equal(0f, kinematic);
    }

    [Fact]
    public void RopeReactionBalancesTheImpulse()
    {
        using var s = new PlatformerScene();
        int box = s.R.Box(new V3(0f, 10f, 0f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Dynamic, false, 4f);
        int c = s.Add(new V3(-5f, 6f, 0f));
        s.R.P(c).Mass = 60f;
        var step = s.R.Step(c);
        var anchor = new V3(0.3f, 9.5f, 0.2f);
        var n = M.Normalize(new V3(-1f, -0.8f, 0.1f));
        s.R.Context.ClearDeferred();
        float share = Platformer.RopeReaction(ref s.R.Env, ref step, box, anchor, n, 2f);
        Assert.Equal(1, s.R.Context.Deferred.Length);
        var imp = s.R.Context.Deferred.Ptr[0];
        Assert.Equal(box, imp.Body);
        float onCharacter = 60f * share * 2f;
        var onBox = imp.LinearVelocityChange * 4f;
        Near.Eq(onBox, n * onCharacter, 1e-3f);
        Assert.True(share > 0f && share < 1f);
        Assert.True(M.LengthSq(imp.AngularVelocityChange) > 0f);
        s.R.Context.ClearDeferred();
        int wall = s.Static(new V3(5f, 5f, 0f), new V3(1f, 1f, 1f));
        Assert.Equal(1f, Platformer.RopeReaction(ref s.R.Env, ref step, wall, anchor, n, 2f));
        Assert.Equal(0, s.R.Context.Deferred.Length);
    }

    [Fact]
    public void RestoreWithAnotherCharacterCountResizesTheInputs()
    {
        var p = PlatformerSystem.Create(4);
        for (int i = 0; i < 3; i++) p.Add(V3.Up);
        p.Inputs.Ptr[2].Move = V3.Forward;
        var snap = new Buf<PlatformerState>(4);
        p.Save(ref snap);
        Assert.True(p.Restore(snap));
        p.Add(V3.Up);
        p.Add(V3.Up);
        Assert.False(p.Restore(snap));
        Assert.Equal(3, p.Count);
        Assert.Equal(3, p.Inputs.Length);
        Assert.Equal(V3.Forward, p.Inputs.Ptr[2].Move);
        Assert.True(p.Restore(snap));
        p.Add(V3.Up);
        p.Remove(0);
        p.Inputs.Length = 2;
        Assert.False(p.Restore(snap));
        Assert.Equal(3, p.Inputs.Length);
        Assert.Equal(default, p.Inputs.Ptr[2].Move);
        Assert.Equal(p.Count, p.Rules(default).Count);
        snap.Dispose();
        p.Dispose();
    }
}
