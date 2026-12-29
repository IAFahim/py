using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class UtilityTests
{
    [Theory]
    [InlineData(1f)]
    [InlineData(-1f)]
    public void UpPriorityUsesAPerpendicularFallbackWhenWorldForwardIsTheRequestedUp(float side)
    {
        var up = V3.Forward * side;
        foreach (float facing in new[] { -1f, 1f })
        {
            var q = CharacterMath.CreateRotationWithUpPriority(up, up * facing);
            Near.Eq(q * V3.Up, up, 1e-5f);
            Near.Eq(q * V3.Forward, V3.Right, 1e-5f);
            Near.Eq(M.Cross(q * V3.Right, q * V3.Up), q * V3.Forward, 1e-5f);
        }
        var rotation = Q.Identity;
        CharacterControl.SlerpCharacterUpTowardsDirection(ref rotation, 1f, up, 1e9f);
        Near.Eq(rotation * V3.Up, up, 1e-5f);
        var orbit = OrbitCameras.Rotation(up, V3.Forward, 0f, 0f);
        Near.Eq(orbit * V3.Up, up, 1e-5f);
        var conventional = CharacterMath.CreateRotationWithUpPriority(V3.Up, V3.Up);
        Near.Eq(conventional * V3.Up, V3.Up, 1e-5f);
        Near.Eq(conventional * V3.Forward, V3.Forward, 1e-5f);
    }


    [Theory]
    [InlineData(1f, 0f, 1f)]
    [InlineData(0.0001f, 0f, 1f)]
    [InlineData(0f, 0f, 2f)]
    [InlineData(-1f, 0f, -1f)]
    public void DegenerateUpPriorityPreservesThePreviousResultAwayFromTheExactUnitForwardAxis(float x, float y, float z)
    {
        var up = new V3(x, y, z);
        foreach (float facing in new[] { 1f, -1f })
        {
            var forward = up * facing;
            Assert.True(MathF.Abs(M.Dot(forward, up)) >= 1f);
            var expected = CharacterMath.LookRotationSafe(M.ProjectOnPlane(V3.Forward, up), up);
            var actual = CharacterMath.CreateRotationWithUpPriority(up, forward);
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.x), BitConverter.SingleToInt32Bits(actual.x));
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.y), BitConverter.SingleToInt32Bits(actual.y));
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.z), BitConverter.SingleToInt32Bits(actual.z));
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.w), BitConverter.SingleToInt32Bits(actual.w));
        }
    }

    [Fact]
    public void BodyKindQueries()
    {
        using var r = new Rig();
        int s = r.Box(default, Q.Identity, V3.One, Motion3.Static);
        int d = r.Box(new V3(5f, 0f, 0f), Q.Identity, V3.One, Motion3.Dynamic);
        int k = r.Box(new V3(10f, 0f, 0f), Q.Identity, V3.One, Motion3.Kinematic);
        Assert.False(BodyMath.HasVelocityAndMass(r.World, s));
        Assert.True(BodyMath.HasVelocityAndMass(r.World, d));
        Assert.True(BodyMath.HasVelocityAndMass(r.World, k));
        Assert.False(BodyMath.HasVelocityAndMass(r.World, 999));
        Assert.False(BodyMath.HasVelocityAndMass(r.World, -1));
        Assert.False(BodyMath.IsDynamic(r.World, s));
        Assert.True(BodyMath.IsDynamic(r.World, d));
        Assert.False(BodyMath.IsDynamic(r.World, k));
    }

    [Theory]
    [InlineData(0b0000, 0b0000, true)]
    [InlineData(0b0001, 0b0000, true)]
    [InlineData(0b0000, 0b0001, false)]
    [InlineData(0b0101, 0b0100, true)]
    [InlineData(0b0101, 0b0001, true)]
    [InlineData(0b0101, 0b0101, true)]
    [InlineData(0b0101, 0b0110, false)]
    [InlineData(0b0101, 0b0010, false)]
    [InlineData(0b1111, 0b1010, true)]
    [InlineData(0b1000, 0b1001, false)]
    public void HasPhysicsTagIsSuperset(int tags, int tag, bool expected)
    {
        Assert.Equal(expected, BodyMath.HasPhysicsTag((byte)tags, (byte)tag));
    }

    [Fact]
    public void GetBodyComponentsReadsDynamicAndKinematicBodies()
    {
        using var r = new Rig();
        int s = r.Box(default, Q.Identity, V3.One, Motion3.Static);
        int d = r.Box(new V3(5f, 1f, 0f), Rig.Euler(0f, 30f, 0f), V3.One, Motion3.Dynamic, mass: 4f);
        int k = r.Box(new V3(10f, 0f, 0f), Q.Identity, V3.One, Motion3.Kinematic);
        r.Mot(d).Linear = new V3(1f, 2f, 3f);
        r.Mot(d).Angular = new V3(0f, 1f, 0f);
        Assert.False(BodyMath.GetBodyComponents(r.World, 999, out _, out _, out _));
        Assert.False(BodyMath.GetBodyComponents(r.World, s, out _, out _, out _));
        Assert.True(BodyMath.GetBodyComponents(r.World, d, out var xf, out var v, out var m));
        Near.Eq(xf.pos, new V3(5f, 1f, 0f));
        Near.Eq(xf.rot, Rig.Euler(0f, 30f, 0f), 1e-6f);
        Near.Eq(v.Linear, new V3(1f, 2f, 3f));
        Near.Eq(v.Angular, new V3(0f, 1f, 0f));
        Near.Eq(m.InvMass, 0.25f, 1e-6f);
        Assert.True(m.InvInertia.x > 0f);
        Assert.True(BodyMath.GetBodyComponents(r.World, k, out _, out _, out var km));
        Assert.Equal(0f, km.InvMass);
    }

    [Theory]
    [InlineData(CollisionResponse.None, false)]
    [InlineData(CollisionResponse.RaiseTriggerEvents, false)]
    [InlineData(CollisionResponse.Collide, true)]
    [InlineData(CollisionResponse.CollideRaiseEvents, true)]
    public void IsCollidableFollowsResponse(CollisionResponse response, bool expected)
    {
        var m = Material.Default;
        m.Response = response;
        Assert.Equal(expected, BodyMath.IsCollidable(m));
    }

    [Fact]
    public void TriggerMaterialIsIgnoredByGrounding()
    {
        using var r = new Rig();
        var trigger = Material.Default;
        trigger.Response = CollisionResponse.RaiseTriggerEvents;
        ushort mat = r.World.AddMaterial(trigger);
        int shape = r.World.Shapes.AddBox(default, new V3(50f, 0.5f, 50f), Q.Identity);
        r.World.AddStatic(shape, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default, mat);
        r.Sync();
        int c = r.Character(default, Q.Identity);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        Assert.False(r.S(c).IsGrounded);
    }

    static BodyMass Mass(float m) => new BodyMass { Frame = Pose.Identity, InvMass = 1f / m };

    [Theory]
    [InlineData(1f, 1f, 10f)]
    [InlineData(1f, 2f, 13.333333f)]
    public void SolveCollisionImpulsesHeadOn(float massA, float massB, float expected)
    {
        var va = new BodyVelocity { Linear = new V3(-10f, 0f, 0f) };
        var vb = new BodyVelocity { Linear = new V3(10f, 0f, 0f) };
        var xa = new Pose(Q.Identity, new V3(1f, 0f, 0f));
        var xb = new Pose(Q.Identity, new V3(-1f, 0f, 0f));
        BodyMath.SolveCollisionImpulses(va, vb, Mass(massA), Mass(massB), xa, xb, default, V3.Right, out var onA, out var onB);
        Near.Eq(onA, new V3(expected, 0f, 0f), 1e-4f);
        Near.Eq(onB, -onA, 1e-6f);
    }

    [Fact]
    public void SeparatingBodiesGetNoImpulse()
    {
        var va = new BodyVelocity { Linear = new V3(10f, 0f, 0f) };
        var vb = default(BodyVelocity);
        BodyMath.SolveCollisionImpulses(va, vb, Mass(1f), Mass(1f), new Pose(Q.Identity, V3.Right), Pose.Identity, default, V3.Right, out var onA, out var onB);
        Assert.Equal(default, onA);
        Assert.Equal(default, onB);
    }

    [Fact]
    public void CharacterMassFromPropertiesAndStoredData()
    {
        var m = BodyMass.Character(true, 2f);
        Near.Eq(m.InvMass, 0.5f, 1e-7f);
        Assert.Equal(default, m.InvInertia);
        Assert.Equal(0f, BodyMass.Character(false, 2f).InvMass);
        Assert.Equal(0f, BodyMass.Character(true, 0f).InvMass);

        using var r = new Rig();
        var props = CharacterProperties.Default;
        props.Mass = 4f;
        int c = r.Character(default, Q.Identity, props);
        r.S(c).RelativeVelocity = V3.Right;
        r.BeginFrame();
        ref var st = ref r.System.Stored.Ptr[c];
        Assert.True(st.SimulateDynamicBody);
        Assert.Equal(4f, st.Mass);
        Near.Eq(st.RelativeVelocity, V3.Right);
        Near.Eq(BodyMass.Character(st.SimulateDynamicBody, st.Mass).InvMass, 0.25f, 1e-7f);
    }

    [Fact]
    public void ReverseProjectOnVector()
    {
        Near.Eq(CharacterMath.ReverseProjectOnVector(new V3(1f, 1f, 0f), V3.Up, 10f), new V3(0f, 2f, 0f), 1e-5f);
        Near.Eq(CharacterMath.ReverseProjectOnVector(new V3(1f, 1f, 0f), V3.Up, 1.5f), new V3(0f, 1.5f, 0f), 1e-5f);
    }

    [Fact]
    public void ClampAdditiveVelocityForced()
    {
        var add = new V3(1f, 1f, 0f);
        CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, new V3(1f, 0f, 0f), 1.5f, V3.Up, true);
        Near.Eq(add, new V3(0.5f, 1f, 0f), 1e-5f);
    }

    [Fact]
    public void ClampAdditiveVelocityLetsAirControlSteerButNotSpeedUp()
    {
        var add = new V3(5f, 0f, 0f);
        CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, new V3(12f, 0f, 0f), 10f, V3.Up, false);
        Near.Eq(new V3(12f, 0f, 0f) + add, new V3(12f, 0f, 0f), 1e-4f);
        add = new V3(-5f, 0f, 0f);
        CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, new V3(12f, 0f, 0f), 10f, V3.Up, false);
        Near.Eq(add, new V3(-5f, 0f, 0f), 1e-4f);
        add = new V3(0f, 0f, 5f);
        CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, new V3(10f, 0f, 0f), 10f, V3.Up, false);
        Near.Eq(add, new V3(0f, 0f, 5f), 1e-4f);
    }

    [Fact]
    public void DragHalvesVelocity()
    {
        var v = new V3(1f, 1f, 1f);
        CharacterControl.ApplyDragToVelocity(ref v, 1f, 1f);
        Near.Eq(v, new V3(0.5f, 0.5f, 0.5f), 1e-7f);
    }

    [Fact]
    public void PointDisplacementForQuarterTurn()
    {
        var cur = new Pose(M.AxisAngle(new V3(0f, 0f, 1f), M.Pi * 0.5f), default);
        Near.Eq(CharacterMath.CalculatePointDisplacement(Pose.Identity, cur, new V3(10f, 0f, 0f)), new V3(-10f, 10f, 0f), 1e-4f);
    }

    [Fact]
    public void SharpnessAndExp()
    {
        for (int i = -400; i <= 400; i++)
        {
            float x = i * 0.2f;
            float e = CharacterMath.Exp(x);
            float rel = MathF.Abs(e - MathF.Exp(x)) / MathF.Exp(x);
            Assert.True(rel < 2e-6f, $"exp({x}) = {e}");
        }
        Near.Eq(CharacterMath.GetSharpnessInterpolant(15f, 0.02f), 1f - MathF.Exp(-0.3f), 1e-6f);
        Assert.Equal(1f, CharacterMath.GetSharpnessInterpolant(1e9f, 1f));
    }

    [Fact]
    public void SlopeAngleTowardsDirection()
    {
        var n = Rig.Euler(-20f, 0f, 0f) * V3.Up;
        Near.Eq(CharacterControl.GetSlopeAngleTowardsDirection(true, V3.Forward, n, V3.Up), 20f, 0.01f);
        Near.Eq(CharacterControl.GetSlopeAngleTowardsDirection(true, -V3.Forward, n, V3.Up), -20f, 0.01f);
    }

    [Fact]
    public void AngleAndAxisHelpers()
    {
        Near.Eq(CharacterMath.AngleRadians(V3.Up, V3.Right), M.Pi * 0.5f, 1e-5f);
        Assert.Equal(0f, CharacterMath.AngleRadians(default, V3.Right));
        CharacterMath.GetAxisSystemFromForward(V3.Forward, out var right, out var up);
        Near.Eq(right, V3.Right, 1e-6f);
        Near.Eq(up, V3.Up, 1e-6f);
        CharacterMath.GetAxisSystemFromForward(V3.Up, out right, out up);
        Near.Eq(M.Dot(right, V3.Up), 0f, 1e-6f);
        Near.Eq(M.Length(up), 1f, 1e-5f);
    }

    [Fact]
    public void AngularVelocityIsInTheInertiaFrame()
    {
        var xf = new Pose(M.AxisAngle(V3.Forward, M.Pi * 0.5f), new V3(2f, 0f, 0f));
        var mass = new BodyMass { Frame = new Pose(M.AxisAngle(V3.Up, M.Pi * 0.5f), default), InvMass = 1f, InvInertia = new V3(1f, 2f, 4f) };
        var worldOmega = (xf.rot * mass.Frame.rot) * V3.Right;
        var v = new BodyVelocity { Angular = V3.Right };
        var p = xf.pos + V3.Right;
        Near.Eq(BodyMath.PointVelocity(v, mass, xf, p), M.Cross(worldOmega, V3.Right), 1e-5f);
        var applied = default(BodyVelocity);
        BodyMath.ApplyImpulse(ref applied, mass, xf, V3.Up, p);
        var torqueLocal = M.Conjugate(xf.rot * mass.Frame.rot) * M.Cross(V3.Right, V3.Up);
        Near.Eq(applied.Angular, mass.InvInertia * torqueLocal, 1e-5f);
        Near.Eq(applied.Linear, V3.Up, 1e-6f);
    }
}
