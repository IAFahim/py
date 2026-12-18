using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class QuirkTests
{
    static CharacterStep Airborne(Rig r, out int c)
    {
        c = r.Character(new V3(0f, 50f, 0f), Q.Identity);
        r.BeginFrame();
        r.Init(c);
        return r.Step(c);
    }

    static BasicHit Plane(V3 n) => new BasicHit { Body = 0, Normal = n };

    [Fact]
    public void DuplicatePlanesDoNotStopCreaseSliding()
    {
        using var r = new Rig();
        var s = Airborne(r, out int c);
        var n1 = new V3(-1f, 0f, 0f);
        var n2 = new V3(0f, 0f, -1f);
        r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(n2), false));
        r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(n1), false));
        r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(n1), false));
        var v = new V3(1f, 1f, 1f);
        bool g = false;
        var gh = BasicHit.None;
        CharacterDefaults.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, M.NormalizeSafe(v), StepParams.Default);
        Near.Eq(v, V3.Up, 1e-5f);
    }

    static V3 ProjectInV(bool ceiling)
    {
        using var r = new Rig();
        var s = Airborne(r, out _);
        if (ceiling) r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(-V3.Up), false));
        r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(M.NormalizeSafe(new V3(-1f, 0f, -0.5f))), false));
        r.Context.ProjectionHits.Add(ProjectionHit.Create(Plane(M.NormalizeSafe(new V3(1f, 0f, -0.5f))), false));
        var v = new V3(0f, 0.5f, 1f);
        bool g = false;
        var gh = BasicHit.None;
        CharacterDefaults.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, M.NormalizeSafe(v), StepParams.Default);
        return v;
    }

    [Fact]
    public void CreaseSlidesAndCornerStops()
    {
        var v = ProjectInV(false);
        Near.Eq(v.x, 0f, 1e-5f);
        Near.Eq(v.z, 0f, 1e-5f);
        Assert.True(v.y > 0.1f);
        Assert.Equal(default, ProjectInV(true));
    }

    [Fact]
    public void ZeroVelocityMovementHitDoesNotProduceNaN()
    {
        using var r = new Rig();
        var s = Airborne(r, out int c);
        r.S(c).RelativeVelocity = default;
        var hit = CharacterHit.Create(Plane(V3.Up), false, true, default);
        var dir = V3.Forward;
        float remaining = 1f;
        CharacterDefaults.OnMovementHit(ref r.Rules, ref r.Env, ref s, ref hit, ref dir, ref remaining, V3.Forward, 0f, StepParams.Default);
        Assert.Equal(0f, remaining);
        Assert.False(float.IsNaN(r.S(c).Pose.pos.x + r.S(c).Pose.pos.y + r.S(c).Pose.pos.z));
        Assert.False(float.IsNaN(dir.x + dir.y + dir.z));
    }

    [Fact]
    public void ProjectVelocityOnGroundingWhenReorientedIsUp()
    {
        var v = new V3(-1f, 0f, 0f);
        CharacterMath.ProjectVelocityOnGrounding(ref v, new V3(1f, 0f, 0f), V3.Up);
        Near.Eq(v, new V3(0f, 0.5f, 0f), 1e-5f);

        v = V3.Up;
        CharacterMath.ProjectVelocityOnGrounding(ref v, new V3(1f, 0f, 0f), V3.Up);
        Assert.False(float.IsNaN(v.x) || float.IsNaN(v.y) || float.IsNaN(v.z));

        v = new V3(1e-4f, 1f, 0f);
        CharacterMath.ProjectVelocityOnGrounding(ref v, new V3(-1f, 0f, 0f), V3.Up);
        Assert.False(float.IsNaN(v.x) || float.IsNaN(v.y) || float.IsNaN(v.z));
        Assert.True(M.Length(v) <= 1.0001f);
    }

    [Fact]
    public void ReverseProjectionPerpendicularIsLeftAlone()
    {
        Near.Eq(CharacterMath.ReverseProjectOnVector(new V3(1f, 0f, 0f), V3.Up, 10f), new V3(1f, 0f, 0f), 1e-7f);
    }

    [Fact]
    public void EqualFractionHitsSortByBodyThenSubKey()
    {
        var hits = new Buf<CastHit>(4);
        hits.Add(new CastHit { Fraction = 0.5f, Body = 3, SubKey = 1 });
        hits.Add(new CastHit { Fraction = 0.5f, Body = 1, SubKey = 2 });
        hits.Add(new CastHit { Fraction = 0.25f, Body = 9, SubKey = 0 });
        hits.Add(new CastHit { Fraction = 0.5f, Body = 1, SubKey = 0 });
        CharacterQueries.SortCastHits(ref hits);
        Assert.Equal(9, hits.Ptr[0].Body);
        Assert.Equal((1, 0), (hits.Ptr[1].Body, hits.Ptr[1].SubKey));
        Assert.Equal((1, 2), (hits.Ptr[2].Body, hits.Ptr[2].SubKey));
        Assert.Equal(3, hits.Ptr[3].Body);
        hits.Dispose();
    }

    [Fact]
    public void OverlapIsResolvedByDecollision()
    {
        using var r = new Rig();
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(100f, 1f, 100f), Motion3.Static);
        int c = r.Character(new V3(0f, -0.3f, 0f), Q.Identity);
        for (int i = 0; i < 3; i++) r.Tick(ref r.Rules);
        Assert.True(r.S(c).IsGrounded);
        Near.Eq(r.S(c).Pose.pos.y, CharacterConstants.CollisionOffset, 0.002f);
    }

    [Fact]
    public void MaxIterationsKillsVelocityInsteadOfTunnelling()
    {
        using var r = new Rig();
        var props = CharacterProperties.Default;
        props.MaxContinuousCollisionsIterations = 1;
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(100f, 1f, 100f), Motion3.Static);
        r.Box(new V3(0f, 1f, 3f), Q.Identity, new V3(10f, 4f, 1f), Motion3.Static);
        int c = r.Character(default, Q.Identity, props);
        r.BeginFrame();
        r.Init(c);
        r.Ground(c);
        r.S(c).RelativeVelocity = V3.Forward * 1000f;
        r.Move(c);
        Assert.True(r.S(c).Pose.pos.z < 2.5f);
        Assert.Equal(default, r.S(c).RelativeVelocity);
    }
}
