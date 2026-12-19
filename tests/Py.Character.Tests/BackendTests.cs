using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class BackendTests
{
    const int Characters = 100;
    const int Ticks = 300;

    static ulong RunTown(bool backend, int contexts, int batch, out int grounded, out int parented)
    {
        using var t = new Town(Characters, contexts);
        t.Backend = backend;
        for (int i = 0; i < Ticks; i++) t.Step(batch, null, null);
        grounded = 0;
        parented = 0;
        for (int i = 0; i < t.Count; i++)
        {
            if (t.R.S(i).IsGrounded) grounded++;
            if (t.R.S(i).Parent >= 0) parented++;
        }
        return t.Digest();
    }

    [Fact]
    public void QueriesBackendWithoutWorldPointerMatchesTheWorldPath()
    {
        ulong direct = RunTown(false, 1, 0, out int g0, out int p0);
        ulong wrapped = RunTown(true, 1, 0, out int g1, out int p1);
        Assert.Equal(direct, wrapped);
        Assert.Equal(g0, g1);
        Assert.Equal(p0, p1);
        Assert.True(g1 > Characters / 2);
        Assert.True(p1 > 0);
    }

    [Fact]
    public void QueriesBackendAcrossContextsMatchesTheWorldPath()
    {
        ulong direct = RunTown(false, 1, 0, out _, out _);
        ulong wrapped = RunTown(true, 4, 13, out _, out _);
        Assert.Equal(direct, wrapped);
    }

    [Fact]
    public void QueriesBackendWarmTicksAllocateNothing()
    {
        using var t = new Town(Characters, 1);
        t.Backend = true;
        for (int i = 0; i < 60; i++) t.Step();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) t.Step();
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
    }

    [Fact]
    public void PlatformerOnTheQueriesBackendMatchesTheWorldPath()
    {
        ulong direct;
        using (var c = new PlatformerCourse(48, 1))
        {
            for (int i = 0; i < 600; i++) c.Step();
            direct = c.Digest();
        }
        using var b = new PlatformerCourse(48, 1);
        int crouched = 0;
        for (int i = 0; i < 600; i++)
        {
            b.StepBackend();
            for (int k = 0; k < b.Count; k++)
                if (b.S.R.System.Colliders.Ptr[k].Shape == b.S.CrouchShape) crouched++;
        }
        Assert.Equal(direct, b.Digest());
        Assert.True(crouched > 0);
        for (int k = 0; k < b.Count; k++) Assert.Equal(b.S.R.BodyOf(b.S.R.Body(k)).Shape, b.S.R.System.Colliders.Ptr[k].Shape);
    }

    [Fact]
    public void PlatformerOnTheQueriesBackendWarmTicksAllocateNothing()
    {
        using var c = new PlatformerCourse(48, 1);
        for (int i = 0; i < 120; i++) c.StepBackend();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 120; i++) c.StepBackend();
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
    }

    [Fact]
    public void StepForCopiesTheSelfColliderAndMaterials()
    {
        using var r = new Rig();
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(20f, 1f, 20f), Motion3.Static);
        int c = r.Character(new V3(0f, 0.1f, 0f), Q.Identity);
        var s = r.Step(c);
        Assert.Equal(r.Capsule, s.SelfShape);
        Assert.Equal(r.BodyOf(r.Body(c)).Filter, s.SelfFilter);
        Assert.True(s.Materials == r.World.Materials.Ptr);
        Assert.Equal(r.World.Materials.Length, s.MaterialCount);
        Assert.Equal(r.Capsule, r.System.Colliders.Ptr[c].Shape);

        var none = default(Buf<Material>);
        var b = r.System.StepFor(r.Sys, r.Ctx, none, c, Rig.Dt);
        Assert.True(b.World == null);
        Assert.Equal(r.Body(c), b.Self);
        Assert.Equal(r.Capsule, b.SelfShape);
        Assert.Equal(0, b.MaterialCount);
        Assert.True(CharacterDefaults.CanCollideWithHit(ref b, new BasicHit { Material = 3 }));
    }

    [Fact]
    public void BackendAttachRebindAndPlatformsKeepTheirMaps()
    {
        var sys = CharacterSystem.Create(4);
        var collider = new CharacterCollider { Shape = 2, Filter = Filter.Default };
        int a = sys.Attach(40, new Pose(Q.Identity, new V3(1f, 2f, 3f)), collider, CharacterProperties.Default);
        int b = sys.Attach(7, Pose.Identity, collider, CharacterProperties.Default);
        Assert.Equal(0, a);
        Assert.Equal(1, b);
        Assert.Equal(a, sys.CharacterOf(40));
        Assert.Equal(b, sys.CharacterOf(7));
        Assert.Equal(2f, sys.States.Ptr[a].Pose.pos.y);
        Assert.Equal(2, sys.Colliders.Ptr[b].Shape);

        sys.Rebind(a, 90);
        Assert.Equal(90, sys.Bodies.Ptr[a]);
        Assert.Equal(a, sys.CharacterOf(90));
        Assert.Equal(CharacterConstants.None, sys.CharacterOf(40));

        sys.Remove(a);
        Assert.Equal(1, sys.Count);
        Assert.Equal(7, sys.Bodies.Ptr[0]);
        Assert.Equal(0, sys.CharacterOf(7));
        Assert.Equal(CharacterConstants.None, sys.CharacterOf(90));

        sys.AddPlatform(60, new Pose(Q.Identity, new V3(0f, 1f, 0f)));
        Assert.Equal(0, sys.PlatformOf(60));
        using var r = new Rig();
        int lift = r.Box(new V3(0f, 5f, 0f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Kinematic);
        var q = new QueriesCharacterWorld<WrappedWorldQueries>(new WrappedWorldQueries(r.W), &sys);
        sys.AddPlatform(lift, Pose.Identity);
        sys.UpdatePlatforms(ref q);
        var tracked = sys.Tracked(lift);
        Assert.Equal(Pose.Identity, tracked.Previous);
        Assert.Equal(5f, tracked.Current.pos.y);
        Assert.Equal(new V3(0f, 1f, 0f), sys.Tracked(60).Current.pos);
        Assert.Equal(0, q.CharacterOf(7));
        Assert.Equal(CharacterConstants.None, q.CharacterOf(lift));
        sys.Dispose();
    }

    [Fact]
    public void WorldBodyWriterPushesMovesAndReshapes()
    {
        using var r = new Rig();
        int crate = r.Box(new V3(0f, 1f, 0f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Dynamic);
        int wall = r.Box(new V3(5f, 1f, 0f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Static);
        var w = new WorldBodyWriter(r.W);
        w.ApplyImpulse(new DeferredImpulse { Body = crate, LinearVelocityChange = new V3(1f, 0f, 0f), AngularVelocityChange = new V3(0f, 2f, 0f), Displacement = new V3(0f, 0.5f, 0f) });
        Assert.Equal(1f, r.Mot(crate).Linear.x);
        Assert.Equal(2f, r.Mot(crate).Angular.y);
        Assert.Equal(1.5f, r.BodyOf(crate).Pose.pos.y);
        w.ApplyImpulse(new DeferredImpulse { Body = wall, LinearVelocityChange = new V3(1f, 0f, 0f) });
        Assert.Equal(0f, r.Mot(wall).Linear.x);
        w.SetPose(wall, new Pose(Q.Identity, new V3(6f, 1f, 0f)));
        Assert.Equal(6f, r.BodyOf(wall).Pose.pos.x);
        w.SetShape(wall, r.Capsule);
        Assert.Equal(r.Capsule, r.BodyOf(wall).Shape);
    }

    [Fact]
    public void BackendTickPushesACrateLikeTheWorldTick()
    {
        ulong a = Push(false, out float va);
        ulong b = Push(true, out float vb);
        Assert.Equal(a, b);
        Assert.True(va > 0f);
        Assert.Equal(va, vb);
    }

    static ulong Push(bool backend, out float crateSpeed)
    {
        using var r = new Rig();
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(40f, 1f, 40f), Motion3.Static);
        int crate = r.Box(new V3(1.6f, 0.5f, 0f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Dynamic, mass: 1f);
        var props = CharacterProperties.Default;
        props.SimulateDynamicBody = true;
        props.Mass = 80f;
        int c = r.Character(new V3(0f, 0.05f, 0f), Q.Identity, props);
        var rules = new PushRules { Base = DefaultRules.Create(), Push = new V3(4f, 0f, 0f) };
        var env = new QueriesCharacterWorld<WrappedWorldQueries>(new WrappedWorldQueries(r.W), r.Sys);
        var writer = new WorldBodyWriter(r.W);
        for (int i = 0; i < 60; i++)
        {
            r.PhysicsStep();
            if (backend) r.System.Tick(ref rules, ref env, ref writer, ref r.Context, r.World.Materials, Rig.Dt);
            else r.System.Tick(ref r.World, ref rules, ref r.Context, Rig.Dt);
            r.World.UpdateBroadphase();
        }
        crateSpeed = M.Length(r.Mot(crate).Linear) + r.BodyOf(crate).Pose.pos.x - 1.6f;
        ulong h = 14695981039346656037UL;
        h = (h ^ (ulong)BitConverter.SingleToInt32Bits(r.S(c).Pose.pos.x)) * 1099511628211UL;
        h = (h ^ (ulong)BitConverter.SingleToInt32Bits(r.BodyOf(crate).Pose.pos.x)) * 1099511628211UL;
        h = (h ^ (ulong)BitConverter.SingleToInt32Bits(r.Mot(crate).Linear.x)) * 1099511628211UL;
        return h;
    }

    struct PushRules : ICharacterRules
    {
        public DefaultRules Base;
        public V3 Push;

        public readonly StepParams Steps => Base.StepAndSlope;
        public void UpdateGroundingUp(ref CharacterStep s) => Base.UpdateGroundingUp(ref s);
        public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => Base.CanCollideWithHit(ref s, hit);
        public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld => CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, Base.StepAndSlope);
        public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld => CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, Base.StepAndSlope);
        public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
        public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) => Base.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection);
        public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            var up = b.GroundingUp;
            b.RelativeVelocity = Push + up * M.Dot(b.RelativeVelocity, up);
            if (!b.IsGrounded) b.RelativeVelocity += Base.GravityVector * s.Dt;
        }
        public readonly V3 Gravity(ref CharacterStep s) => Base.GravityVector;
    }
}
