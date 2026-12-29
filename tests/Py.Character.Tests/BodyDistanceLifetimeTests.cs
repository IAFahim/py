using Xunit;

namespace Py.Character.Tests;

public enum BodyDistanceMotion { Static, Kinematic, Dynamic }

public sealed class BodyDistanceLifetimeTests
{
    [Theory]
    [InlineData(BodyDistanceMotion.Static, false)]
    [InlineData(BodyDistanceMotion.Static, true)]
    [InlineData(BodyDistanceMotion.Kinematic, false)]
    [InlineData(BodyDistanceMotion.Kinematic, true)]
    [InlineData(BodyDistanceMotion.Dynamic, false)]
    [InlineData(BodyDistanceMotion.Dynamic, true)]
    public void RetiredTargetIsAbsent(BodyDistanceMotion motion, bool generic)
    {
        using var scene = new BodyDistanceScene(motion);
        int target = scene.Target;
        Assert.True(scene.WorldSees(target));
        scene.Retire(target);

        Assert.False(scene.HasPose(target, generic));
        Assert.False(scene.WorldSees(target));
        Assert.True(scene.WorldSees(scene.Neighbor));
        bool found = scene.Read(target, generic, out float distance, out V3 normal);
        Assert.False(found, "Retired body distance reported a hit");
        Assert.Equal(0f, distance);
        Assert.Equal(V3.Zero, normal);
    }

    [Theory]
    [InlineData(BodyDistanceMotion.Static, false)]
    [InlineData(BodyDistanceMotion.Static, true)]
    [InlineData(BodyDistanceMotion.Kinematic, false)]
    [InlineData(BodyDistanceMotion.Kinematic, true)]
    [InlineData(BodyDistanceMotion.Dynamic, false)]
    [InlineData(BodyDistanceMotion.Dynamic, true)]
    public void ReusedSlotReportsOnlyTheCurrentCollider(BodyDistanceMotion motion, bool generic)
    {
        using var scene = new BodyDistanceScene(motion);
        int target = scene.Target;
        Assert.True(scene.Read(target, generic, out float distance, out V3 normal));
        Assert.Equal(0.25f, distance);
        Assert.Equal(-V3.Right, normal);
        scene.Retire(target);

        int far = scene.AddReplacement(V3.Right * 4.25f);
        Assert.Equal(target, far);
        Assert.True(scene.HasPose(far, generic));
        Assert.False(scene.Read(far, generic, out distance, out normal));
        Assert.Equal(3.5f, distance);
        Assert.Equal(-V3.Right, normal);
        scene.Retire(far);

        int near = scene.AddReplacement(V3.Right * 0.25f + V3.Up);
        Assert.Equal(target, near);
        Assert.True(scene.HasPose(near, generic));
        Assert.True(scene.WorldSees(near));
        Assert.True(scene.Read(near, generic, out distance, out normal));
        Assert.Equal(0.5f, distance);
        Assert.Equal(-V3.Up, normal);

        Assert.True(scene.Read(scene.Neighbor, generic, out distance, out normal));
        Assert.Equal(0.25f, distance);
        Assert.Equal(V3.Right, normal);
    }
}

internal sealed unsafe class BodyDistanceScene : IDisposable
{
    internal const float MaxDistance = 1f;

    World world = World.Create(16);
    CharacterSystem system = CharacterSystem.Create(4);
    CharacterContext context = CharacterContext.Create(4);
    readonly BodyDistanceMotion motion;
    readonly int character;
    readonly int selfShape;
    readonly Pose selfPose = new Pose(Q.Identity, V3.Right * 0.25f);

    internal readonly int Target;
    internal readonly int Neighbor;

    internal BodyDistanceScene(BodyDistanceMotion motion)
    {
        this.motion = motion;
        int targetShape = world.Shapes.AddSphere(default, 0.5f);
        selfShape = world.Shapes.AddSphere(default, 0.25f);
        character = system.Add(ref world, selfShape, selfPose, Filter.Default, CharacterProperties.Default);
        Target = AddBody(targetShape, V3.Right * 1.25f);
        Neighbor = world.AddStatic(targetShape, new Pose(Q.Identity, V3.Right * -0.75f), Filter.Default);
        Refresh();
    }

    int AddBody(int shape, V3 position)
    {
        var pose = new Pose(Q.Identity, position);
        return motion switch
        {
            BodyDistanceMotion.Static => world.AddStatic(shape, pose, Filter.Default),
            BodyDistanceMotion.Kinematic => world.AddKinematic(shape, pose, Filter.Default),
            _ => world.AddDynamic(shape, pose, 1f, Filter.Default)
        };
    }

    void Refresh()
    {
        system.EnsureMaps(world);
        world.UpdateBroadphase();
    }

    internal int AddReplacement(V3 position)
    {
        int body = AddBody(selfShape, position);
        Refresh();
        return body;
    }

    internal void Retire(int body)
    {
        system.ReleaseBodyReferences(body);
        world.Remove(body);
        Refresh();
    }

    internal bool HasPose(int body, bool generic)
    {
        fixed (World* w = &world)
        fixed (CharacterSystem* s = &system)
        {
            if (generic) return new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(w)).BodyPose(body, out _);
            return new PyCharacterWorld(w, s).BodyPose(body, out _);
        }
    }

    internal bool WorldSees(int body)
    {
        using var hits = new Buf<DistanceHit>(8);
        var collector = new AllCollector<DistanceHit>(MaxDistance, hits);
        world.Distance(new DistanceInput(selfShape, selfPose, MaxDistance, Filter.Default, system.Bodies.Ptr[character]), ref collector);
        foreach (var hit in collector.Hits.AsSpan())
            if (hit.Body == body) return true;
        return false;
    }

    internal bool Read(int body, bool generic, out float distance, out V3 normal)
    {
        fixed (World* w = &world)
        fixed (CharacterSystem* s = &system)
        fixed (CharacterContext* c = &context)
        {
            return ReadBody(w, s, c, character, body, generic, out distance, out normal);
        }
    }

    internal static bool ReadBody(World* w, CharacterSystem* s, CharacterContext* c, int character, int body, bool generic, out float distance, out V3 normal)
    {
        var step = s->StepFor(w, s, c, character, 1f / 60f);
        if (generic) return new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(w)).BodyDistance(ref step, body, out distance, out normal);
        return new PyCharacterWorld(w, s).BodyDistance(ref step, body, out distance, out normal);
    }

    public void Dispose()
    {
        context.Dispose();
        system.Dispose();
        world.Dispose();
    }
}
