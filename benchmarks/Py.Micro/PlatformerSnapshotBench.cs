using System;
using BenchmarkDotNet.Attributes;
using Py.Character;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class CapsuleBench
{
    World world;
    CharacterSystem system;
    int body;
    int low;

    [GlobalSetup]
    public void Setup()
    {
        world = World.Create(4);
        system = CharacterSystem.Create(1);
        int tall = world.Shapes.AddCapsule(V3.Up * 0.5f, V3.Up * 1.5f, 0.5f);
        low = world.Shapes.AddCapsule(V3.Up * 0.6f, V3.Up * 0.7f, 0.6f);
        int floor = world.Shapes.AddBox(default, new V3(10f, 0.5f, 10f), Q.Identity);
        world.AddStatic(floor, new Pose(Q.Identity, -V3.Up * 0.5f), Filter.Default);
        int index = system.Add(ref world, tall, Pose.Identity, Filter.Default, CharacterProperties.Default);
        body = system.Bodies[index];
        world.UpdateBroadphase();
        if (!SwapAndClear()) throw new InvalidOperationException();
    }

    [Benchmark]
    public int Standing() => system.StandShapeOf(0);

    [Benchmark]
    public bool Configured() => system.HasCapsuleSelections;

    [Benchmark]
    public int Applied() => system.CapsuleOverride(body);

    [Benchmark]
    public ulong SelectionHash() => system.CapsuleDigest();

    [Benchmark]
    public int Stance() => system.ResolveStance(0, system.StandShapeOf(0));

    [Benchmark]
    public bool ClearIdle() => system.TrySetCapsule(ref world, body, -1);

    [Benchmark]
    public bool SwapAndClear() => system.TrySetCapsule(ref world, body, low) && system.TrySetCapsule(ref world, body, -1);

    [GlobalCleanup]
    public void Cleanup()
    {
        system.Dispose();
        world.Dispose();
    }
}

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class PlatformerSnapshotBench
{
    const int Actors = 4096;
    const int Platforms = 32;
    World world;
    CharacterSystem system;
    PlatformerSystem controller;
    Buf<V3> anchors;
    Buf<RopeAnchor> attached;
    CharacterSnapshot fixedCharacters;
    Buf<PlatformerState> fixedControls;
    PlatformerSnapshot snapshot;

    [GlobalSetup]
    public void Setup()
    {
        world = World.Create(Actors + Platforms);
        system = CharacterSystem.Create(Actors);
        controller = PlatformerSystem.Create(Actors);
        int deck = world.Shapes.AddBox(default, new V3(8f, 0.5f, 8f), Q.Identity);
        int capsule = world.Shapes.AddCapsule(V3.Up * 0.5f, V3.Up * 1.5f, 0.5f);
        for (int i = 0; i < Platforms; i++)
        {
            var pose = new Pose(Q.Identity, new V3(i * 20f, -0.5f, 0f));
            int id = world.AddKinematic(deck, pose, Filter.Default);
            system.AddPlatform(world, id);
            anchors.Add(pose.pos + V3.Up * 6f);
            attached.Add(new RopeAnchor { Body = id, Point = V3.Up * 8f });
        }
        for (int i = 0; i < Actors; i++)
        {
            int platform = i % Platforms;
            var offset = new V3(i / Platforms % 16 - 7.5f, 0.51f, i / (Platforms * 16) - 3.5f);
            var pose = new Pose(Q.Identity, world.Bodies[platform].Pose.pos + offset);
            system.Add(ref world, capsule, pose, Filter.Default, CharacterProperties.Default);
            controller.Add(V3.Up);
            system.States[i].Parent = platform;
            system.States[i].IsGrounded = true;
            system.States[i].GroundHit.Body = platform;
            system.StatefulCounts[i] = 1;
            system.StatefulAt(i, 0).Hit.Hit.Body = platform;
            system.StatefulAt(i, 0).State = HitState.Stay;
        }
        fixedCharacters = new CharacterSnapshot(packStatefulHits: true);
        FixedSave();
        if (!Save() || !Restore()) throw new InvalidOperationException();
    }

    [Benchmark]
    public void FixedSave()
    {
        system.Save(ref fixedCharacters);
        controller.Save(ref fixedControls);
    }

    [Benchmark]
    public bool FixedRestore()
    {
        system.Restore(fixedCharacters);
        return controller.Restore(fixedControls);
    }

    [Benchmark]
    public bool Save() => snapshot.TrySave(world, ref system, controller, anchors, attached);

    [Benchmark]
    public bool Restore() => snapshot.TryRestore(world, ref system, ref controller, ref anchors, ref attached);

    [Benchmark]
    public bool SaveAndDispose()
    {
        var fresh = new PlatformerSnapshot();
        bool saved = fresh.TrySave(world, ref system, controller, anchors, attached);
        fresh.Dispose();
        return saved;
    }

    [GlobalCleanup]
    public void Cleanup()
    {
        snapshot.Dispose();
        fixedControls.Dispose();
        fixedCharacters.Dispose();
        attached.Dispose();
        anchors.Dispose();
        controller.Dispose();
        system.Dispose();
        world.Dispose();
    }
}
