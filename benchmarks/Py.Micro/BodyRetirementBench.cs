using BenchmarkDotNet.Attributes;
using Py.Character;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class BodyRetirementBench
{
    const int Actors = 4096;
    const int Retired = 16;
    readonly byte[] mask = new byte[Retired];
    CharacterSystem characters;
    PlatformerSystem controller;
    Buf<RopeAnchor> anchors;

    [GlobalSetup]
    public void Setup()
    {
        characters = CharacterSystem.Create(Actors);
        controller = PlatformerSystem.Create(Actors);
        anchors = new Buf<RopeAnchor>(2 * Retired);
        for (int i = 0; i < Actors; i++)
        {
            characters.Attach(i + 2 * Retired, Pose.Identity, default, CharacterProperties.Default);
            controller.Add(V3.Up);
        }
        for (int i = 0; i < Retired; i++) mask[i] = 1;
    }

    [IterationSetup]
    public void Prepare()
    {
        anchors.Clear();
        for (int i = 0; i < 2 * Retired; i++)
        {
            characters.AddPlatform(i, Pose.Identity);
            anchors.Add(new RopeAnchor { Body = i });
        }
        for (int i = 0; i < Actors; i++)
        {
            int body = i % (2 * Retired);
            if (i < Actors / 2)
            {
                characters.States[i].Parent = body;
                characters.States[i].GroundHit.Body = body;
                characters.StatefulCounts[i] = 1;
                characters.StatefulAt(i, 0).Hit.Hit.Body = body;
            }
            else
            {
                controller.States[i].AnchorBody = body;
                controller.States[i].Flags = PlatformerFlags.Anchored;
                controller.States[i].Mode = PlatformerMode.Rope;
            }
        }
    }

    [Benchmark]
    public void SinglePlatform() => characters.ReleaseBodyReferences(0);

    [Benchmark]
    public void PlatformMask() => characters.ReleaseBodyReferences(mask);

    [Benchmark]
    public void SingleLedge() => controller.ReleaseBodyReferences(ref characters, 0);

    [Benchmark(Baseline = true)]
    public void RepeatedPlatformsAndRopes()
    {
        for (int id = 0; id < Retired; id++) controller.ReleaseBodyReferences(ref characters, id, ref anchors);
    }

    [Benchmark]
    public void PlatformAndRopeMask() => controller.ReleaseBodyReferences(ref characters, mask, ref anchors);

    [GlobalCleanup]
    public void Cleanup()
    {
        anchors.Dispose();
        controller.Dispose();
        characters.Dispose();
    }
}
