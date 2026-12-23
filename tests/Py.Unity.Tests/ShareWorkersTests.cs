using Py.Character;
using Py.Unity;
using Unity.Jobs;
using Unity.Mathematics;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class ShareWorkersTests
{
    const float Dt = 1f / 60f;

    static World Pile(int count)
    {
        var w = World.Create(count + 16);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        w.AddStatic(w.Shapes.AddBox(V3.Zero, new V3(40f, 1f, 40f), Q.Identity), new Pose(Q.Identity, new V3(0f, -1f, 0f)), Filter.Default);
        for (int i = 0; i < count; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(i % 12 - 6f, 0.5f + i / 144 * 0.7f, i / 12 % 12 - 6f)), 1f, Filter.Default);
        return w;
    }

    [Theory]
    [InlineData(0, 2)]
    [InlineData(0, 3)]
    [InlineData(5, 4)]
    [InlineData(5, 0)]
    [InlineData(1, 6)]
    [InlineData(-1, 0)]
    [InlineData(-3, 0)]
    public void HelpersThatLeaveKeepTheBits(int team, int idleSpins)
    {
        var expected = Pile(600);
        var w = Pile(600);
        int saved = StepHelpers.IdleSpins;
        try
        {
            StepHelpers.IdleSpins = idleSpins;
            for (int t = 0; t < 40; t++)
            {
                expected.Step();
                if ((t & 1) == 0) PyJobs.ScheduleStep(&w, team).Complete();
                else w.Step(PyJobs.Team(team, 4));
                Assert.Equal(expected.Digest(), w.Digest());
            }
        }
        finally
        {
            StepHelpers.IdleSpins = saved;
            expected.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void IdleSpinsDefaultsAndNeverLeave()
    {
        int saved = StepHelpers.IdleSpins;
        try
        {
            StepHelpers.IdleSpins = 0;
            Assert.Equal(0, StepHelpers.IdleSpins);
            StepHelpers.IdleSpins = 77;
            Assert.Equal(77, StepHelpers.IdleSpins);
            StepHelpers.IdleSpins = -5;
            Assert.Equal(-1, StepHelpers.IdleSpins);
            StepHelpers.IdleSpins = int.MaxValue;
            Assert.Equal(int.MaxValue - 1, StepHelpers.IdleSpins);
        }
        finally
        {
            StepHelpers.IdleSpins = saved;
        }
    }

    [Theory]
    [InlineData(0, 5, 4)]
    [InlineData(0, 1, 1)]
    [InlineData(0, 0, 1)]
    [InlineData(-2, 5, 3)]
    [InlineData(-5, 5, 1)]
    [InlineData(int.MinValue, 5, 1)]
    [InlineData(3, 5, 3)]
    [InlineData(8, 5, 8)]
    [InlineData(1000, 5, World.MaxWorkers)]
    [InlineData(0, 200, World.MaxWorkers)]
    public void TeamLeavesJobWorkersFree(int workers, int jobWorkers, int expected) => Assert.Equal(expected, PyJobs.Team(workers, jobWorkers));

    [Theory]
    [InlineData(1, 1000, 16, 1)]
    [InlineData(2, 1000, 16, 8)]
    [InlineData(4, 300, 16, 16)]
    [InlineData(4, 100, 16, 6)]
    [InlineData(4, 40, 16, 4)]
    [InlineData(3, 10, 4, 3)]
    public void PiecesOutnumberWorkers(int workers, int count, int grain, int expected) => Assert.Equal(expected, PyBodies.PiecesFor(workers, count, grain));

    sealed class Crowd : IDisposable
    {
        public readonly World* W;
        public readonly PyCharacterHost* Host;
        public readonly int[] Bodies;
        readonly PyCharacterControl control;

        public Crowd(int count)
        {
            W = (World*)PyMemory.Alloc(sizeof(World), 64);
            *W = World.Create(count + 64);
            Host = (PyCharacterHost*)PyMemory.Alloc(sizeof(PyCharacterHost), 64);
            *Host = PyCharacterHost.Create();
            Bodies = new int[count];
            W->FixedDelta = Dt;
            W->AddStatic(W->Shapes.AddBox(V3.Zero, new V3(40f, 0.5f, 40f), Q.Identity), new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
            int crate = W->Shapes.AddBox(V3.Zero, new V3(0.4f, 0.4f, 0.4f), Q.Identity);
            for (int i = 0; i < 24; i++) W->AddDynamic(crate, new Pose(Q.Identity, new V3(i % 6 * 3f - 7f, 0.4f, i / 6 * 3f - 4f)), 2f, Filter.Default);
            var asset = UnityEngine.ScriptableObject.CreateInstance<PyCharacterAsset>();
            var definition = asset.ToDefinition();
            control = asset.ToControl();
            int side = (int)MathF.Ceiling(MathF.Sqrt(count));
            for (int i = 0; i < count; i++)
                Bodies[i] = Host->Add(ref *W, definition, new Pose(Q.Identity, new V3(i % side * 1.3f - side * 0.65f, 0.05f, i / side * 1.3f - side * 0.65f)));
            W->UpdateBroadphase();
        }

        public void Inputs(int tick)
        {
            Host->BeginInputs();
            for (int i = 0; i < Bodies.Length; i++)
            {
                uint h = (uint)i * 0x9e3779b9u ^ (uint)(tick / 20) * 0x85ebca6bu;
                h ^= h >> 15;
                h *= 0x2c1b3c6du;
                h ^= h >> 12;
                float a = (h & 0xffff) * (M.Pi * 2f / 65536f);
                M.SinCos(a, out float sn, out float cs);
                Host->SetInput(Bodies[i], new PyCharacterInput { Move = new float3(sn, 0f, cs), Jump = tick % 30 == 0 && (h >> 20 & 7) == 0 }, control);
            }
        }

        public void Dispose()
        {
            Host->Dispose();
            PyMemory.Free(Host);
            W->Dispose();
            PyMemory.Free(W);
        }
    }

    [Theory]
    [InlineData(4)]
    [InlineData(7)]
    [InlineData(16)]
    public void CharacterPiecesInAnyOrderGiveTheSameBits(int pieces)
    {
        using var one = new Crowd(150);
        using var split = new Crowd(150);
        var contexts = (CharacterContext*)PyMemory.Alloc(pieces * sizeof(CharacterContext), 64);
        for (int i = 0; i < pieces; i++) contexts[i] = CharacterContext.Create(0, i);
        var order = new int[pieces];
        var rng = new Random(pieces);
        try
        {
            for (int t = 0; t < 90; t++)
            {
                one.Inputs(t);
                one.Host->Tick(ref *one.W, Dt);
                one.W->Step();
                split.Inputs(t);
                split.Host->Characters.BeginTick(*split.W);
                for (int i = 0; i < pieces; i++) order[i] = i;
                rng.Shuffle(order);
                Parallel.ForEach(order, new ParallelOptions { MaxDegreeOfParallelism = 3 }, k =>
                {
                    long count = split.Host->Count;
                    int start = (int)(k * count / pieces), end = (int)((k + 1) * count / pieces);
                    split.Host->Advance(ref *split.W, ref contexts[k], start, end, Dt);
                });
                split.Host->Finish(ref *split.W, contexts, pieces);
                split.W->Step();
                Assert.Equal(one.W->Digest(), split.W->Digest());
                for (int i = 0; i < one.Bodies.Length; i++)
                {
                    var a = one.Host->StateOf(one.Bodies[i]);
                    var b = split.Host->StateOf(split.Bodies[i]);
                    Assert.Equal(BitConverter.SingleToInt32Bits(a.Velocity.x), BitConverter.SingleToInt32Bits(b.Velocity.x));
                    Assert.Equal(BitConverter.SingleToInt32Bits(a.Velocity.y), BitConverter.SingleToInt32Bits(b.Velocity.y));
                    Assert.Equal(BitConverter.SingleToInt32Bits(a.Velocity.z), BitConverter.SingleToInt32Bits(b.Velocity.z));
                }
            }
        }
        finally
        {
            for (int i = 0; i < pieces; i++) contexts[i].Dispose();
            PyMemory.Free(contexts);
        }
    }
}
