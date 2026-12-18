using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class SolverStageBench
    {
        [Params(256, 4096)]
        public int Count;

        World w;
        SolverBody* solver;
        BodyState* states;
        BodyDelta* deltas;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(Count - 1, false);
            for (int i = 0; i < 30; i++) w.Step();
            solver = Data.Alloc<SolverBody>(Count);
            states = Data.Alloc<BodyState>(Count);
            deltas = Data.Alloc<BodyDelta>(Count);
            System.Runtime.InteropServices.NativeMemory.Clear(deltas, (nuint)(Count * sizeof(BodyDelta)));
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < Count; i++)
            {
                ref var b = ref w.Bodies.Ptr[i];
                ref var m = ref w.Motions.Ptr[i];
                bool moves = b.IsDynamic;
                solver[i] = new SolverBody
                {
                    InvMass = m.InvMass,
                    Com = b.Pose.Apply(m.CenterOfMass.pos),
                    Rot = b.Pose.rot,
                    Rot0 = b.Pose.rot,
                    InertiaRot = b.Pose.rot * m.CenterOfMass.rot,
                    InvLocal = m.InvInertia,
                    Gravity = moves ? 1f : 0f,
                    Body = i,
                    Moves = moves ? (byte)1 : (byte)0
                };
                states[i] = new BodyState { V = Data.Vector(ref s, 0.01f), InvMass = m.InvMass, W = Data.Vector(ref s, 0.01f) };
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            Data.Free(solver);
            Data.Free(states);
            Data.Free(deltas);
        }

        [Benchmark]
        public float SleepSpeed()
        {
            float s = 0f;
            for (int i = 0; i < Count; i++) s += StepKernels.SleepSpeed(w.Motions.Ptr[i]);
            return s;
        }

        [Benchmark]
        public int Collides()
        {
            int s = 0;
            for (int i = 1; i < Count; i++) s += StepKernels.Collides(w.Bodies.Ptr, w.Materials.Ptr, i, (i * 7) % Count, true) ? 1 : 0;
            return s;
        }

        [Benchmark]
        public void Gravity() => StepKernels.Gravity(solver, states, new V3(0f, -9.81f, 0f), 1e-6f, 0, Count);

        [Benchmark]
        public void Integrate() => StepKernels.Integrate(solver, states, deltas, 1e-6f, 0, Count, true);

        [Benchmark]
        public void WriteBack() => StepKernels.WriteBack(w.Bodies.Ptr, w.Motions.Ptr, solver, states, 0, Count);
    }
}
