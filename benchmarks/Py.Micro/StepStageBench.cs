using System;
using System.Reflection;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class StepStageBench
    {
        [Params(1024, 8192)]
        public int Count;

        World w;
        StepShared* s;
        DynamicsScratch dyn;
        int keyCount;
        int infoCount;
        Buf<ulong> keys;
        Buf<int> candidates;
        Buf<Manifold> manifolds;
        Buf<PairInfo> infos;
        Buf<V3> scratch;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(Count - 1, false);
            for (int i = 0; i < 20; i++) w.Step();
            dyn = (DynamicsScratch)typeof(World).GetField("dyn", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(w)!;
            s = dyn.Shared;
            keyCount = dyn.PairKeys.Length;
            infoCount = dyn.PairInfos.Length;
            if (keyCount == 0 || infoCount == 0 || s->ColorStart[World.MaxColors + 1] < 16) throw new InvalidOperationException("the pile has no contacts to time");
            keys = new Buf<ulong>(keyCount * 2);
            candidates = new Buf<int>(256);
            manifolds = new Buf<Manifold>(infoCount * 2);
            infos = new Buf<PairInfo>(infoCount * 2);
            scratch = new Buf<V3>(256);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            keys.Dispose();
            candidates.Dispose();
            manifolds.Dispose();
            infos.Dispose();
            scratch.Dispose();
            w.Dispose();
        }

        [Benchmark]
        public bool Pairs()
        {
            keys.Clear();
            return StepKernels.Pairs(s->Pairs, 0, s->Count, ref keys, ref candidates);
        }

        [Benchmark(OperationsPerInvoke = 256)]
        public int PairsForOne()
        {
            keys.Clear();
            int n = s->Count;
            for (int k = 0; k < 256; k++) StepKernels.PairsFor(s->Pairs, 1 + k * 7 % (n - 1), false, false, ref keys, ref candidates);
            return keys.Length;
        }

        [Benchmark]
        public int Narrow()
        {
            manifolds.Clear();
            infos.Clear();
            StepKernels.Narrow(s->Narrow, 0, keyCount, ref manifolds, ref infos, ref scratch);
            return manifolds.Length;
        }

        [Benchmark]
        public int Prepare() => StepKernels.Prepare(s->Prepare, 0, infoCount, out _, out _);

        [Benchmark]
        public void WarmStartBlocks()
        {
            var start = s->ColorStart;
            for (int c = 0; c < s->ColorCount; c++) ContactSolver.WarmStartBlocks(s->Blocks, s->Impulses, start[c], start[c + 1], s->States, s->Track);
        }

        [Benchmark]
        public void SolveBlocks()
        {
            var start = s->ColorStart;
            for (int c = 0; c < s->ColorCount; c++) ContactSolver.SolveBlocks(s->Blocks, s->Impulses, start[c], start[c + 1], s->States, s->Soft, true, s->Track);
        }

        [Benchmark]
        public void WarmStartLanes()
        {
            var start = s->ColorStart;
            for (int c = 0; c < s->ColorCount; c++) ContactSolver.WarmStartLanes(s->Blocks + start[c], s->Impulses + start[c], 0, s->ColorLanes[c], s->States, s->Track);
        }

        [Benchmark]
        public void SolveLanes()
        {
            var start = s->ColorStart;
            for (int c = 0; c < s->ColorCount; c++) ContactSolver.SolveLanes(s->Blocks + start[c], s->Impulses + start[c], 0, s->ColorLanes[c], s->States, s->Soft, true, s->Track);
        }

        [Benchmark(OperationsPerInvoke = 64)]
        public void WarmStartLane()
        {
            for (int l = 0; l < 64; l++) ContactSolver.WarmStartLane(s->Blocks + (l >> 2), s->Impulses + (l >> 2), l & 3, s->States, s->Track);
        }

        [Benchmark(OperationsPerInvoke = 64)]
        public void SolveLane()
        {
            for (int l = 0; l < 64; l++) ContactSolver.SolveLane(s->Blocks + (l >> 2), s->Impulses + (l >> 2), l & 3, s->States, s->Soft, true, s->Track);
        }

        [Benchmark(OperationsPerInvoke = 64)]
        public void RestitutionLane()
        {
            for (int l = 0; l < 64; l++) ContactSolver.RestitutionLane(s->Blocks + (l >> 2), s->Impulses + (l >> 2), l & 3, dyn.RelVel.Ptr + (l >> 2) * 16, s->States, 1f);
        }

        [Benchmark]
        public void ZeroLane()
        {
            int last = s->ColorStart[World.MaxColors + 1];
            ContactSolver.ZeroLane(dyn.Blocks.Ptr + last - 1, 3);
        }

        [Benchmark]
        public void ZeroPoint()
        {
            int last = s->ColorStart[World.MaxColors + 1];
            ContactSolver.ZeroPoint(dyn.Blocks.Ptr + last - 1, 15);
        }

        [Benchmark]
        public void RunBoundsPhase() => StepShared.Run(s, StepPhase.Bounds, 0);

        [Benchmark]
        public void SolveColors() => StepShared.Colors(s, StepPhase.Solve);

        [Benchmark]
        public void OpenAndJoin()
        {
            fixed (World* world = &w)
            {
                World.Open(world, 4);
                for (int i = 0; i < 4; i++) World.Join(world);
            }
        }

        [Benchmark]
        public int HelpWithNoStepOpen()
        {
            fixed (World* world = &w) return World.Help(world);
        }

        [Benchmark]
        public void OpenHelpAndJoin()
        {
            fixed (World* world = &w)
            {
                World.Open(world, 4);
                World.Help(world);
                World.Join(world);
            }
        }

        [Benchmark]
        public int WorkersFor() => w.WorkersFor(12);

        [Benchmark]
        public void WorkerScratchDispose()
        {
            var ws = new WorkerScratch { Keys = new Buf<ulong>(16), Candidates = new Buf<int>(16), Manifolds = new Buf<Manifold>(4), Infos = new Buf<PairInfo>(4), Scratch = new Buf<V3>(16) };
            ws.Dispose();
        }
    }
}
