using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class StepKernelBench
    {
        [Params(4096)]
        public int Count;

        World w;
        StepShared* s;
        int pairs;
        int infos;
        int solverBodies;
        int points;
        int bodies;
        WarmContact* next;
        WarmContact* kept;
        WarmContact* merged;
        int keptCount;
        Manifold* manifoldsOut;
        PairInfo* infosOut;
        int* parent;
        int* ticks;
        Aabb* bounds;
        Motion* motions;
        Body* capped;
        Motion* cappedMotions;
        float* forces;
        Buf<ulong> keys;
        Buf<int> candidates;
        Buf<Manifold> manifolds;
        Buf<PairInfo> pairInfos;
        Buf<V3> scratch;
        Buf<WarmContact> keep;
        World pw;
        StepShared* ps;
        int persistPairs;
        Buf<CachedManifold> cache;
        Buf<CachedGap> gaps;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(Count - 1, false);
            for (int i = 0; i < 40; i++) w.Step();
            s = w.Jobs(out pairs, out infos, out solverBodies, out points);
            bodies = w.Bodies.Length;
            next = Data.Alloc<WarmContact>(points + 1);
            int old = w.WarmContacts.Length;
            kept = Data.Alloc<WarmContact>(old + 1);
            for (int i = 0; i < old; i += 2) kept[keptCount++] = w.WarmContacts.Ptr[i];
            merged = Data.Alloc<WarmContact>(old + keptCount + 1);
            manifoldsOut = Data.Alloc<Manifold>(infos * 4 + 1);
            infosOut = Data.Alloc<PairInfo>(pairs + 1);
            parent = Data.Alloc<int>(solverBodies + 1);
            ticks = Data.Alloc<int>(solverBodies + 1);
            bounds = Data.Alloc<Aabb>(bodies);
            Buffer.MemoryCopy(w.Bounds.Ptr, bounds, (long)bodies * sizeof(Aabb), (long)bodies * sizeof(Aabb));
            motions = Data.Alloc<Motion>(bodies);
            Buffer.MemoryCopy(w.Motions.Ptr, motions, (long)bodies * sizeof(Motion), (long)bodies * sizeof(Motion));
            cappedMotions = Data.Alloc<Motion>(bodies);
            Buffer.MemoryCopy(w.Motions.Ptr, cappedMotions, (long)bodies * sizeof(Motion), (long)bodies * sizeof(Motion));
            capped = Data.Alloc<Body>(bodies);
            Buffer.MemoryCopy(w.Bodies.Ptr, capped, (long)bodies * sizeof(Body), (long)bodies * sizeof(Body));
            for (int i = 0; i < bodies; i++) capped[i].MaxAngularSpeed = 1e-3f;
            forces = Data.Alloc<float>(6 * bodies + 1);
            NativeMemory.Clear(forces, (nuint)((6 * bodies + 1) * sizeof(float)));
            forces[5 * bodies + bodies - 1] = 1f;
            keys = new Buf<ulong>(16);
            candidates = new Buf<int>(16);
            manifolds = new Buf<Manifold>(16);
            pairInfos = new Buf<PairInfo>(16);
            scratch = new Buf<V3>(16);
            keep = new Buf<WarmContact>(16);
            cache = new Buf<CachedManifold>(16);
            gaps = new Buf<CachedGap>(16);
            pw = Scenes.Pile(Count - 1, false);
            pw.Solver.PersistentContacts = true;
            for (int i = 0; i < 40; i++) pw.Step();
            ps = pw.Jobs(out persistPairs, out _, out _, out _);
            NarrowCached();
            Narrow();
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            Data.Free(next);
            Data.Free(kept);
            Data.Free(merged);
            Data.Free(manifoldsOut);
            Data.Free(infosOut);
            Data.Free(parent);
            Data.Free(ticks);
            Data.Free(bounds);
            Data.Free(motions);
            Data.Free(capped);
            Data.Free(cappedMotions);
            Data.Free(forces);
            keys.Dispose();
            candidates.Dispose();
            manifolds.Dispose();
            pairInfos.Dispose();
            scratch.Dispose();
            keep.Dispose();
            pw.Dispose();
            cache.Dispose();
            gaps.Dispose();
        }

        SleepJob Sleep()
        {
            var job = s->Sleep;
            job.Parent = parent;
            job.IslandTicks = ticks;
            job.Ticks = int.MaxValue;
            return job;
        }

        WarmJob Warm()
        {
            var job = s->Warm;
            job.Next = w.WarmContacts.Ptr;
            job.NextCount = w.WarmContacts.Length;
            job.Old = w.WarmContacts.Ptr;
            job.Kept = kept;
            job.KeptCount = keptCount;
            job.Merged = merged;
            return job;
        }

        [Benchmark]
        public V3 Sweep()
        {
            var grow = s->Sweep.Grow;
            StepKernels.Sweep(s->Sweep, 0, bodies, ref grow);
            return grow;
        }

        [Benchmark]
        public V3 SweepBody()
        {
            var grow = s->Sweep.Grow;
            for (int i = 0; i < bodies; i++) StepKernels.SweepBody(s->Sweep, i, ref grow);
            return grow;
        }

        [Benchmark]
        public bool DampMovedBounds() => StepKernels.DampMovedBounds(s->Bodies, motions, s->Shapes, bounds, 0f, 0, bodies);

        [Benchmark]
        public bool DampMovedBoundsCapped() => StepKernels.DampMovedBounds(capped, cappedMotions, s->Shapes, bounds, 0f, 0, bodies);

        [Benchmark]
        public int NextForced() => WorldKernels.NextForced(forces, forces + bodies, forces + 2 * bodies, forces + 3 * bodies, forces + 4 * bodies, forces + 5 * bodies, 0, bodies);

        [Benchmark]
        public int Pairs()
        {
            keys.Clear();
            StepKernels.Pairs(s->Pairs, 0, bodies, ref keys, ref candidates);
            return keys.Length;
        }

        [Benchmark]
        public int PairsFor()
        {
            keys.Clear();
            for (int i = 0; i < bodies; i++) StepKernels.PairsFor(s->Pairs, i, false, false, ref keys, ref candidates);
            return keys.Length;
        }

        [Benchmark]
        public int Narrow()
        {
            manifolds.Clear();
            pairInfos.Clear();
            StepKernels.Narrow(s->Narrow, 0, pairs, ref manifolds, ref pairInfos, ref scratch);
            return manifolds.Length;
        }

        [Benchmark]
        public int NarrowCached()
        {
            var job = ps->Narrow;
            job.Cache = pw.ContactCache.Ptr;
            job.CacheCount = pw.ContactCache.Length;
            job.Gaps = pw.GapCache.Ptr;
            job.GapCount = pw.GapCache.Length;
            manifolds.Clear();
            pairInfos.Clear();
            cache.Clear();
            gaps.Clear();
            StepKernels.NarrowCached(job, 0, persistPairs, ref manifolds, ref pairInfos, ref scratch, ref cache, ref gaps);
            return manifolds.Length;
        }

        [Benchmark]
        public void CopyNarrow() => StepKernels.CopyNarrow(manifolds.Ptr, manifolds.Length, pairInfos.Ptr, pairInfos.Length, manifoldsOut, infosOut, 0);

        [Benchmark]
        public int GatherCount() => StepKernels.GatherCount(s->Gather, 0, bodies);

        [Benchmark]
        public void GatherFill() => StepKernels.GatherFill(s->Gather, 0, bodies, 1);

        [Benchmark]
        public int Prepare() => StepKernels.Prepare(s->Prepare, 0, infos, out _, out _);

        [Benchmark]
        public void StoreWarm() => StepKernels.StoreWarm(s->Warm, 0, infos, next);

        [Benchmark]
        public int KeepSleepingWarm()
        {
            keep.Clear();
            var job = Warm();
            job.NextCount = 0;
            StepKernels.KeepSleepingWarm(job, 0, w.WarmContacts.Length, ref keep);
            return keep.Length;
        }

        [Benchmark]
        public void MergeWarm()
        {
            var job = Warm();
            StepKernels.MergeWarm(job, 0, job.NextCount, true, true);
        }

        [Benchmark]
        public void SleepTicks() => StepKernels.SleepTicks(Sleep(), 0, solverBodies);

        [Benchmark]
        public int RootAndLink()
        {
            for (int i = 0; i < solverBodies; i++) parent[i] = i;
            for (int i = 1; i < solverBodies; i++) StepKernels.Link(parent, i, (i * 7) % solverBodies);
            int r = 0;
            for (int i = 0; i < solverBodies; i++) r += StepKernels.Root(parent, i);
            return r;
        }

        [Benchmark]
        public void SleepIslands()
        {
            var job = Sleep();
            StepKernels.SleepTicks(job, 0, solverBodies);
            StepKernels.SleepUnion(job, 0, infos);
            StepKernels.SleepMin(job, 0, solverBodies);
            StepKernels.SleepBlock(job, 0, infos);
            StepKernels.SleepApply(job, 0, solverBodies);
        }

        [Benchmark]
        public int BlockPoints()
        {
            int n = 0;
            int blocks = w.BlockCount;
            for (int b = 0; b < blocks; b++) n += ContactSolver.BlockPoints(s->Blocks + b);
            return n;
        }

        [Benchmark]
        public int BlockAt()
        {
            int n = 0;
            for (int i = 0; i < ContactBlock.Slots; i++) n += ContactBlock.At(i);
            return n;
        }

        [Benchmark]
        public void SolveBlocks()
        {
            int blocks = w.BlockCount;
            ContactSolver.WarmStartBlocks(s->Blocks, s->Impulses, 0, blocks, s->States, s->Track);
            ContactSolver.SolveBlocks(s->Blocks, s->Impulses, 0, blocks, s->States, s->Soft, true, s->Track);
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ContactLaneBench
    {
        World w;
        StepShared* s;
        int blocks;
        ContactBlock* spare;
        float* relVel;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(1023, false);
            for (int i = 0; i < 40; i++) w.Step();
            s = w.Jobs(out _, out _, out _, out _);
            blocks = w.BlockCount;
            spare = Data.Alloc<ContactBlock>(1);
            relVel = Data.Alloc<float>(blocks * ContactBlock.Cold);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            Data.Free(spare);
            Data.Free(relVel);
        }

        [Benchmark]
        public void ScalarLanes()
        {
            int lanes = blocks * ContactBlock.Lanes;
            ContactSolver.WarmStartLanes(s->Blocks, s->Impulses, 0, lanes, s->States, s->Track);
            ContactSolver.SolveLanes(s->Blocks, s->Impulses, 0, lanes, s->States, s->Soft, true, s->Track);
        }

        [Benchmark]
        public void SingleLanes()
        {
            for (int b = 0; b < blocks; b++)
                for (int l = 0; l < ContactBlock.Lanes; l++)
                {
                    ContactSolver.WarmStartLane(s->Blocks + b, s->Impulses + b, l, s->States, s->Track);
                    ContactSolver.SolveLane(s->Blocks + b, s->Impulses + b, l, s->States, s->Soft, false, s->Track);
                }
        }

        [Benchmark]
        public void Restitution()
        {
            for (int b = 0; b < blocks; b++)
                for (int l = 0; l < ContactBlock.Lanes; l++) ContactSolver.RestitutionLane(s->Blocks + b, s->Impulses + b, l, relVel + b * ContactBlock.Cold, s->States, 1f);
        }

        [Benchmark]
        public void Zero()
        {
            for (int l = 0; l < ContactBlock.Lanes; l++)
            {
                ContactSolver.ZeroLane(spare, l);
                for (int q = 0; q < ContactBlock.Points; q++) ContactSolver.ZeroPoint(spare, q * ContactBlock.Lanes + l);
            }
        }
    }

    [MemoryDiagnoser]
    public unsafe class AllocatorBench
    {
        [UnmanagedCallersOnly(CallConvs = new[] { typeof(System.Runtime.CompilerServices.CallConvCdecl) })]
        static void* Allocate(nuint bytes, nuint alignment) => NativeMemory.AlignedAlloc(bytes, alignment);

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(System.Runtime.CompilerServices.CallConvCdecl) })]
        static void Release(void* p) => NativeMemory.AlignedFree(p);

        [Params(false, true)]
        public bool Custom;

        [GlobalSetup]
        public void Setup()
        {
            if (Custom) PyMemory.SetAllocator(&Allocate, &Release);
        }

        [GlobalCleanup]
        public void Cleanup() => PyMemory.ResetAllocator();

        [Benchmark]
        public void AllocFree() => PyMemory.Free(PyMemory.Alloc(4096, 64));

        [Benchmark]
        public void AllocReallocFree() => PyMemory.Free(PyMemory.Realloc(PyMemory.Alloc(1024, 16), 1024, 8192, 16));

        [Benchmark]
        public bool SetAndReset()
        {
            bool ok = PyMemory.SetAllocator(&Allocate, &Release);
            PyMemory.ResetAllocator();
            if (Custom) PyMemory.SetAllocator(&Allocate, &Release);
            return ok;
        }
    }
}
