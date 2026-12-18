using System;
using System.Reflection;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class TreePairBench
    {
        [Params(1024, 8192)]
        public int Count;

        World w;
        StepShared* s;
        TreePairJob job;
        Buf<ulong> keys;
        Buf<PairTask> stack;
        Buf<int> candidates;
        Buf<int> leafBase;
        Buf<PairTask> tasks;
        Buf<PairTask> scratch;
        int capacity;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(Count - 1, false);
            for (int i = 0; i < 20; i++) w.Step();
            var dyn = (DynamicsScratch)typeof(World).GetField("dyn", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(w)!;
            s = dyn.Shared;
            job = s->Tree;
            if (job.NodeCount == 0 || job.TaskCount == 0) throw new InvalidOperationException("the pile has no tree to pair");
            keys = new Buf<ulong>(Count * 8);
            stack = new Buf<PairTask>(256);
            candidates = new Buf<int>(256);
            leafBase = new Buf<int>(job.NodeCount);
            leafBase.Resize(job.NodeCount);
            capacity = 128 * 4 * 16 + 64;
            tasks = new Buf<PairTask>(capacity);
            scratch = new Buf<PairTask>(capacity);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            keys.Dispose();
            stack.Dispose();
            candidates.Dispose();
            leafBase.Dispose();
            tasks.Dispose();
            scratch.Dispose();
            w.Dispose();
        }

        [Benchmark]
        public int Role()
        {
            int r = 0;
            for (int i = 0; i < job.Count; i++) r += TreePairs.Role(job.Bodies[i], job.Motions[i], job.Materials, true, 0.05f);
            return r;
        }

        [Benchmark]
        public int Leaves() => TreePairs.Leaves(job.Nodes, job.NodeCount, leafBase.Ptr);

        [Benchmark]
        public void Gather() => TreePairs.Gather(job, 0, job.NodeCount);

        [Benchmark]
        public void Refit() => TreePairs.Refit(job.Swept, job.NodeCount);

        [Benchmark]
        public int Plan() => TreePairs.Plan(job, tasks.Ptr, scratch.Ptr, capacity, 128 * 4);

        [Benchmark]
        public int Run()
        {
            keys.Clear();
            *job.Next = 0;
            TreePairs.Run(job, ref keys, ref stack);
            return keys.Length;
        }

        [Benchmark]
        public int OverlapMask()
        {
            int r = 0;
            var leaves = job.Leaves;
            int n = TreePairs.Leaves(job.Nodes, job.NodeCount, leafBase.Ptr);
            for (int i = 0; i < n; i++)
            {
                var b = leaves[i].Leaf;
                r += TreePairs.OverlapMask(leaves + i, b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
            }
            return r;
        }

        [Benchmark]
        public bool WakeKinematic() => StepKernels.WakeKinematic(s->Pairs, s->Roles, 0, s->Pairs.Count, ref candidates);
    }

    public class SphereTriangleBench
    {
        V3 a = new V3(-1f, 0f, -1f), b = new V3(1f, 0.2f, -1f), c = new V3(0f, -0.1f, 1.2f);

        [Benchmark]
        public float CastSphereTriangle()
        {
            Narrow.CastSphereTriangle(new V3(0.1f, 2f, 0.05f), 0.3f, new V3(0.4f, -4f, 0.1f), a, b, c, 0f, 1f, out float f, out _, out _);
            return f;
        }
    }
}
