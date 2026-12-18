using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class WideBench
    {
        [Params(4096, 65536)]
        public int N;

        Bvh tree;
        Aabb* bounds;
        int* ids;
        AlignedBuf<WideNode> wide;
        Buf<int> source;
        float* keys;
        int* order;
        int* st;
        float* sd;
        V3* origins;

        [GlobalSetup]
        public void Setup()
        {
            tree = Bvh.Create(N);
            bounds = (Aabb*)NativeMemory.AlignedAlloc((nuint)(N * sizeof(Aabb)), 64);
            ids = (int*)NativeMemory.AlignedAlloc((nuint)(N * sizeof(int)), 64);
            ulong s = 0x9E3779B97F4A7C15ul;
            float side = MathF.Sqrt(N) * 1.3f;
            for (int i = 0; i < N; i++)
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                var c = new V3((s >> 40) * (side / 16777216f), ((s >> 20) & 0xFFFFF) * (6f / 1048576f), (s & 0xFFFFF) * (side / 1048576f));
                bounds[i] = new Aabb(c - new V3(0.7f), c + new V3(0.7f));
                ids[i] = i;
            }
            tree.BuildIndexed(bounds, ids, N);
            wide = new AlignedBuf<WideNode>(N);
            source = new Buf<int>(N * 4);
            Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 0);
            keys = Data.Floats(7, 4f);
            order = Data.Alloc<int>(4);
            st = Data.Alloc<int>(Wide.StackSize);
            sd = Data.Alloc<float>(Wide.StackSize);
            origins = Data.Vectors(11, side);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            tree.Dispose();
            wide.Dispose();
            source.Dispose();
            NativeMemory.AlignedFree(bounds);
            NativeMemory.AlignedFree(ids);
            Data.Free(keys);
            Data.Free(order);
            Data.Free(st);
            Data.Free(sd);
            Data.Free(origins);
        }

        [Benchmark]
        public int Collapse()
        {
            wide.Clear();
            source.Clear();
            return Wide.Collapse(tree.Nodes.Ptr, tree.Nodes.Length, ref wide, ref source, 0);
        }

        [Benchmark]
        public void Refresh() => Wide.Refresh(tree.Nodes.Ptr, wide.Ptr, source.Ptr, wide.Length);

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int RayMask()
        {
            float* enter = stackalloc float[4];
            var inv = new V3(1f / 3f, -1f / 20f, 1f / 7f);
            int m = 0;
            for (int i = 0; i < Data.N; i++) m += Wide.RayMask(wide.Ptr + (i & 63), origins[i], inv, new V3(0.3f), 1f, enter);
            return m;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int RayMaskAboveBelow()
        {
            float* enter = stackalloc float[4];
            var inv = new V3(1f / 3f, 1f / 0f, 1f / 7f);
            int m = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var o = origins[i];
                m += Wide.RayMask(wide.Ptr + (i & 63), Aabb.RayAbove(o, inv), Aabb.RayBelow(o, inv), inv, new V3(0.3f), 1f, enter);
            }
            return m;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int OverlapMask()
        {
            int m = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var o = origins[i];
                m += Wide.OverlapMask(wide.Ptr + (i & 63), new Aabb(o - new V3(2f), o + new V3(2f)));
            }
            return m;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int GapMask()
        {
            float* gap = stackalloc float[4];
            int m = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var o = origins[i];
                m += Wide.GapMask(wide.Ptr + (i & 63), new Aabb(o - new V3(0.5f), o + new V3(0.5f)), 100f, gap);
            }
            return m;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int Code()
        {
            int c = 0;
            for (int i = 0; i < Data.N; i++) c += Wide.Code(wide.Ptr + (i & 63), i & 3);
            return c;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int PushNear()
        {
            int sp = 0;
            for (int i = 0; i < Data.N; i++)
            {
                sp = Wide.PushNear(wide.Ptr + (i & 63), i & 15, keys + (i & 1020), order, st, sd, sp);
                if (sp > Wide.StackSize - 4) sp = 0;
            }
            return sp;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int PushOrdered()
        {
            int sp = 0;
            for (int i = 0; i < Data.N; i++)
            {
                sp = Wide.PushOrdered(wide.Ptr + (i & 63), i & 15, keys + (i & 1020), st, sd, sp);
                if (sp > Wide.StackSize - 4) sp = 0;
            }
            return sp;
        }
    }
}
