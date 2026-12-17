using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class MemoryBench
    {
        const int N = Data.N;
        Buf<int> buf, other;
        Buf<RayHit> hitStore;
        AlignedBuf<V3> aligned;
        int* items;
        RayHit* hits;

        [GlobalSetup]
        public void Setup()
        {
            buf = new Buf<int>(4 * N);
            other = new Buf<int>(N);
            for (int i = 0; i < N; i++) other.Add(i * 3);
            aligned = new AlignedBuf<V3>(N);
            hitStore = new Buf<RayHit>(N);
            items = Data.Alloc<int>(N);
            for (int i = 0; i < N; i++) items[i] = i;
            hits = Data.Alloc<RayHit>(N);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < N; i++) hits[i] = new RayHit { Fraction = Data.Next(ref s) * 0.5f + 0.5f, Body = i };
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            buf.Dispose();
            other.Dispose();
            aligned.Dispose();
            hitStore.Dispose();
            Data.Free(items);
            Data.Free(hits);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int BufAdd()
        {
            buf.Clear();
            for (int i = 0; i < N; i++) buf.Add(i);
            return buf.Length;
        }

        [Benchmark]
        public int BufAddRange()
        {
            buf.Clear();
            buf.AddRange(items, N);
            return buf.Length;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int BufRemoveAtSwapBack()
        {
            buf.Clear();
            buf.AddRange(items, N);
            for (int i = 0; i < N; i++) buf.RemoveAtSwapBack((i * 7) % buf.Length);
            return buf.Length;
        }

        [Benchmark]
        public int BufResize()
        {
            buf.Resize(0);
            buf.Resize(N);
            return buf.Length;
        }

        [Benchmark]
        public int BufReserveHeld()
        {
            buf.Reserve(N);
            return buf.Capacity;
        }

        [Benchmark]
        public int BufCopyFrom()
        {
            buf.CopyFrom(other);
            return buf.Length;
        }

        [Benchmark]
        public int BufAsSpan() => buf.AsSpan().Length;

        [Benchmark]
        public int BufGrowAndDispose()
        {
            var b = new Buf<int>(0);
            b.Reserve(N);
            int c = b.Capacity;
            b.Dispose();
            return c;
        }

        [Benchmark]
        public int AlignedResize()
        {
            aligned.Clear();
            aligned.Resize(N);
            return aligned.Length;
        }

        [Benchmark]
        public int AlignedReserveHeld()
        {
            aligned.Reserve(N);
            return aligned.Capacity;
        }

        [Benchmark]
        public int AlignedGrowAndDispose()
        {
            var b = new AlignedBuf<V3>(0);
            b.Reserve(N);
            int c = b.Capacity;
            b.Dispose();
            return c;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ClosestCollectorAdd()
        {
            var c = new ClosestCollector<RayHit>(1f);
            for (int i = 0; i < N; i++) c.Add(hits[i]);
            return c.Hit.Fraction;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int AnyCollectorAdd()
        {
            int s = 0;
            for (int i = 0; i < N; i++)
            {
                var c = new AnyCollector<RayHit>(1f);
                s += c.Add(hits[i]) ? 1 : 0;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int AllCollectorAdd()
        {
            var c = new AllCollector<RayHit>(1f, hitStore);
            for (int i = 0; i < N; i++) c.Add(hits[i]);
            hitStore = c.Hits;
            return c.Count;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int BodyListCollectorAdd()
        {
            buf.Clear();
            var c = new BodyListCollector(buf);
            for (int i = 0; i < N; i++) c.Add(i);
            buf = c.Bodies;
            return buf.Length;
        }
    }
}
