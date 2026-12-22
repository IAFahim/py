using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class DeltaBench
    {
        [Params(60, 600)]
        public int Settle;

        [Params(1, 10)]
        public int Gap;

        World w;
        byte* baseline;
        byte* current;
        byte* scratch;
        byte* delta;
        byte* full;
        byte* sink;
        int baseLen, curLen, deltaLen, fullLen, room, sinkRoom;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(4096, true);
            for (int i = 0; i < Settle; i++) w.Step(4);
            room = 2 * w.SnapshotSize;
            baseline = (byte*)NativeMemory.AlignedAlloc((nuint)room, 64);
            current = (byte*)NativeMemory.AlignedAlloc((nuint)room, 64);
            scratch = (byte*)NativeMemory.AlignedAlloc((nuint)room, 64);
            delta = (byte*)NativeMemory.AlignedAlloc((nuint)SnapshotDelta.MaxEncodedSize(room), 64);
            full = (byte*)NativeMemory.AlignedAlloc((nuint)SnapshotDelta.MaxEncodedSize(room), 64);
            sinkRoom = SnapshotDelta.MaxEncodedSize(room);
            sink = (byte*)NativeMemory.AlignedAlloc((nuint)sinkRoom, 64);
            baseLen = w.SnapshotSize;
            w.Capture(baseline);
            for (int i = 0; i < Gap; i++) w.Step(4);
            curLen = w.SnapshotSize;
            w.Capture(current);
            deltaLen = SnapshotDelta.Encode(baseline, baseLen, current, curLen, delta);
            fullLen = SnapshotDelta.Encode(null, 0, current, curLen, full);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(baseline);
            NativeMemory.AlignedFree(current);
            NativeMemory.AlignedFree(scratch);
            NativeMemory.AlignedFree(delta);
            NativeMemory.AlignedFree(full);
            NativeMemory.AlignedFree(sink);
        }

        [Benchmark]
        public int Encode() => SnapshotDelta.Encode(baseline, baseLen, current, curLen, sink);

        [Benchmark]
        public int EncodeScalar() => SnapshotDelta.EncodeScalar(baseline, baseLen, current, curLen, sink);

        [Benchmark]
        public int EncodeFromEmpty() => SnapshotDelta.Encode(null, 0, current, curLen, sink);

        [Benchmark]
        public int Decode() => SnapshotDelta.Decode(baseline, baseLen, delta, deltaLen, scratch, room);

        [Benchmark]
        public int DecodeScalar() => SnapshotDelta.DecodeScalar(baseline, baseLen, delta, deltaLen, scratch, room);

        [Benchmark]
        public int DecodeFromEmpty() => SnapshotDelta.Decode(null, 0, full, fullLen, scratch, room);

        [Benchmark]
        public int DecodedLength() => SnapshotDelta.DecodedLength(delta, deltaLen);

        [Benchmark]
        public int MaxEncodedSize() => SnapshotDelta.MaxEncodedSize(curLen);

        [Benchmark]
        public int CaptureDelta() => w.CaptureDelta(baseline, baseLen, scratch, sink);

        [Benchmark]
        public int CaptureDeltaBounded() => w.CaptureDelta(baseline, baseLen, scratch, room, sink, sinkRoom);

        [Benchmark]
        public int RestoreDelta() => w.RestoreDelta(baseline, baseLen, delta, deltaLen, scratch, room);
    }
}
