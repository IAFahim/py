using System;
using System.Runtime.InteropServices;

namespace Py.Tour;

public static unsafe class Determinism
{
    public static void Workers(Stop stop, bool quick)
    {
        int count = quick ? 256 : 1000;
        int ticks = quick ? 120 : 360;
        ReadOnlySpan<int> workers = stackalloc int[] { 1, 2, 4, 8 };
        var digests = new ulong[workers.Length];
        for (int k = 0; k < workers.Length; k++)
        {
            var world = Scenes.Pile(count, 10);
            try
            {
                for (int t = 0; t < ticks; t++)
                {
                    Scenes.Shove(ref world, world.Tick);
                    world.Step(workers[k]);
                }

                digests[k] = world.Digest();
            }
            finally
            {
                world.Dispose();
            }

            stop.Line($"{workers[k]} worker{(workers[k] == 1 ? " " : "s")}  digest {Tour.Hex(digests[k])}  after {ticks} ticks of {count} crates");
        }

        bool same = true;
        for (int k = 1; k < digests.Length; k++) same &= digests[k] == digests[0];
        stop.Check(same, "the world state is bit-identical on 1, 2, 4 and 8 workers");
        stop.Line("The golden scenarios make the same check on ARM64, under Burst and in Unity IL2CPP players (docs/ARM.md, docs/UNITY.md).");
    }

    public static void Rollback(Stop stop, bool quick)
    {
        int ticks = quick ? 120 : 300;
        var world = Scenes.Pile(256, 8);
        byte* saved = null;
        try
        {
            for (int t = 0; t < ticks; t++)
            {
                Scenes.Shove(ref world, world.Tick);
                world.Step();
            }

            int size = world.SnapshotSize;
            saved = (byte*)NativeMemory.Alloc((nuint)size);
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            world.Capture(saved);
            double captureMs = Tour.ElapsedMs(t0);
            var digests = new ulong[ticks];
            for (int t = 0; t < ticks; t++)
            {
                Scenes.Shove(ref world, world.Tick);
                world.Step();
                digests[t] = world.Digest();
            }

            t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            world.Restore(saved);
            double restoreMs = Tour.ElapsedMs(t0);
            int mismatches = 0;
            for (int t = 0; t < ticks; t++)
            {
                Scenes.Shove(ref world, world.Tick);
                world.Step();
                if (world.Digest() != digests[t]) mismatches++;
            }

            stop.Line($"snapshot of 256 crates: {size / 1024.0:0.0} KB, captured in {Tour.Ms(captureMs)}, restored in {Tour.Ms(restoreMs)}");
            stop.Line($"replayed {ticks} ticks after the rewind: {mismatches} ticks differ from the first run");
            stop.Check(mismatches == 0, "a rewind and replay gives the same bits on every tick");
        }
        finally
        {
            NativeMemory.Free(saved);
            world.Dispose();
        }

        Delta(stop);
    }

    static void Delta(Stop stop)
    {
        var server = Scenes.Pile(256, 8);
        var client = Scenes.Pile(256, 8);
        Scenes.Sleepy(ref server);
        Scenes.Sleepy(ref client);
        for (int t = 0; t < 1800 && (t < 60 || server.AwakeCount > 0); t++) server.Step();
        int room = 2 * server.SnapshotSize + 64 * 1024;
        byte* baseline = (byte*)NativeMemory.Alloc((nuint)room);
        byte* scratch = (byte*)NativeMemory.Alloc((nuint)room);
        byte* delta = (byte*)NativeMemory.Alloc((nuint)SnapshotDelta.MaxEncodedSize(room));
        try
        {
            int baselineLength = server.SnapshotSize;
            server.Capture(baseline);
            client.Restore(baseline);
            server.AddPush(new Push { Body = 1, VelocityChange = new V3(0f, 3f, 0f) });
            for (int t = 0; t < 6; t++) server.Step();

            int n = server.CaptureDelta(baseline, baselineLength, scratch, delta);
            bool ok = client.RestoreDelta(baseline, baselineLength, delta, n, scratch, room) > 0;
            stop.Line($"the pile settles, one crate is knocked, 6 ticks pass: the client catches up from a {n:N0} byte delta instead of a {server.SnapshotSize:N0} byte snapshot");
            stop.Check(ok && client.Digest() == server.Digest(), "the client rebuilt from the delta matches the server bit for bit");
        }
        finally
        {
            NativeMemory.Free(delta);
            NativeMemory.Free(scratch);
            NativeMemory.Free(baseline);
            server.Dispose();
            client.Dispose();
        }
    }
}
