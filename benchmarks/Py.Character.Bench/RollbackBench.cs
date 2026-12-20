using System.Diagnostics;

namespace Py.Character.Bench;

internal static unsafe class RollbackBench
{
    public static int Run(int count, int frames)
    {
        if (count <= 0 || frames <= 0) return 2;
        using var bench = new Program.Bench(count, 1);
        for (int i = 0; i < 120; i++) bench.Step();
        var digest = bench.Digest();
        var contacts = ActiveContacts(*bench.Sys);
        Console.WriteLine($"Character rollback with {count} players, {contacts} active contacts, {frames} iterations, digest {digest:X16}");
        foreach (bool pack in new[] { false, true })
        {
            var snapshot = new CharacterSnapshot(pack);
            try
            {
                bench.Sys->Save(ref snapshot);
                bench.Sys->States.AsSpan().Clear();
                bench.Sys->StatefulCounts.AsSpan().Clear();
                bench.Sys->Stateful.AsSpan().Clear();
                bench.Sys->Restore(snapshot);
                if (bench.Digest() != digest || ActiveContacts(*bench.Sys) != contacts) return 1;
                for (int i = 0; i < 12; i++)
                {
                    bench.Sys->Save(ref snapshot);
                    bench.Sys->Restore(snapshot);
                }
                long alloc = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                for (int i = 0; i < frames; i++) bench.Sys->Save(ref snapshot);
                long middle = Stopwatch.GetTimestamp();
                for (int i = 0; i < frames; i++) bench.Sys->Restore(snapshot);
                long end = Stopwatch.GetTimestamp();
                alloc = GC.GetAllocatedBytesForCurrentThread() - alloc;
                double scale = 1e6 / (Stopwatch.Frequency * (double)frames);
                long bytes = Bytes(snapshot.States) + Bytes(snapshot.RestStates) + Bytes(snapshot.Props) +
                    Bytes(snapshot.Stateful) + Bytes(snapshot.StatefulCounts) + Bytes(snapshot.Platforms);
                Console.WriteLine($"  {(pack ? "packed" : "dense")} save {(middle - start) * scale:F1} us, restore {(end - middle) * scale:F1} us, buffers {bytes} B, hit slots {snapshot.Stateful.Length}, managed {alloc} B");
                if (bench.Digest() != digest || alloc != 0) return 1;
            }
            finally
            {
                snapshot.Dispose();
            }
        }
        return 0;
    }

    static int ActiveContacts(in CharacterSystem sys)
    {
        int contacts = 0;
        for (int i = 0; i < sys.Count; i++) contacts += sys.StatefulCount(i);
        return contacts;
    }

    static long Bytes<T>(in Buf<T> buffer) where T : unmanaged => (long)buffer.Capacity * sizeof(T);
}
