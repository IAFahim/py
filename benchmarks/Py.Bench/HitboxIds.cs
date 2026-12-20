using System;
using System.Diagnostics;

namespace Py.Bench
{
    static class HitboxIds
    {
        public static int Run()
        {
            foreach (int n in new[] { 64, 1024, 4096, 16384 })
            {
                var h = PoseHistory.Create(2, n);
                try
                {
                    int loops = Math.Max(1, 65536 / n / Math.Max(1, n / 1024));
                    var add = new double[7];
                    var query = new double[7];
                    var remove = new double[7];
                    int queries = loops * n;
                    int sum = 0;
                    long bytes = GC.GetAllocatedBytesForCurrentThread();
                    for (int round = -2; round < add.Length; round++)
                    {
                        long a = 0, q = 0, r = 0;
                        for (int i = 0; i < loops; i++)
                        {
                            long t = Stopwatch.GetTimestamp();
                            for (int j = 0; j < n; j++) sum += h.Track(j * 2) ? 1 : 0;
                            long t1 = Stopwatch.GetTimestamp();
                            for (int j = 0; j < n; j++) sum += h.IsTracked((j * 971 + i) & (2 * n - 1)) ? 1 : 0;
                            long t2 = Stopwatch.GetTimestamp();
                            for (int j = n - 1; j >= 0; j--) sum += h.Untrack(j * 2) ? 1 : 0;
                            long t3 = Stopwatch.GetTimestamp();
                            a += t1 - t;
                            q += t2 - t1;
                            r += t3 - t2;
                        }
                        if (round < 0) continue;
                        double scale = 1e9 / Stopwatch.Frequency / queries;
                        add[round] = a * scale;
                        query[round] = q * scale;
                        remove[round] = r * scale;
                    }
                    bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
                    if (sum != queries * 9 * 5 / 2 || h.TrackedCount != 0 || bytes != 0) return 1;
                    Array.Sort(add);
                    Array.Sort(query);
                    Array.Sort(remove);
                    Console.WriteLine($"{n,6} hitboxes   ns/op   append {add[3]:F2}   lookup {query[3]:F2}   reverse remove {remove[3]:F2}   managed bytes {bytes}");
                }
                finally { h.Dispose(); }
            }
            return 0;
        }
    }
}
