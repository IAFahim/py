using System;
using System.Diagnostics;
using Py;

namespace Py.Bench
{
    public static class SolverBench
    {
        static bool sleep = true;
        static int workers = 1;
        static bool persist;
        static float persistDistance;
        static float persistAngle;
        static int persistFrames;
        static int rounds = 3;

        static bool Option(string arg)
        {
            if (arg == "nosleep") sleep = false;
            else if (arg == "persist") persist = true;
            else if (arg.StartsWith("w=", StringComparison.Ordinal)) workers = int.Parse(arg.Substring(2));
            else if (arg.StartsWith("pd=", StringComparison.Ordinal)) persistDistance = float.Parse(arg.Substring(3), System.Globalization.CultureInfo.InvariantCulture);
            else if (arg.StartsWith("pa=", StringComparison.Ordinal)) persistAngle = float.Parse(arg.Substring(3), System.Globalization.CultureInfo.InvariantCulture);
            else if (arg.StartsWith("pf=", StringComparison.Ordinal)) persistFrames = int.Parse(arg.Substring(3));
            else if (arg.StartsWith("rounds=", StringComparison.Ordinal)) rounds = int.Parse(arg.Substring(7));
            else return false;
            return true;
        }

        public static int Stages(string[] all)
        {
            var list = new System.Collections.Generic.List<string>();
            foreach (var arg in all) if (!Option(arg)) list.Add(arg);
            var args = list.ToArray();
            int count = args.Length > 1 ? int.Parse(args[1]) : 50000;
            var w = Build(count);
            for (int t = 0; t < 240; t++) w.Step(4);
            int keyCount, infoCount;
            unsafe { w.Jobs(out keyCount, out infoCount, out _, out _); }
            int gapReused = 0;
            for (int i = 0; i < w.GapCache.Length; i++) if (w.GapCache[i].Age > 0) gapReused++;
            Console.WriteLine($"pairs {keyCount}, pair infos {infoCount}, manifolds {w.ManifoldCount}, cached {w.ContactCache.Length}, gaps {w.GapCache.Length} ({gapReused} reused)");
            if (Environment.GetEnvironmentVariable("TILEEXP") is string te) { var parts = te.Split(','); TileExp.Run(w, int.Parse(parts[0]), int.Parse(parts[1])); w.Dispose(); return 0; }
            bool only = args.Length > 2;
            int remap = Environment.GetEnvironmentVariable("REMAP") is string rs ? int.Parse(rs) : 0;
            if (remap > 0)
            {
                unsafe
                {
                    var sh = w.Jobs(out _, out _, out _, out _);
                    int nb = w.BlockCount;
                    for (int bi = 0; bi < nb; bi++)
                        for (int l = 0; l < 8; l++)
                        {
                            int A = sh->Blocks[bi].A[l], B = sh->Blocks[bi].B[l];
                            if (A > 0) sh->Blocks[bi].A[l] = 1 + (A - 1) % remap;
                            if (B > 0) sh->Blocks[bi].B[l] = 1 + (B - 1) % remap;
                        }
                }
            }
            for (int round = 0; round < rounds; round++)
            {
                if (only) Console.WriteLine($"{args[2]} {Time(ref w, args[2] == "solve" ? 0 : args[2] == "pairs" ? 2 : args[2] == "prepare" ? 3 : 1, 21):F2} ms (median of 21)");
                else Console.WriteLine($"solve {Time(ref w, 0, 10):F2} ms  narrow {Time(ref w, 1, 5):F2} ms  pairs {Time(ref w, 2, 5):F2} ms  prepare {Time(ref w, 3, 10):F2} ms");
            }
            w.Dispose();
            return 0;
        }

        static double Time(ref World w, int stage, int reps)
        {
            var samples = new double[reps];
            for (int r = 0; r < reps; r++)
            {
                long t0 = Stopwatch.GetTimestamp();
                if (stage == 0) w.RepeatSolve();
                else if (stage == 1) w.RepeatNarrow();
                else if (stage == 2) w.RepeatPairs();
                else w.RepeatPrepare();
                samples[r] = (Stopwatch.GetTimestamp() - t0) * 1e3 / Stopwatch.Frequency;
            }
            Array.Sort(samples);
            return samples[reps / 2];
        }

        public static int Run(string[] args)
        {
            int failures = 0;
            int ticks = 300;
            int sizes = 0;
            for (int a = 1; a < args.Length; a++)
                if (!Option(args[a])) sizes++;
            Console.WriteLine($"solver: boxes falling onto a ground box and settling, 60 Hz, {ticks} ticks, {workers} worker(s), sleeping {(sleep ? "on" : "off")}, persistent contacts {(persist ? $"on (d={persistDistance} a={persistAngle} f={persistFrames})" : "off")}");
            Console.WriteLine($"{"bodies",8} {"falling ms",11} {"settled ms",11} {"median ms",10} {"max ms",8} {"pairs",8} {"points",8} {"alloc B",8} {"max speed",10} {"awake",7} {"digest",18}");
            for (int a = 1; a < args.Length || a == 1; a++)
            {
                if (a < args.Length && Option(args[a])) continue;
                int n = a < args.Length ? int.Parse(args[a]) : 0;
                if (n == 0 && sizes > 0) continue;
                if (n == 0)
                {
                    failures += Scene(1000, ticks);
                    failures += Scene(10000, ticks);
                    failures += Scene(100000, ticks);
                    break;
                }
                failures += Scene(n, ticks);
            }
            Console.WriteLine(failures == 0 ? "all outputs verified" : $"{failures} verification failures");
            return failures == 0 ? 0 : 1;
        }

        static int Scene(int count, int ticks)
        {
            var w = Build(count);
            return Scene(ref w, count, ticks);
        }

        static World Build(int count)
        {
            int layers = 4;
            int side = (int)MathF.Ceiling(MathF.Sqrt(count / (float)layers));
            var w = World.Create(count + 16);
            if (!sleep) w.Solver.SleepVelocity = -1f;
            w.Solver.PersistentContacts = persist;
            w.Solver.PersistentDistance = persistDistance;
            w.Solver.PersistentAngle = persistAngle;
            w.Solver.PersistentFrames = persistFrames;
            float extent = side * 0.6f + 10f;
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(extent, 0.5f, extent), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < count; i++)
            {
                int layer = i / (side * side);
                int cell = i % (side * side);
                int x = cell % side, z = cell / side;
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                float j0 = ((s >> 40) * (1f / 16777216f) - 0.5f) * 0.2f;
                float j1 = (((s >> 16) & 0xffffff) * (1f / 16777216f) - 0.5f) * 0.2f;
                var pos = new V3((x - side * 0.5f) * 1.2f + j0, 0.6f + layer * 1.3f, (z - side * 0.5f) * 1.2f + j1);
                var rot = M.Normalize(M.EulerXyz(new V3(j0 * 0.5f, j1 * 3f, j1 * 0.5f)));
                w.AddDynamic(box, new Pose(rot, pos), 1f, Filter.Default);
            }
            return w;
        }

        static int Scene(ref World w, int count, int ticks)
        {
            var times = new double[ticks];
            long alloc = 0;
            int maxPoints = 0;
            for (int t = 0; t < ticks; t++)
            {
                if (t == ticks - 60) w.ClearLaps();
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t0 = Stopwatch.GetTimestamp();
                w.Step(workers);
                long e = Stopwatch.GetTimestamp() - t0;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                if (t >= 10) alloc += a1 - a0;
                times[t] = e * 1e3 / Stopwatch.Frequency;
                maxPoints = Math.Max(maxPoints, w.ContactPointCount);
            }
            int failures = 0;
            float maxSpeed = 0f;
            for (int i = 1; i < w.BodyCount; i++)
            {
                var p = w.Bodies[i].Pose.pos;
                if (!float.IsFinite(p.y) || p.y < 0.3f || p.y > 6f)
                {
                    failures++;
                    if (failures < 4) Console.WriteLine($"FAIL: body {i} at {p}");
                }
                maxSpeed = MathF.Max(maxSpeed, M.Length(w.Motions[i].Linear));
            }
            if (maxSpeed > 0.5f)
            {
                failures++;
                Console.WriteLine($"FAIL: not settled, max speed {maxSpeed}");
            }
            if (alloc != 0)
            {
                failures++;
                Console.WriteLine($"FAIL: allocated {alloc} B in warm steps");
            }
            double falling = Mean(times, 0, 30);
            double settled = Mean(times, ticks - 60, ticks);
            var sorted = (double[])times.Clone();
            Array.Sort(sorted);
            Console.WriteLine($"{count,8} {falling,11:F2} {settled,11:F2} {sorted[ticks / 2],10:F2} {sorted[ticks - 1],8:F2} {w.ManifoldCount,8} {w.ContactPointCount,8} {alloc,8} {maxSpeed,10:F3} {w.AwakeCount,7} {w.Digest(),18:X16}");
            if (persist)
            {
                int reused = 0;
                for (int i = 0; i < w.ContactCache.Length; i++) if (w.ContactCache[i].Age > 0) reused++;
                int gapReused = 0;
                for (int i = 0; i < w.GapCache.Length; i++) if (w.GapCache[i].Age > 0) gapReused++;
                Console.WriteLine($"    cached manifolds {w.ContactCache.Length}, reused this step {reused} ({100.0 * reused / Math.Max(1, w.ContactCache.Length):F1} %); cached gaps {w.GapCache.Length}, reused {gapReused}");
            }
            Laps(ref w, 60);
            w.Dispose();
            return failures;
        }

        static readonly string[] LapNames = { "external", "bounds+refit", "sweep", "pairs", "pairs merge+sort", "gather", "narrow", "narrow concat", "colour", "prepare", "solve", "integrate", "restitution", "store warm", "writeback", "events", "refit", "islands" };

        static void Laps(ref World w, int steps)
        {
            long total = 0;
            for (int i = 0; i < World.Laps; i++) total += w.LapTicks(i);
            if (total == 0) return;
            for (int i = 0; i < World.Laps; i++)
            {
                double ms = w.LapTicks(i) * 1e3 / Stopwatch.Frequency / steps;
                Console.WriteLine($"    {LapNames[i],-22} {ms,8:F2} ms {100.0 * w.LapTicks(i) / total,6:F1} %");
            }
        }

        static double Mean(double[] v, int from, int to)
        {
            double s = 0;
            for (int i = from; i < to; i++) s += v[i];
            return s / (to - from);
        }
    }
}
