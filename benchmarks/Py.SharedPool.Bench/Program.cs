using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;
using Py;

namespace Py.SharedPool.Bench
{
    sealed class Team
    {
        readonly SemaphoreSlim[] go;
        readonly Thread[] threads;
        int pending;
        int mode;

        public Team(int count, string name)
        {
            go = new SemaphoreSlim[count];
            threads = new Thread[count];
            for (int i = 0; i < count; i++)
            {
                go[i] = new SemaphoreSlim(0);
                int index = i;
                threads[i] = new Thread(() => Loop(index)) { IsBackground = true, Name = name + " " + i };
                threads[i].Start();
            }
        }

        public void Start(int m)
        {
            mode = m;
            Volatile.Write(ref pending, threads.Length);
            for (int i = 0; i < go.Length; i++) go[i].Release();
        }

        public void Wait()
        {
            for (int spins = 0; Volatile.Read(ref pending) != 0; spins++)
                if (spins < 64) Thread.SpinWait(16);
                else Thread.Yield();
        }

        void Loop(int index)
        {
            while (true)
            {
                go[index].Wait();
                Program.Work(Volatile.Read(ref mode));
                Interlocked.Decrement(ref pending);
            }
        }
    }

    public static unsafe class Program
    {
        const int OneThenOther = 0, SameTime = 1, Shared = 2, PyOwn = 3, PyHelp = 4;

        static readonly string[] Names =
        {
            "separate pools, py then jobs",
            "separate pools, at the same time",
            "one pool, World.Help",
            "py alone, py's own pool",
            "py alone, World.Help",
        };

        static World* world;
        static int workers;
        static int pieces;
        static long iterations;
        static ulong* results;
        static int nextPiece;
        static volatile bool busyStop;

        static int Arg(string[] args, string name, int fallback)
        {
            for (int i = 0; i + 1 < args.Length; i++)
                if (args[i] == name) return int.Parse(args[i + 1]);
            return fallback;
        }

        static World Pile(int count)
        {
            var w = World.Create(count + 16);
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int side = (int)MathF.Ceiling(MathF.Sqrt(count / 4f));
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < count; i++)
            {
                int layer = i / (side * side), cell = i % (side * side);
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                float j = ((s >> 40) * (1f / 16777216f) - 0.5f) * 0.2f;
                var pos = new V3((cell % side - side * 0.5f) * 1.2f + j, 0.6f + layer * 1.3f, (cell / side - side * 0.5f) * 1.2f - j);
                int id = w.AddDynamic(box, new Pose(M.Normalize(M.EulerXyz(new V3(j, j * 3f, -j))), pos), 1f, Filter.Default);
                if (i % 4 == 1) w.AddJoint(Joint.Ball(id - 1, new V3(0.6f, 0f, 0f), id, new V3(-0.6f, 0f, 0f)));
            }
            return w;
        }

        static ulong Burn(int k, long n)
        {
            ulong s = 0x9E3779B97F4A7C15ul ^ (ulong)(k + 1), acc = 0;
            for (long i = 0; i < n; i++)
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                acc += s;
            }
            return acc;
        }

        static bool TakePiece()
        {
            int k = Interlocked.Increment(ref nextPiece) - 1;
            if (k >= pieces) return false;
            results[k] = Burn(k, iterations);
            return true;
        }

        static void TakePieces()
        {
            while (TakePiece())
            {
            }
        }

        internal static void Work(int mode)
        {
            if (mode == OneThenOther || mode == SameTime)
            {
                TakePieces();
                return;
            }
            bool jobs = mode == Shared;
            for (int idle = 0; ; idle++)
            {
                int r = World.Help(world);
                if (r > 0 || jobs && TakePiece())
                {
                    idle = 0;
                    continue;
                }
                if (r < 0) return;
                if (idle < 64) Thread.SpinWait(16);
                else Thread.Yield();
            }
        }

        static void Frame(int mode, Team narrow, Team wide)
        {
            switch (mode)
            {
                case OneThenOther:
                    world->Step(workers);
                    narrow.Start(mode);
                    TakePieces();
                    narrow.Wait();
                    break;
                case SameTime:
                    wide.Start(mode);
                    world->Step(workers);
                    wide.Wait();
                    break;
                case Shared:
                case PyHelp:
                    World.Open(world, workers);
                    narrow.Start(mode);
                    World.Join(world);
                    if (mode == Shared) TakePieces();
                    narrow.Wait();
                    break;
                default:
                    world->Step(workers);
                    break;
            }
        }

        static double Percentile(double[] xs, int n, double p)
        {
            var copy = new double[n];
            Array.Copy(xs, copy, n);
            Array.Sort(copy);
            return copy[(int)Math.Min(n - 1, Math.Round(p * (n - 1)))];
        }

        public static int Main(string[] args)
        {
            int boxes = Arg(args, "--boxes", 4000);
            workers = Arg(args, "--workers", 4);
            int busy = Arg(args, "--busy", 0);
            int rounds = Arg(args, "--rounds", 6);
            int frames = Arg(args, "--frames", 30);
            double jobMs = Arg(args, "--job-us", 2000) / 1000.0;
            pieces = Arg(args, "--pieces", 32);

            world = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            *world = Pile(boxes);
            for (int t = 0; t < 90; t++) world->Step(workers);
            int size = world->SnapshotSize;
            var snap = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
            world->Capture(snap);
            world->Step();
            ulong expected = world->Digest();
            world->Restore(snap);

            results = (ulong*)NativeMemory.AllocZeroed((nuint)(pieces * sizeof(ulong)));
            var clock = Stopwatch.StartNew();
            long probe = 1 << 20;
            ulong sink = 0;
            for (int i = 0; i < 4; i++) sink += Burn(i, probe);
            double perIter = clock.Elapsed.TotalMilliseconds / (4.0 * probe);
            iterations = Math.Max(1L, (long)(jobMs / pieces / perIter));
            ulong want = 0;
            clock.Restart();
            for (int k = 0; k < pieces; k++) want += Burn(k, iterations);
            double jobAlone = clock.Elapsed.TotalMilliseconds;

            var narrow = new Team(workers - 1, "pool");
            var wide = new Team(workers, "jobs");
            var spinners = new Thread[busy];
            for (int i = 0; i < busy; i++)
            {
                spinners[i] = new Thread(() =>
                {
                    ulong x = 1;
                    while (!busyStop) x = x * 6364136223846793005ul + 1442695040888963407ul;
                    if (x == 0) Console.Write("");
                }) { IsBackground = true };
                spinners[i].Start();
            }

            int modes = Names.Length;
            var samples = new double[modes][];
            for (int m = 0; m < modes; m++) samples[m] = new double[rounds * frames];
            int bad = 0;
            for (int round = -1; round < rounds; round++)
            {
                for (int o = 0; o < modes; o++)
                {
                    int mode = (o + Math.Max(round, 0)) % modes;
                    int count = round < 0 ? 5 : frames;
                    for (int f = 0; f < count; f++)
                    {
                        world->Restore(snap);
                        nextPiece = 0;
                        long t0 = Stopwatch.GetTimestamp();
                        Frame(mode, narrow, wide);
                        long t1 = Stopwatch.GetTimestamp();
                        if (world->Digest() != expected) bad++;
                        if (mode != PyOwn && mode != PyHelp)
                        {
                            ulong got = 0;
                            for (int k = 0; k < pieces; k++) got += results[k];
                            if (got != want) bad++;
                        }
                        if (round >= 0) samples[mode][round * frames + f] = (t1 - t0) * 1000.0 / Stopwatch.Frequency;
                    }
                }
            }
            busyStop = true;

            Console.WriteLine($"boxes {boxes}, workers {workers}, busy threads {busy}, job set {pieces} pieces, {jobAlone:F2} ms on one thread, {Environment.ProcessorCount} logical cores");
            Console.WriteLine($"{"mode",-34} {"median ms",10} {"p10",8} {"p90",8}");
            int n = rounds * frames;
            for (int m = 0; m < modes; m++)
                Console.WriteLine($"{Names[m],-34} {Percentile(samples[m], n, 0.5),10:F3} {Percentile(samples[m], n, 0.1),8:F3} {Percentile(samples[m], n, 0.9),8:F3}");
            Console.WriteLine(bad == 0 ? $"digest {expected:X16} on every frame, job results equal" : $"MISMATCH on {bad} frames");
            if (sink == 1) Console.WriteLine();
            world->Dispose();
            NativeMemory.Free(world);
            NativeMemory.AlignedFree(snap);
            NativeMemory.Free(results);
            return bad == 0 ? 0 : 1;
        }
    }
}
