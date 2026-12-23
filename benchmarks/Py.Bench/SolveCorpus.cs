using System;
using System.Diagnostics;
using System.IO;
using Py;

namespace Py.Bench
{
    public static unsafe class SolveCorpus
    {
        public static int Run(string[] args)
        {
            int count = args.Length > 1 ? int.Parse(args[1]) : 10000;
            string path = args.Length > 2 ? args[2] : "solve-corpus.bin";
            var w = World.Create(count + 16);
            w.Solver.SleepVelocity = -1f;
            SolverBench.Fill(ref w, count);
            for (int t = 0; t < 240; t++) w.Step();
            var s = w.Jobs(out _, out _, out int states, out _);
            if (!s->Wide)
            {
                Console.WriteLine("solve-corpus needs the 8-wide solver (AVX)");
                return 1;
            }
            int colors = s->ColorCount;
            int blocks = w.BlockCount;
            var soft = s->Soft;
            using var f = File.Create(path);
            using var o = new BinaryWriter(f);
            o.Write(colors);
            o.Write(blocks);
            o.Write(states);
            o.Write(w.ManifoldCount);
            o.Write(new ReadOnlySpan<byte>(&soft, sizeof(SoftParams)));
            o.Write(new ReadOnlySpan<byte>(s->ColorStart, 4 * (colors + 1)));
            var stateBytes = new ReadOnlySpan<byte>(s->States, sizeof(BodyState) * states).ToArray();
            var blockBytes = new ReadOnlySpan<byte>(s->Blocks, sizeof(ContactBlock) * blocks).ToArray();
            o.Write(stateBytes);
            o.Write(blockBytes);
            for (int r = 0; r < 200; r++) Passes(s, colors);
            System.Threading.Thread.Sleep(300);
            for (int r = 0; r < 50; r++) Passes(s, colors);
            stateBytes.CopyTo(new Span<byte>(s->States, stateBytes.Length));
            blockBytes.CopyTo(new Span<byte>(s->Blocks, blockBytes.Length));
            Passes(s, colors);
            o.Write(new ReadOnlySpan<byte>(s->States, sizeof(BodyState) * states));
            o.Write(new ReadOnlySpan<byte>(s->Blocks, sizeof(ContactBlock) * blocks));
            var times = new double[21];
            for (int r = 0; r < times.Length; r++)
            {
                long t0 = Stopwatch.GetTimestamp();
                Passes(s, colors);
                times[r] = (Stopwatch.GetTimestamp() - t0) * 1e3 / Stopwatch.Frequency;
            }
            Array.Sort(times);
            o.Write(times[10]);
            Console.WriteLine($"{count} boxes: {colors} colours, {blocks} blocks, {w.ManifoldCount} manifolds; C# warm+solve+relax {times[10]:F3} ms; wrote {path}; compare with benchmarks/c-baseline/solve.sh {path}");
            w.Dispose();
            return 0;
        }

        static void Passes(StepShared* s, int colors)
        {
            var start = s->ColorStart;
            for (int c = 0; c < colors; c++) ContactSolver.WarmStartWide(s->Blocks, s->Impulses, start[c], start[c + 1], s->States, 0);
            for (int c = 0; c < colors; c++) ContactSolver.SolveWide(s->Blocks, s->Impulses, start[c], start[c + 1], s->States, s->Soft, true, 0);
            for (int c = 0; c < colors; c++) ContactSolver.SolveWide(s->Blocks, s->Impulses, start[c], start[c + 1], s->States, s->Soft, false, 0);
        }
    }
}
