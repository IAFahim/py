using System;
using System.Diagnostics;
using System.Globalization;
using Py;

namespace Py.Bench
{
    public static class ChainBench
    {
        const float Spacing = 0.3f;

        public static int Run(string[] args)
        {
            int chains = 50, links = 20, ticks = 600, rounds = 3;
            bool hang = false, free = false;
            var counts = new[] { 1, 2, 3, 4 };
            for (int a = 1; a < args.Length; a++)
            {
                var arg = args[a];
                if (arg == "hang") hang = true;
                else if (arg == "free") free = true;
                else if (arg.StartsWith("chains=", StringComparison.Ordinal)) chains = int.Parse(arg.Substring(7), CultureInfo.InvariantCulture);
                else if (arg.StartsWith("links=", StringComparison.Ordinal)) links = int.Parse(arg.Substring(6), CultureInfo.InvariantCulture);
                else if (arg.StartsWith("ticks=", StringComparison.Ordinal)) ticks = int.Parse(arg.Substring(6), CultureInfo.InvariantCulture);
                else if (arg.StartsWith("rounds=", StringComparison.Ordinal)) rounds = int.Parse(arg.Substring(7), CultureInfo.InvariantCulture);
                else if (arg.StartsWith("w=", StringComparison.Ordinal))
                {
                    var parts = arg.Substring(2).Split(',');
                    counts = new int[parts.Length];
                    for (int i = 0; i < parts.Length; i++) counts[i] = int.Parse(parts[i], CultureInfo.InvariantCulture);
                }
            }
            Console.WriteLine($"chains: {chains} ball-joint chains of {links} spheres hung from the world{(hang ? ", hanging straight down" : "")}{(free ? ", no ground" : "")}, 60 Hz, 1 x 4 substeps, sleeping off, {ticks} ticks, {rounds} rounds");
            Console.WriteLine($"{"workers",8} {"median ms",10} {"rounds ms",24} {"worst gap m",12} {"end gap m",10} {"alloc B",8} {"digest",18}");
            int failures = 0;
            ulong first = 0;
            for (int c = 0; c < counts.Length; c++)
            {
                var medians = new double[rounds];
                ulong digest = 0;
                float worst = 0f, end = 0f;
                long alloc = 0;
                for (int r = 0; r < rounds; r++)
                {
                    var w = Build(chains, links, hang, free);
                    var times = new double[ticks];
                    for (int t = 0; t < ticks; t++)
                    {
                        long a0 = GC.GetAllocatedBytesForCurrentThread();
                        long t0 = Stopwatch.GetTimestamp();
                        w.Step(counts[c]);
                        long e = Stopwatch.GetTimestamp() - t0;
                        long a1 = GC.GetAllocatedBytesForCurrentThread();
                        if (t >= 10) alloc += a1 - a0;
                        times[t] = e * 1e3 / Stopwatch.Frequency;
                        worst = MathF.Max(worst, Gap(ref w, out end));
                    }
                    Array.Sort(times);
                    medians[r] = times[ticks / 2];
                    digest = w.Digest();
                    w.Dispose();
                }
                var sorted = (double[])medians.Clone();
                Array.Sort(sorted);
                var list = string.Join(" ", Array.ConvertAll(medians, m => m.ToString("F3", CultureInfo.InvariantCulture)));
                Console.WriteLine($"{counts[c],8} {sorted[rounds / 2],10:F3} {list,24} {worst,12:F4} {end,10:F4} {alloc,8} {digest,18:X16}");
                if (c == 0) first = digest;
                else if (digest != first)
                {
                    failures++;
                    Console.WriteLine($"FAIL: digest on {counts[c]} workers differs from {counts[0]}");
                }
                if (alloc != 0)
                {
                    failures++;
                    Console.WriteLine($"FAIL: allocated {alloc} B in warm steps");
                }
                if (!(worst < 0.5f))
                {
                    failures++;
                    Console.WriteLine($"FAIL: a joint opened {worst} m");
                }
            }
            Console.WriteLine(failures == 0 ? "all outputs verified" : $"{failures} verification failures");
            return failures == 0 ? 0 : 1;
        }

        public static World Build(int chains, int links, bool hang = false, bool free = false)
        {
            var w = World.Create(chains * links + 16);
            w.Solver.SleepVelocity = -1f;
            float half = chains + links;
            int ground = w.Shapes.AddBox(V3.Zero, new V3(half, 0.5f, half), Q.Identity);
            if (!free) w.AddStatic(ground, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
            int sphere = w.Shapes.AddSphere(V3.Zero, 0.1f);
            float topY = links * Spacing + 2f;
            var step = hang ? new V3(0f, -Spacing, 0f) : new V3(Spacing, 0f, 0f);
            var left = hang ? new V3(0f, Spacing * 0.5f, 0f) : new V3(-Spacing * 0.5f, 0f, 0f);
            var right = hang ? new V3(0f, -Spacing * 0.5f, 0f) : new V3(Spacing * 0.5f, 0f, 0f);
            for (int c = 0; c < chains; c++)
            {
                var top = new V3(0f, topY, c * 1f - chains * 0.5f);
                int previous = -1;
                for (int l = 0; l < links; l++)
                {
                    int body = w.AddDynamic(sphere, new Pose(Q.Identity, top + step * (l + 0.5f)), 1f, Filter.Default);
                    w.AddJoint(l == 0 ? Joint.Ball(body, left, Joint.World, top) : Joint.Ball(body, left, previous, right));
                    previous = body;
                }
            }
            return w;
        }

        static float Gap(ref World w, out float mean)
        {
            float worst = 0f, total = 0f;
            for (int i = 0; i < w.Joints.Length; i++)
            {
                var j = w.Joints[i];
                var a = w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos);
                var b = j.BodyB < 0 ? j.FrameB.pos : w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos);
                float gap = M.Length(a - b);
                if (!float.IsFinite(gap)) gap = float.MaxValue;
                worst = MathF.Max(worst, gap);
                total += gap;
            }
            mean = w.Joints.Length > 0 ? total / w.Joints.Length : 0f;
            return worst;
        }
    }
}
