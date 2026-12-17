using System;
using System.Diagnostics;
using System.Threading.Tasks;
using Py.Vehicles;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    public static class Program
    {
        const float Dt = 1f / 60f;

        public static int Main(string[] args)
        {
            bool verify = Array.IndexOf(args, "--verify") >= 0;
            bool parallel = Array.IndexOf(args, "--parallel") >= 0;
            int frames = 120;
            int substeps = 2;
            int[] counts = { 1_000, 10_000, 100_000, 1_000_000 };
            for (int i = 0; i < args.Length; i++)
            {
                if (args[i] == "--frames" && i + 1 < args.Length)
                {
                    frames = int.Parse(args[i + 1]);
                }
                else if (args[i] == "--substeps" && i + 1 < args.Length)
                {
                    substeps = int.Parse(args[i + 1]);
                }
                else if (args[i] == "--count" && i + 1 < args.Length)
                {
                    counts = new[] { int.Parse(args[i + 1]) };
                }
            }

            Console.WriteLine($"cpu {Environment.ProcessorCount} threads, {(parallel ? "parallel" : "one core")}, {frames} frames, 4 wheels, {substeps} substeps");
            foreach (int count in counts)
            {
                if (verify && !Verify(Math.Min(count, 4096), substeps))
                {
                    Console.WriteLine("verify failed: rewind and resimulate differ from a straight run");
                    return 1;
                }

                Measure(count, frames, parallel, substeps);
            }

            return 0;
        }

        static Fleet Make(int count, int substeps)
        {
            Fleet fleet = new Fleet(count);
            for (int v = 0; v < count; v++)
            {
                fleet.Specs[v].Substeps = substeps;
            }

            return fleet;
        }

        static void Drive(Fleet fleet, int frame)
        {
            for (int v = 0; v < fleet.Count; v++)
            {
                ref VehicleInput input = ref fleet.Inputs[v];
                int phase = (frame + v * 13) % 240;
                input.Throttle = phase < 150 ? 1f : 0f;
                input.Brake = phase >= 200 ? 0.6f : 0f;
                input.Steering = ((v & 3) - 1.5f) * 0.4f;
            }
        }

        static void StepAll(Fleet fleet, bool parallel)
        {
            if (!parallel)
            {
                PlaneGround ground = PlaneGround.Flat;
                fleet.Step(ref ground, Dt);
                return;
            }

            StepParallel(fleet);
        }

        static void StepParallel(Fleet fleet)
        {
            int chunks = Environment.ProcessorCount * 4;
            int size = (fleet.Count + chunks - 1) / chunks;
            Parallel.For(0, chunks, chunk =>
            {
                PlaneGround ground = PlaneGround.Flat;
                int start = chunk * size;
                int end = Math.Min(fleet.Count, start + size);
                if (start < end)
                {
                    fleet.Step(ref ground, Dt, start, end);
                }
            });
        }

        static bool Verify(int count, int substeps)
        {
            Fleet straight = Make(count, substeps);
            for (int f = 0; f < 90; f++)
            {
                Drive(straight, f);
                StepAll(straight, false);
            }

            Fleet rewound = Make(count, substeps);
            Fleet.Snapshot snapshot = null!;
            for (int f = 0; f < 90; f++)
            {
                if (f == 30)
                {
                    snapshot = rewound.Capture();
                }

                Drive(rewound, f);
                StepAll(rewound, false);
            }

            rewound.Restore(snapshot);
            for (int f = 30; f < 90; f++)
            {
                Drive(rewound, f);
                StepAll(rewound, true);
            }

            return straight.Digest() == rewound.Digest();
        }

        static void Measure(int count, int frames, bool parallel, int substeps)
        {
            Fleet fleet = Make(count, substeps);
            for (int f = 0; f < 30; f++)
            {
                Drive(fleet, f);
                StepAll(fleet, parallel);
            }

            Stopwatch watch = new Stopwatch();
            double best = double.MaxValue;
            long allocated = GC.GetAllocatedBytesForCurrentThread();
            for (int f = 30; f < 30 + frames; f++)
            {
                Drive(fleet, f);
                watch.Restart();
                StepAll(fleet, parallel);
                watch.Stop();
                double ms = watch.Elapsed.TotalMilliseconds;
                if (ms < best)
                {
                    best = ms;
                }
            }

            long bytes = GC.GetAllocatedBytesForCurrentThread() - allocated;
            double median = MedianFrame(fleet, frames, parallel);
            Console.WriteLine($"{count,10:N0} vehicles  median {median,9:F3} ms/frame  best {best,9:F3} ms  {median * 1e6 / count,8:F1} ns/vehicle  {median * 1e6 / (count * 4),7:F1} ns/wheel  warm alloc {(parallel ? "n/a" : bytes + " B")}  digest {fleet.Digest():X16}");
        }

        static double MedianFrame(Fleet fleet, int frames, bool parallel)
        {
            double[] samples = new double[frames];
            Stopwatch watch = new Stopwatch();
            for (int f = 0; f < frames; f++)
            {
                Drive(fleet, f);
                watch.Restart();
                StepAll(fleet, parallel);
                watch.Stop();
                samples[f] = watch.Elapsed.TotalMilliseconds;
            }

            Array.Sort(samples);
            return samples[frames / 2];
        }
    }
}
