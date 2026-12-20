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
            if (Array.IndexOf(args, "--net-memory") >= 0) return NetMemory.Run();
            int network = Array.IndexOf(args, "--net-loop");
            if (network >= 0)
            {
                int kib = 128;
                if (network + 1 < args.Length && args[network + 1] is not ("--steady" or "--grow-prediction")
                    && (!int.TryParse(args[network + 1], out kib) || kib < 1 || kib > 32767))
                {
                    Console.Error.WriteLine("Supply a prediction budget between 1 and 32767 KiB per tick.");
                    return 1;
                }
                return NetLoop.Run(kib, Array.IndexOf(args, "--steady") >= 0, Array.IndexOf(args, "--grow-prediction") >= 0);
            }
            int methods = Array.IndexOf(args, "--methods");
            if (methods >= 0)
            {
                return Methods.Run(methods + 1 < args.Length ? args[methods + 1] : "");
            }

            bool verify = Array.IndexOf(args, "--verify") >= 0;
            bool parallel = Array.IndexOf(args, "--parallel") >= 0;
            bool world = Array.IndexOf(args, "--world") >= 0;
            bool round = Array.IndexOf(args, "--round") >= 0;
            bool solver = Array.IndexOf(args, "--solver") >= 0;
            bool parked = Array.IndexOf(args, "--parked") >= 0;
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

            Console.WriteLine($"cpu {Environment.ProcessorCount} threads, {(parallel ? "parallel" : "one core")}, {frames} frames, 4 wheels, {substeps} substeps, {(world ? (round ? "world, sphere wheel casts" : "world, ray wheel casts") + (solver ? ", World.Step" : ", test integrator") + (parked ? ", parked" : "") : "flat plane")}");
            foreach (int count in counts)
            {
                if (verify && !Verify(Math.Min(count, 4096), substeps))
                {
                    Console.WriteLine("verify failed: rewind and resimulate differ from a straight run");
                    return 1;
                }

                if (world)
                {
                    MeasureWorld(count, frames, parallel, substeps, round, solver, parked);
                }
                else
                {
                    Measure(count, frames, parallel, substeps);
                }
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

        static void MeasureWorld(int count, int frames, bool parallel, int substeps, bool round, bool solver, bool parked)
        {
            using WorldFleet fleet = new WorldFleet(count, shapeWheels: round, spacing: 5f, wheelsHitGroundOnly: true);
            fleet.UseWorldStep = solver;
            if (parked)
            {
                fleet.World.SolverIterations = 2;
            }

            for (int v = 0; v < count; v++)
            {
                fleet.Specs[v].Substeps = substeps;
            }

            int warm = parked ? 240 : 30;
            for (int f = 0; f < warm; f++)
            {
                Inputs(fleet.Inputs, f, parked);
                fleet.Step(Dt, parallel);
            }

            Stopwatch watch = new Stopwatch();
            double[] samples = new double[frames];
            long allocated = GC.GetAllocatedBytesForCurrentThread();
            for (int f = 0; f < frames; f++)
            {
                Inputs(fleet.Inputs, warm + f, parked);
                watch.Restart();
                fleet.Step(Dt, parallel);
                watch.Stop();
                samples[f] = watch.Elapsed.TotalMilliseconds;
            }

            long bytes = GC.GetAllocatedBytesForCurrentThread() - allocated;
            int grounded = 0;
            int onCars = 0;
            int upright = 0;
            for (int w = 0; w < fleet.Contacts.Length; w++)
            {
                grounded += fleet.Contacts[w].Grounded;
                if (fleet.Contacts[w].Grounded != 0 && fleet.Contacts[w].Body != fleet.Ground)
                {
                    onCars++;
                }
            }

            for (int v = 0; v < count; v++)
            {
                if ((fleet.Body(v).Pose.rot * V3.Up).y > 0.9f)
                {
                    upright++;
                }
            }

            int asleep = 0;
            for (int v = 0; v < count; v++)
            {
                asleep += fleet.Telemetry[v].Asleep;
            }

            Console.WriteLine($"    wheels on other cars {onCars}, upright cars {upright}/{count}, resting cars {asleep}/{count}");

            double broadphase = 0;
            double vehicles = 0;
            double rest = 0;
            for (int f = 0; f < 20; f++)
            {
                Inputs(fleet.Inputs, warm + frames + f, parked);
                watch.Restart();
                fleet.World.UpdateBroadphase();
                watch.Stop();
                broadphase += watch.Elapsed.TotalMilliseconds;
                watch.Restart();
                VehicleWorld.Step(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.States, fleet.Inputs, fleet.Wheels, fleet.WheelSpecs, fleet.Contacts, fleet.Telemetry, fleet.Table, fleet.SurfaceGrip, Dt, 0, count);
                watch.Stop();
                vehicles += watch.Elapsed.TotalMilliseconds;
                watch.Restart();
                VehicleWorld.StoreMotions(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Telemetry, 0, count);
                VehicleWorld.Wake(ref fleet.World, fleet.BodyIds, fleet.Telemetry);
                VehicleWorld.ApplyReactions(ref fleet.World, fleet.Specs, fleet.Telemetry, fleet.Contacts);
                if (solver)
                {
                    fleet.World.FixedDelta = Dt;
                    fleet.World.Step();
                }
                else
                {
                    WorldFleet.IntegrateAll(ref fleet.World, Dt);
                }

                watch.Stop();
                rest += watch.Elapsed.TotalMilliseconds;
            }

            Console.WriteLine($"    one core split: broadphase {broadphase / 20,7:F3} ms  vehicles {vehicles / 20,7:F3} ms  store, pushes, {(solver ? "World.Step" : "integrate")} {rest / 20,7:F3} ms");
            Array.Sort(samples);
            double median = samples[frames / 2];
            Console.WriteLine($"{count,10:N0} vehicles  median {median,9:F3} ms/frame  best {samples[0],9:F3} ms  {median * 1e6 / count,8:F1} ns/vehicle  grounded wheels {grounded}/{fleet.Contacts.Length}  warm alloc {(parallel ? "n/a" : bytes + " B")}  digest {fleet.Digest():X16}");
        }

        static void Inputs(VehicleInput[] inputs, int frame, bool parked)
        {
            if (parked)
            {
                Array.Clear(inputs, 0, inputs.Length);
            }
            else
            {
                DriveInputs(inputs, frame);
            }
        }

        static void DriveInputs(VehicleInput[] inputs, int frame)
        {
            for (int v = 0; v < inputs.Length; v++)
            {
                ref VehicleInput input = ref inputs[v];
                int phase = (frame + v * 13) % 240;
                input.Throttle = phase < 150 ? 1f : 0f;
                input.Brake = phase >= 200 ? 0.6f : 0f;
                input.Steering = ((v & 3) - 1.5f) * 0.4f;
            }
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
