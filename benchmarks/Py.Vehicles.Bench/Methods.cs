using System;
using System.Diagnostics;
using System.Threading;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    public static unsafe partial class Methods
    {
        const float Dt = 1f / 60f;
        const int Cars = 1024;
        const int Wheels = Cars * VehiclePresets.CarWheelCount;
        const int Rounds = 41;
        static float sink;

        interface IOp
        {
            void Reset();
            int Run();
        }

        sealed class Scene
        {
            public readonly Fleet Fleet;
            public readonly Fleet Saved;
            public readonly VehicleSimulation.WheelFrame[] Frames = new VehicleSimulation.WheelFrame[Wheels];
            public readonly WheelSpin[] Spins = new WheelSpin[Wheels];
            public readonly float[] SpinStart = new float[Wheels];
            public readonly WheelSpin[] Brakes = new WheelSpin[Wheels];
            public readonly float[] BrakeStart = new float[Wheels];
            public readonly float[] Inputs = new float[Wheels];

            public Scene(int substeps)
            {
                Fleet = new Fleet(Cars);
                Saved = new Fleet(Cars);
                for (int v = 0; v < Cars; v++)
                {
                    Fleet.Specs[v].Substeps = substeps;
                    Saved.Specs[v].Substeps = substeps;
                }

                PlaneGround ground = PlaneGround.Flat;
                for (int frame = 0; frame < 90; frame++)
                {
                    for (int v = 0; v < Cars; v++)
                    {
                        ref VehicleInput input = ref Fleet.Inputs[v];
                        input.Throttle = ((frame + v) % 120) < 80 ? 1f : 0f;
                        input.Brake = ((frame + v) % 120) >= 100 ? 0.6f : 0f;
                        input.Steering = ((v & 3) - 1.5f) * 0.4f;
                    }

                    Fleet.Step(ref ground, Dt);
                }

                Copy(Fleet, Saved);
                PrepareFrames();
                ulong s = 0x9E3779B97F4A7C15ul;
                for (int i = 0; i < Wheels; i++)
                {
                    Spins[i] = MakeSpin(ref s, false, out SpinStart[i]);
                    Brakes[i] = MakeSpin(ref s, true, out BrakeStart[i]);
                    Inputs[i] = Next(ref s);
                }
            }

            public void Restore() => Copy(Saved, Fleet);

            public void PrepareFrames()
            {
                PlaneGround ground = PlaneGround.Flat;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleSpec spec = ref Fleet.Specs[v];
                    VehicleTelemetry telemetry = default;
                    VehicleSimulation.Prepare(
                        ref Fleet.Bodies[v], -1, ref Fleet.States[v], in spec, in Fleet.Inputs[v],
                        Fleet.Wheels.AsSpan(spec.FirstWheel, spec.WheelCount),
                        Fleet.WheelSpecs.AsSpan(spec.FirstWheel, spec.WheelCount),
                        Fleet.Contacts.AsSpan(spec.FirstWheel, spec.WheelCount),
                        Frames.AsSpan(spec.FirstWheel, spec.WheelCount),
                        Fleet.Table, ref ground, Dt, ref telemetry);
                }
            }

            static void Copy(Fleet from, Fleet to)
            {
                from.Bodies.CopyTo(to.Bodies, 0);
                from.States.CopyTo(to.States, 0);
                from.Wheels.CopyTo(to.Wheels, 0);
                from.Contacts.CopyTo(to.Contacts, 0);
                from.Inputs.CopyTo(to.Inputs, 0);
            }
        }

        static float Next(ref ulong s)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return (s >> 40) * (1f / 16777216f);
        }

        static WheelSpin MakeSpin(ref ulong s, bool braking, out float angularVelocity)
        {
            float radius = 0.3f + Next(ref s) * 0.1f;
            float inverseInertia = 0.5f + Next(ref s);
            float sliceTime = Dt / 2f / VehicleSimulation.LongitudinalSlices;
            float speed = (Next(ref s) * 2f - 1f) * 40f;
            float slipSpeed = MathF.Max(MathF.Abs(speed), 1f);
            float load = 1000f + Next(ref s) * 5000f;
            FrictionCurve curve = FrictionCurve.Road;
            WheelSpin spin;
            spin.Radius = radius;
            spin.SpeedLongitudinal = speed;
            spin.MotorIncrement = braking ? 0f : (Next(ref s) * 2f - 1f) * 2000f * inverseInertia * sliceTime;
            spin.BrakeIncrement = braking ? Next(ref s) * 50f * inverseInertia * sliceTime : 0f;
            spin.FrictionToAngular = radius * inverseInertia * sliceTime;
            spin.PeakSpeed = curve.PeakSlip * slipSpeed;
            spin.TailSpeed = curve.TailSlip * slipSpeed;
            spin.PeakForce = curve.PeakGrip * load;
            spin.TailForce = curve.TailGrip * load;
            spin.RiseSlope = spin.PeakForce / spin.PeakSpeed;
            spin.FallSlope = (spin.TailForce - spin.PeakForce) / (spin.TailSpeed - spin.PeakSpeed);
            spin.StopScale = 1f / (radius * spin.FrictionToAngular);
            spin.Grounded = true;
            spin.Braking = braking;
            spin.CurveValid = true;
            angularVelocity = (speed + (Next(ref s) * 2f - 1f) * 0.6f * slipSpeed) / radius;
            return spin;
        }

        public static int Run(string filter)
        {
            Scene two = new Scene(2);
            Scene twelve = new Scene(12);
            Scene one = new Scene(1);
            Console.WriteLine($"per call, median of {Rounds} rounds over {Cars} cars ({Wheels} wheels), mid-drive on a flat plane");
            Console.WriteLine($"{"method",-40} {"ns",9} {"per",-14} {"bytes",6}");
            Report(filter, "VehicleSimulation.Step 2 substeps", "vehicle", new StepOp { S = two });
            Report(filter, "VehicleSimulation.Step 12 substeps", "vehicle", new StepOp { S = twelve });
            Report(filter, "VehicleSimulation.Prepare", "vehicle", new PrepareOp { S = two });
            Report(filter, "VehicleSimulation.Rest", "vehicle", new RestOp { S = two });
            Report(filter, "VehicleSimulation.CastWheel plane", "wheel", new CastOp { S = two });
            Report(filter, "VehicleSimulation.UpdateFrame", "wheel", new FrameOp { S = two });
            Report(filter, "VehicleSimulation.Control", "vehicle", new ControlOp { S = two });
            Report(filter, "VehicleSimulation.Solve 1 substep", "vehicle", new SolveOp { S = one });
            Report(filter, "VehicleSimulation.Spin closed drive", "wheel", new SpinOp { S = two, Closed = true });
            Report(filter, "VehicleSimulation.Spin sliced drive", "wheel", new SpinOp { S = two, Closed = false });
            Report(filter, "VehicleSimulation.Spin closed brake", "wheel", new SpinOp { S = two, Closed = true, Brake = true });
            Report(filter, "VehicleSimulation.Spin sliced brake", "wheel", new SpinOp { S = two, Closed = false, Brake = true });
            Report(filter, "VehicleSimulation.SampleCurve", "call", new CurveOp { S = two });
            Report(filter, "VehicleSimulation.ShiftInto", "call", new ShiftOp { S = two });
            Report(filter, "VehicleSimulation.WheelPose", "wheel", new PoseOp { S = two });
            Report(filter, "FrictionCurve.Evaluate", "call", new FrictionOp { S = two });
            Report(filter, "VehicleBody.EffectiveMass", "call", new MassOp { S = two });
            Report(filter, "VehicleBody.ApplyImpulse", "call", new ImpulseOp { S = two });
            Report(filter, "VehicleDigest.Of", "vehicle", new DigestOp { S = two });
            Report(filter, "VehicleBatch.ApplyReactions", "wheel", new ReactionOp { S = two });
            Report(filter, "M.Atan2", "call", new AtanOp { S = two });
            Report(filter, "M.AxisAngle", "call", new AxisOp { S = two });
            Report(filter, "Q * V3", "call", new RotateOp { S = two });
            RunApi(filter, two);
            RunRace(filter);
            Console.WriteLine($"sink {sink} {hashSink}");
            return 0;
        }

        static void Report<T>(string filter, string name, string per, T op)
            where T : struct, IOp
        {
            if (filter.Length > 0 && name.IndexOf(filter, StringComparison.OrdinalIgnoreCase) < 0)
            {
                return;
            }

            Span<double> samples = stackalloc double[Rounds];
            long warmUntil = Stopwatch.GetTimestamp() + Stopwatch.Frequency / 2;
            for (int warm = 0; warm < 30 || Stopwatch.GetTimestamp() < warmUntil; warm++)
            {
                op.Reset();
                op.Run();
            }

            Thread.Sleep(250);
            for (int warm = 0; warm < 10; warm++)
            {
                op.Reset();
                op.Run();
            }

            long allocated = GC.GetAllocatedBytesForCurrentThread();
            int items = 1;
            for (int round = 0; round < Rounds; round++)
            {
                op.Reset();
                long start = Stopwatch.GetTimestamp();
                items = op.Run();
                long end = Stopwatch.GetTimestamp();
                samples[round] = (end - start) * 1e9 / Stopwatch.Frequency / items;
            }

            allocated = GC.GetAllocatedBytesForCurrentThread() - allocated;
            samples.Sort();
            Console.WriteLine($"{name,-40} {samples[Rounds / 2],9:F1} {per,-14} {allocated,6}");
        }

        struct StepOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                PlaneGround ground = PlaneGround.Flat;
                Fleet f = S.Fleet;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleSpec spec = ref f.Specs[v];
                    f.Telemetry[v] = VehicleSimulation.Step(
                        ref f.Bodies[v], -1, ref f.States[v], in spec, in f.Inputs[v],
                        f.Wheels.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.WheelSpecs.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Contacts.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Table, ref ground, f.Gravity, Dt);
                }

                return Cars;
            }
        }

        struct RestOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                PlaneGround ground = PlaneGround.Flat;
                Fleet f = S.Fleet;
                int resting = 0;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleSpec spec = ref f.Specs[v];
                    VehicleInput idle = f.Inputs[v];
                    idle.Throttle = 0f;
                    idle.Brake = 0f;
                    resting += VehicleSimulation.Rest(
                        ref f.Bodies[v], -1, ref f.States[v], in spec, in idle,
                        f.Wheels.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.WheelSpecs.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Contacts.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Table, ref ground, 0.0125f, Dt, out f.Telemetry[v]) ? 1 : 0;
                }

                sink += resting;
                return Cars;
            }
        }

        struct PrepareOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                S.PrepareFrames();
                return Cars;
            }
        }

        struct CastOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                PlaneGround ground = PlaneGround.Flat;
                Fleet f = S.Fleet;
                VehicleSimulation.WheelFrame[] frames = S.Frames;
                for (int v = 0; v < Cars; v++)
                {
                    int first = f.Specs[v].FirstWheel;
                    for (int i = first; i < first + VehiclePresets.CarWheelCount; i++)
                    {
                        VehicleSimulation.CastWheel(ref f.Bodies[v], -1, ref f.Wheels[i], in f.WheelSpecs[i], ref f.Contacts[i], ref frames[i], ref ground);
                    }
                }

                return Wheels;
            }
        }

        struct FrameOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                VehicleSimulation.WheelFrame[] frames = S.Frames;
                for (int v = 0; v < Cars; v++)
                {
                    int first = f.Specs[v].FirstWheel;
                    for (int i = first; i < first + VehiclePresets.CarWheelCount; i++)
                    {
                        VehicleSimulation.UpdateFrame(in f.Bodies[v], in f.Wheels[i], in f.WheelSpecs[i], ref frames[i]);
                    }
                }

                return Wheels;
            }
        }

        struct ControlOp : IOp
        {
            public Scene S;

            public void Reset()
            {
                S.Restore();
                S.PrepareFrames();
                S.Restore();
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleSpec spec = ref f.Specs[v];
                    VehicleTelemetry telemetry = default;
                    VehicleSimulation.Control(
                        ref f.Bodies[v], ref f.States[v], in spec, in f.Inputs[v],
                        f.Wheels.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.WheelSpecs.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Contacts.AsSpan(spec.FirstWheel, spec.WheelCount),
                        S.Frames.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Table, Dt, ref telemetry);
                    sink += telemetry.EngineTorque;
                }

                return Cars;
            }
        }

        struct SolveOp : IOp
        {
            public Scene S;

            public void Reset()
            {
                S.Restore();
                S.PrepareFrames();
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleSpec spec = ref f.Specs[v];
                    VehicleSimulation.Solve(
                        ref f.Bodies[v], in spec,
                        f.Wheels.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.WheelSpecs.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Contacts.AsSpan(spec.FirstWheel, spec.WheelCount),
                        S.Frames.AsSpan(spec.FirstWheel, spec.WheelCount),
                        f.Gravity, Dt);
                }

                return Cars;
            }
        }

        struct SpinOp : IOp
        {
            public Scene S;
            public bool Closed;
            public bool Brake;

            public void Reset()
            {
            }

            public int Run()
            {
                WheelSpin[] spins = Brake ? S.Brakes : S.Spins;
                float[] starts = Brake ? S.BrakeStart : S.SpinStart;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    float w = starts[i];
                    total += VehicleSimulation.Spin(in spins[i], ref w, Closed) + w;
                }

                sink += total;
                return Wheels;
            }
        }

        struct CurveOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] table = S.Fleet.Table;
                int start = S.Fleet.Specs[0].TorqueCurveStart;
                int count = S.Fleet.Specs[0].TorqueCurveCount;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleSimulation.SampleCurve(table, start, count, S.Inputs[i]);
                }

                sink += total;
                return Wheels;
            }
        }

        struct ShiftOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                VehicleState state = default;
                VehicleTelemetry telemetry = default;
                ref VehicleSpec spec = ref S.Fleet.Specs[0];
                for (int i = 0; i < Wheels; i++)
                {
                    VehicleSimulation.ShiftInto(ref state, in spec, (i % 7) - 1, S.Fleet.Table, ref telemetry);
                }

                sink += state.GearRatio;
                return Wheels;
            }
        }

        struct PoseOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int v = 0; v < Cars; v++)
                {
                    int first = f.Specs[v].FirstWheel;
                    for (int i = first; i < first + VehiclePresets.CarWheelCount; i++)
                    {
                        VehicleSimulation.WheelPose(in f.Bodies[v], in f.WheelSpecs[i], in f.Wheels[i], out V3 position, out Q rotation);
                        total += position.y + rotation.w;
                    }
                }

                sink += total;
                return Wheels;
            }
        }

        struct FrictionOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                FrictionCurve curve = FrictionCurve.Road;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += curve.Evaluate(S.Inputs[i]);
                }

                sink += total;
                return Wheels;
            }
        }

        struct MassOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    total += body.EffectiveMass(S.Frames[i].Forward, S.Frames[i].Tread, body.Position);
                }

                sink += total;
                return Wheels;
            }
        }

        struct ImpulseOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    body.ApplyImpulse(S.Frames[i].Forward * 0.001f, S.Frames[i].Tread, body.Position);
                }

                return Wheels;
            }
        }

        struct DigestOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                sink += VehicleDigest.Of(S.Fleet.Bodies, S.Fleet.States, S.Fleet.Wheels);
                return Cars;
            }
        }

        struct ReactionOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                ImpulseTotal total = default;
                VehicleBatch.ApplyReactions(S.Fleet.Contacts, ref total);
                sink += total.Linear.y;
                return Wheels;
            }
        }

        struct AtanOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float total = 0f;
                float[] inputs = S.Inputs;
                for (int i = 0; i < Wheels; i++)
                {
                    total += M.Atan2(inputs[i] - 0.5f, inputs[(i + 1) & (Wheels - 1)]);
                }

                sink += total;
                return Wheels;
            }
        }

        struct AxisOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float total = 0f;
                float[] inputs = S.Inputs;
                for (int i = 0; i < Wheels; i++)
                {
                    total += M.AxisAngle(V3.Up, inputs[i]).w;
                }

                sink += total;
                return Wheels;
            }
        }

        struct RotateOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float total = 0f;
                Fleet f = S.Fleet;
                for (int i = 0; i < Wheels; i++)
                {
                    total += (f.Bodies[i >> 2].Rotation * S.Frames[i].Forward).x;
                }

                sink += total;
                return Wheels;
            }
        }
    }
}
