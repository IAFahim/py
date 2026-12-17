using System;
using System.Threading.Tasks;
using Py.Vehicles;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class DeterminismTests
    {
        const float Dt = 1f / 60f;

        static void Drive(Fleet fleet, int frame)
        {
            for (int v = 0; v < fleet.Count; v++)
            {
                uint h = Hash((uint)(frame * 7919 + v * 104729));
                ref VehicleInput input = ref fleet.Inputs[v];
                input.Throttle = (h & 3) == 0 ? 0f : ((h >> 2) & 255) / 255f;
                input.Brake = ((h >> 10) & 7) == 0 ? ((h >> 13) & 255) / 255f : 0f;
                input.Steering = (((h >> 21) & 255) / 127.5f) - 1f;
                input.Handbrake = ((h >> 29) & 7) == 0 ? 1f : 0f;
            }
        }

        static uint Hash(uint x)
        {
            x ^= x >> 16;
            x *= 0x7feb352dU;
            x ^= x >> 15;
            x *= 0x846ca68bU;
            x ^= x >> 16;
            return x;
        }

        static ulong RunStraight(int vehicles, int frames)
        {
            Fleet fleet = new Fleet(vehicles);
            PlaneGround ground = PlaneGround.Slope(0.03f);
            for (int f = 0; f < frames; f++)
            {
                Drive(fleet, f);
                fleet.Step(ref ground, Dt);
            }

            return fleet.Digest();
        }

        [Fact]
        public void TwoRunsWithTheSameInputsAreBitIdentical()
        {
            Assert.Equal(RunStraight(16, 600), RunStraight(16, 600));
        }

        [Fact]
        public void RewindAndResimulateEqualsAStraightRun()
        {
            const int vehicles = 32;
            const int frames = 480;
            ulong straight = RunStraight(vehicles, frames);

            Fleet fleet = new Fleet(vehicles);
            PlaneGround ground = PlaneGround.Slope(0.03f);
            uint seed = 12345;
            int frame = 0;
            Fleet.Snapshot[] history = new Fleet.Snapshot[frames + 1];
            while (frame < frames)
            {
                history[frame] = fleet.Capture();
                Drive(fleet, frame);
                fleet.Step(ref ground, Dt);
                frame++;
                seed = Hash(seed);
                if ((seed & 15) == 0 && frame > 1)
                {
                    int depth = 1 + (int)((seed >> 4) % (uint)Math.Min(frame, 30));
                    frame -= depth;
                    fleet.Restore(history[frame]);
                }
            }

            Assert.Equal(straight, fleet.Digest());
        }

        [Fact]
        public void ParallelStepsMatchASerialRun()
        {
            const int vehicles = 256;
            ulong serial = RunStraight(vehicles, 120);
            Fleet fleet = new Fleet(vehicles);
            PlaneGround ground = PlaneGround.Slope(0.03f);
            for (int f = 0; f < 120; f++)
            {
                Drive(fleet, f);
                Parallel.For(0, 8, chunk =>
                {
                    PlaneGround local = ground;
                    int size = vehicles / 8;
                    fleet.Step(ref local, Dt, chunk * size, chunk * size + size);
                });
            }

            Assert.Equal(serial, fleet.Digest());
        }

        [Fact]
        public void AWarmStepAllocatesNothing()
        {
            Fleet fleet = new Fleet(64);
            PlaneGround ground = PlaneGround.Flat;
            for (int f = 0; f < 30; f++)
            {
                Drive(fleet, f);
                fleet.Step(ref ground, Dt);
            }

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int f = 30; f < 330; f++)
            {
                Drive(fleet, f);
                fleet.Step(ref ground, Dt);
            }

            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        }

        [Fact]
        public void TheStateStaysFiniteUnderRandomInputs()
        {
            Fleet fleet = new Fleet(64);
            PlaneGround ground = PlaneGround.Slope(0.05f);
            for (int f = 0; f < 3600; f++)
            {
                Drive(fleet, f);
                fleet.Step(ref ground, Dt);
            }

            for (int v = 0; v < fleet.Count; v++)
            {
                VehicleBody body = fleet.Bodies[v];
                Assert.True(float.IsFinite(body.Position.x + body.Position.y + body.Position.z));
                Assert.True(float.IsFinite(M.Length(body.LinearVelocity)));
                Assert.True(M.Length(body.LinearVelocity) < 120f);
            }

            for (int w = 0; w < fleet.Wheels.Length; w++)
            {
                WheelState wheel = fleet.Wheels[w];
                Assert.True(float.IsFinite(wheel.AngularVelocity + wheel.SlipLateral + wheel.SlipLongitudinal + wheel.RotationAngle));
            }
        }

        [Fact]
        public void DeterministicTrigonometryIsAccurate()
        {
            for (int i = -2000; i <= 2000; i++)
            {
                float a = i * 0.005f;
                M.SinCos(a, out float s, out float c);
                Assert.True(MathF.Abs(s - MathF.Sin(a)) < 2e-6f, $"sin {a}");
                Assert.True(MathF.Abs(c - MathF.Cos(a)) < 2e-6f, $"cos {a}");
                float y = MathF.Sin(a * 0.37f);
                float x = MathF.Cos(a * 0.81f);
                Assert.True(MathF.Abs(M.Atan2(y, x) - MathF.Atan2(y, x)) < 2e-5f, $"atan2 {y} {x}");
            }
        }
    }
}
