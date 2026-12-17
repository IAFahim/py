using System;
using System.Runtime.InteropServices;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class LaneTests
    {
        const float Dt = 1f / 60f;

        static uint Hash(uint x)
        {
            x ^= x >> 16;
            x *= 0x7feb352dU;
            x ^= x >> 15;
            x *= 0x846ca68bU;
            x ^= x >> 16;
            return x;
        }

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

        static bool Same(float a, float b) =>
            BitConverter.SingleToInt32Bits(a) == BitConverter.SingleToInt32Bits(b) || (float.IsNaN(a) && float.IsNaN(b));

        static bool Same<T>(T[] a, T[] b)
            where T : unmanaged =>
            MemoryMarshal.AsBytes(a.AsSpan()).SequenceEqual(MemoryMarshal.AsBytes(b.AsSpan()));

        static float Sample(Random random)
        {
            switch (random.Next(8))
            {
                case 0:
                    return 0f;
                case 1:
                    return -0f;
                case 2:
                    return (float)(random.NextDouble() * 2.0 - 1.0) * 1e-6f;
                case 3:
                    return (float)(random.NextDouble() * 2.0 - 1.0) * 1e6f;
                default:
                    return (float)(random.NextDouble() * 2.0 - 1.0) * 50f;
            }
        }

        [Fact]
        public void FourLaneArctangentMatchesTheScalarOneBitForBit()
        {
            float[] edges = { 0f, -0f, 1f, -1f, 2.414213562373095f, -2.414213562373095f, 0.4142135623730950f, -0.4142135623730950f, float.PositiveInfinity, float.NegativeInfinity, float.NaN, float.Epsilon, -float.Epsilon, float.MaxValue, -float.MaxValue };
            for (int i = 0; i < edges.Length; i++)
            {
                for (int j = 0; j < edges.Length; j += 4)
                {
                    float x0 = edges[j];
                    float x1 = edges[Math.Min(j + 1, edges.Length - 1)];
                    float x2 = edges[Math.Min(j + 2, edges.Length - 1)];
                    float x3 = edges[Math.Min(j + 3, edges.Length - 1)];
                    var lane = Lanes.Atan2(Wide.Splat(edges[i]), Wide.Of(x0, x1, x2, x3));
                    Assert.True(Same(M.Atan2(edges[i], x0), Wide.Get(lane, 0)));
                    Assert.True(Same(M.Atan2(edges[i], x1), Wide.Get(lane, 1)));
                    Assert.True(Same(M.Atan2(edges[i], x2), Wide.Get(lane, 2)));
                    Assert.True(Same(M.Atan2(edges[i], x3), Wide.Get(lane, 3)));
                }
            }

            Random random = new Random(11);
            for (int i = 0; i < 200000; i++)
            {
                float y0 = Sample(random), y1 = Sample(random), y2 = Sample(random), y3 = Sample(random);
                float x0 = Sample(random), x1 = Sample(random), x2 = Sample(random), x3 = Sample(random);
                var lane = Lanes.Atan2(Wide.Of(y0, y1, y2, y3), Wide.Of(x0, x1, x2, x3));
                Assert.True(Same(M.Atan2(y0, x0), Wide.Get(lane, 0)));
                Assert.True(Same(M.Atan2(y1, x1), Wide.Get(lane, 1)));
                Assert.True(Same(M.Atan2(y2, x2), Wide.Get(lane, 2)));
                Assert.True(Same(M.Atan2(y3, x3), Wide.Get(lane, 3)));
            }
        }

        [Fact]
        public void AngleWrapMatchesTheRemainderBitForBit()
        {
            const float turn = M.TwoPi;
            float[] edges = { 0f, -0f, turn, -turn, 2f * turn, -2f * turn, 3f * turn, -3f * turn, float.Epsilon, -float.Epsilon, float.PositiveInfinity, float.NegativeInfinity, 1e9f, -1e9f };
            for (int i = 0; i < edges.Length; i++)
            {
                float edge = edges[i];
                Assert.True(Same(edge % turn, VehicleSimulation.WrapAngle(edge)));
                float above = MathF.BitIncrement(edge);
                float below = MathF.BitDecrement(edge);
                Assert.True(Same(above % turn, VehicleSimulation.WrapAngle(above)));
                Assert.True(Same(below % turn, VehicleSimulation.WrapAngle(below)));
            }

            Assert.True(float.IsNaN(VehicleSimulation.WrapAngle(float.NaN)));
            Random random = new Random(5);
            for (int i = 0; i < 500000; i++)
            {
                float angle = (float)(random.NextDouble() * 2.0 - 1.0) * (i % 3 == 0 ? 40f : 14f);
                Assert.True(Same(angle % turn, VehicleSimulation.WrapAngle(angle)));
            }
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(5)]
        [InlineData(12)]
        public void FourLaneSolverMatchesTheScalarSolverBitForBit(int substeps)
        {
            const int cars = 8;
            Fleet fleet = new Fleet(cars, 6f, default, 0.9f);
            PlaneGround ground = PlaneGround.Slope(0.03f);
            int checkedCount = 0;
            for (int frame = 0; frame < 240; frame++)
            {
                Drive(fleet, frame);
                if (frame % 7 == 0)
                {
                    for (int v = 0; v + 1 < cars; v += 2)
                    {
                        for (int count = 1; count <= 2 * VehiclePresets.CarWheelCount; count++)
                        {
                            Compare(fleet, v, count, substeps, frame, ref ground);
                            checkedCount++;
                        }
                    }
                }

                fleet.Step(ref ground, Dt);
            }

            Assert.True(checkedCount > 0);
        }

        static void Compare(Fleet fleet, int v, int count, int substeps, int frame, ref PlaneGround ground)
        {
            int wheelsPerCar = VehiclePresets.CarWheelCount;
            WheelState[] wheels = new WheelState[count];
            WheelSpec[] specs = new WheelSpec[count];
            WheelContact[] contacts = new WheelContact[count];
            for (int i = 0; i < count; i++)
            {
                int source = v * wheelsPerCar + i;
                wheels[i] = fleet.Wheels[source];
                specs[i] = fleet.WheelSpecs[source];
                contacts[i] = fleet.Contacts[source];
            }

            uint h = Hash((uint)(frame * 31 + v * 7 + count));
            if ((h & 3) == 0)
            {
                specs[(int)((h >> 2) % (uint)count)].SuspensionMaxLength = 0f;
            }

            if (((h >> 8) & 3) == 0)
            {
                specs[(int)((h >> 10) % (uint)count)].AxlePair = 99;
            }

            VehicleBody body = fleet.Bodies[v];
            VehicleState state = fleet.States[v];
            VehicleSpec spec = fleet.Specs[v];
            spec.Substeps = substeps;
            VehicleInput input = fleet.Inputs[v];
            VehicleTelemetry telemetry = default;
            VehicleSimulation.WheelFrame[] frames = new VehicleSimulation.WheelFrame[count];
            VehicleSimulation.Prepare(ref body, v, ref state, in spec, in input, wheels, specs, contacts, frames, fleet.Table, ref ground, Dt, ref telemetry);

            VehicleBody[] scalarBody = { body };
            WheelState[] scalarWheels = (WheelState[])wheels.Clone();
            WheelContact[] scalarContacts = (WheelContact[])contacts.Clone();
            VehicleSimulation.WheelFrame[] scalarFrames = (VehicleSimulation.WheelFrame[])frames.Clone();
            VehicleSimulation.SolveScalar(ref scalarBody[0], in spec, scalarWheels, specs, scalarContacts, scalarFrames, fleet.Gravity, Dt);

            VehicleBody[] laneBody = { body };
            WheelState[] laneWheels = (WheelState[])wheels.Clone();
            WheelContact[] laneContacts = (WheelContact[])contacts.Clone();
            VehicleSimulation.WheelFrame[] laneFrames = (VehicleSimulation.WheelFrame[])frames.Clone();
            VehicleSimulation.SolveLanes(ref laneBody[0], in spec, laneWheels, specs, laneContacts, laneFrames, fleet.Gravity, Dt);

            Assert.True(Same(scalarBody, laneBody), $"body differs at frame {frame}, car {v}, {count} wheels");
            Assert.True(Same(scalarWheels, laneWheels), $"wheels differ at frame {frame}, car {v}, {count} wheels");
            Assert.True(Same(scalarContacts, laneContacts), $"contacts differ at frame {frame}, car {v}, {count} wheels");
            Assert.True(Same(scalarFrames, laneFrames), $"frames differ at frame {frame}, car {v}, {count} wheels");
        }
    }
}
