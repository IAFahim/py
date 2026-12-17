using System;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class SpinTests
    {
        static WheelSpin Make(Random random, bool braking, float topSpeed, float spread, out float angularVelocity)
        {
            float radius = 0.3f + (float)random.NextDouble() * 0.1f;
            float inverseInertia = 0.5f + (float)random.NextDouble();
            float substeps = 1 + random.Next(24);
            float sliceTime = 1f / 60f / substeps / VehicleSimulation.LongitudinalSlices;
            float speed = ((float)random.NextDouble() * 2f - 1f) * topSpeed;
            float slipSpeed = MathF.Max(MathF.Abs(speed), 1f);
            float load = 1000f + (float)random.NextDouble() * 5000f;
            FrictionCurve curve = FrictionCurve.Road;
            WheelSpin spin;
            spin.Radius = radius;
            spin.SpeedLongitudinal = speed;
            spin.MotorIncrement = braking ? 0f : ((float)random.NextDouble() * 2f - 1f) * 2000f * inverseInertia * sliceTime;
            spin.BrakeIncrement = braking ? (float)random.NextDouble() * 50f * inverseInertia * sliceTime : 0f;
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
            angularVelocity = (speed + ((float)random.NextDouble() * 2f - 1f) * spread * slipSpeed) / radius;
            return spin;
        }

        [Theory]
        [InlineData(false, 40f, 0.15f)]
        [InlineData(true, 40f, 0.15f)]
        [InlineData(false, 1f, 0.15f)]
        [InlineData(true, 1f, 0.15f)]
        [InlineData(false, 40f, 3f)]
        [InlineData(true, 40f, 3f)]
        public void TheClosedFormMatchesTheSlices(bool braking, float topSpeed, float spread)
        {
            Random random = new Random(7);
            int closed = 0;
            for (int i = 0; i < 20000; i++)
            {
                WheelSpin spin = Make(random, braking, topSpeed, spread, out float start);
                float sliced = start;
                float solved = start;
                float slicedForce = VehicleSimulation.Spin(in spin, ref sliced, false);
                float solvedForce = VehicleSimulation.Spin(in spin, ref solved, true);
                if (solved != sliced || solvedForce != slicedForce)
                {
                    closed++;
                }

                Assert.InRange(solvedForce - slicedForce, -1e-3f * spin.PeakForce, 1e-3f * spin.PeakForce);
                Assert.InRange((solved - sliced) * spin.Radius, -1e-4f * spin.PeakSpeed - 1e-5f, 1e-4f * spin.PeakSpeed + 1e-5f);
            }

            Assert.True(closed > 1000);
        }
    }
}
