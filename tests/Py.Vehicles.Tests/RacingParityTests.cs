using System;
using Py.Vehicles.Testing;
using Xunit;
using Xunit.Abstractions;

namespace Py.Vehicles.Tests
{
    public unsafe class RacingParityTests
    {
        const float Dt = NetScene.Dt;
        readonly ITestOutputHelper output;

        public RacingParityTests(ITestOutputHelper output) => this.output = output;

        static float Speed(ref VehicleSim sim) => M.Dot(sim.World.MotionRef(sim.BodyIds.Ptr[0]).Linear, sim.CarPose(0).rot * V3.Forward);

        static float Upright(ref VehicleSim sim) => M.Dot(sim.CarPose(0).rot * V3.Up, V3.Up);

        static void Drive(ref VehicleSim sim, float throttle, float brake, float steering)
        {
            ref VehicleInput input = ref sim.Inputs.Ptr[0];
            input.Throttle = throttle;
            input.Brake = brake;
            input.Steering = steering;
            sim.Step();
        }

        [Fact]
        public void TheSampleCarAcceleratesToARevLimitedTopSpeedAndBrakesToAStop()
        {
            var sim = NetScene.Build(1, racing: true);
            for (int i = 0; i < 60; i++) Drive(ref sim, 0f, 0f, 0f);
            float rest = sim.CarPose(0).pos.y;
            for (int w = 0; w < 4; w++) Assert.InRange(sim.Wheels.Ptr[w].SuspensionLength, 0.02f, 0.09f);
            Assert.InRange(rest, 0.6f, 1.3f);
            int tick = 0;
            float to100 = -1f;
            float minUp = 1f;
            for (; tick < 60 * 60; tick++)
            {
                Drive(ref sim, 1f, 0f, 0f);
                minUp = MathF.Min(minUp, Upright(ref sim));
                if (to100 < 0f && Speed(ref sim) >= 100f / 3.6f) to100 = (tick + 1) * Dt;
            }

            float top = Speed(ref sim);
            float earlier = 0f;
            for (int i = 0; i < 300; i++)
            {
                Drive(ref sim, 1f, 0f, 0f);
                earlier = i == 0 ? Speed(ref sim) : earlier;
            }

            float later = Speed(ref sim);
            VehicleState state = sim.States.Ptr[0];
            float limit = sim.Specs.Ptr[0].EngineMaxAngularVelocity / (1.7f * 3f) * 0.5f;
            output.WriteLine($"rest height {rest:F3} m, 0-100 km/h {to100:F2} s, speed after 60 s {top * 3.6f:F1} km/h, gear {state.Gear}, engine {state.EngineAngularVelocity / VehiclePresets.RpmToAngular:F0} rpm, rev-limited top {limit * 3.6f:F1} km/h, lowest upright {minUp:F4}");
            Assert.InRange(to100, 1.5f, 8f);
            Assert.Equal(6, state.Gear);
            Assert.True(top < limit * 1.02f, $"top {top} limit {limit}");
            Assert.True(top > limit * 0.85f, $"top {top} limit {limit}");
            Assert.True(MathF.Abs(later - earlier) < 0.01f * top, $"{earlier} -> {later}");
            Assert.True(minUp > 0.99f);

            var braking = NetScene.Build(1, racing: true);
            while (Speed(ref braking) < 100f / 3.6f) Drive(ref braking, 1f, 0f, 0f);
            V3 start = braking.CarPose(0).pos;
            float stopTime = -1f;
            for (int i = 0; i < 600 && stopTime < 0f; i++)
            {
                Drive(ref braking, 0f, 1f, 0f);
                if (Speed(ref braking) < 0.1f) stopTime = (i + 1) * Dt;
            }

            float distance = M.Length(braking.CarPose(0).pos - start);
            for (int i = 0; i < 120; i++) Drive(ref braking, 0f, 0f, 0f);
            output.WriteLine($"100-0 km/h: {stopTime:F2} s over {distance:F1} m");
            Assert.InRange(stopTime, 0.5f, 5f);
            Assert.InRange(distance, 5f, 60f);
            Assert.True(MathF.Abs(Speed(ref braking)) < 0.1f);
            sim.Dispose();
            braking.Dispose();
        }

        [Fact]
        public void TheSampleCarTurnsAtModerateSpeedWithoutRollingOver()
        {
            var sim = NetScene.Build(1, racing: true);
            while (Speed(ref sim) < 60f / 3.6f) Drive(ref sim, 1f, 0f, 0f);
            Q heading = sim.CarPose(0).rot;
            float minUp = 1f;
            float turned = 0f;
            V3 lastForward = heading * V3.Forward;
            float minSpeed = float.MaxValue;
            for (int i = 0; i < 300; i++)
            {
                float speed = Speed(ref sim);
                minSpeed = MathF.Min(minSpeed, speed);
                Drive(ref sim, speed < 60f / 3.6f ? 0.6f : 0f, 0f, 1f);
                minUp = MathF.Min(minUp, Upright(ref sim));
                V3 forward = sim.CarPose(0).rot * V3.Forward;
                turned += M.Atan2(M.Cross(lastForward, forward).y, M.Dot(lastForward, forward));
                lastForward = forward;
            }

            output.WriteLine($"turned {turned * 180f / M.Pi:F0} degrees in 5 s at about 60 km/h (lowest {minSpeed * 3.6f:F1} km/h), lowest upright {minUp:F4}");
            Assert.True(MathF.Abs(turned) > M.Pi, $"turned {turned}");
            Assert.True(minUp > 0.9f, $"upright {minUp}");
            sim.Dispose();
        }

        [Fact]
        public void TheSampleCarCrossesABumpyHeightfield()
        {
            var sim = NetScene.Build(1, terrain: true, racing: true);
            float minUp = 1f;
            float maxSpeed = 0f;
            for (int i = 0; i < 60 * 8; i++)
            {
                Drive(ref sim, i < 60 * 4 ? 0.7f : 0.3f, 0f, 0.15f * MathF.Sin(i * 0.02f));
                minUp = MathF.Min(minUp, Upright(ref sim));
                maxSpeed = MathF.Max(maxSpeed, Speed(ref sim));
                Assert.True(float.IsFinite(sim.CarPose(0).pos.y));
            }

            V3 p = sim.CarPose(0).pos;
            output.WriteLine($"bumpy track: travelled to ({p.x:F1}, {p.y:F2}, {p.z:F1}), top {maxSpeed * 3.6f:F0} km/h, lowest upright {minUp:F3}");
            Assert.True(p.z > 40f);
            Assert.True(minUp > 0.9f);
            Assert.InRange(p.y, 0.2f, 2.5f);
            sim.Dispose();
        }

        [Fact]
        public void TheSampleCarReplaysBitForBitThroughTheNetLoop()
        {
            var a = NetScene.Build(1, terrain: true, racing: true);
            var b = NetScene.Build(1, terrain: true, racing: true);
            int size = a.StateSize + 4096;
            byte[] storage = new byte[size + 64];
            fixed (byte* raw = storage)
            {
                byte* aligned = (byte*)(((long)raw + 63) & ~63L);
                for (int i = 0; i < 90; i++) Drive(ref a, 0.8f, 0f, 0.2f);
                int n = a.Capture(aligned, size);
                Assert.True(b.Restore(aligned, n));
                for (int i = 0; i < 120; i++)
                {
                    Drive(ref a, 0.8f, 0f, -0.2f);
                    Drive(ref b, 0.8f, 0f, -0.2f);
                    Assert.Equal(a.Digest(), b.Digest());
                }
            }

            a.Dispose();
            b.Dispose();
        }
    }
}
