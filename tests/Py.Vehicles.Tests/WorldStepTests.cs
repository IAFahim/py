using System;
using Py.Vehicles;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class WorldStepTests
    {
        const float Dt = 1f / 60f;

        static WorldFleet Make(int count, bool addGround = true)
        {
            WorldFleet fleet = new WorldFleet(count, addGround: addGround);
            fleet.UseWorldStep = true;
            return fleet;
        }

        static void Run(WorldFleet fleet, float seconds, bool parallel = false)
        {
            int steps = (int)MathF.Round(seconds / Dt);
            for (int i = 0; i < steps; i++)
            {
                fleet.Step(Dt, parallel);
            }
        }

        static float Upright(WorldFleet fleet, int v) => (fleet.Body(v).Pose.rot * V3.Up).y;

        [Fact]
        public void ACarRestsOnStaticGroundUnderTheWorldSolver()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            V3 settled = fleet.Body(0).Pose.pos;
            Run(fleet, 1f);
            float drift = M.Length(fleet.Body(0).Pose.pos - settled);
            Assert.True(drift < 0.002f, drift.ToString());
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal(fleet.Ground, fleet.Contacts[w].Body);
                Assert.InRange(0.3f - fleet.Wheels[w].SuspensionLength, 0.04f, 0.16f);
            }

            Assert.True(Upright(fleet, 0) > 0.999f, Upright(fleet, 0).ToString());
            Assert.True(fleet.World.ManifoldCount == 0, fleet.World.ManifoldCount.ToString());
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RemovingWheelSteeringLimitClearsPreviousWorldAngle(bool shapeWheels)
        {
            using WorldFleet fleet = new WorldFleet(1, shapeWheels: shapeWheels);
            fleet.UseWorldStep = true;
            fleet.Specs[0].SteerSpeed = 0f;
            fleet.Specs[0].SteerSensitivityHighSpeed = 1f;
            fleet.Inputs[0].Steering = 1f;
            fleet.Step(Dt);
            Assert.True(fleet.Wheels[0].SteerAngle > 0f);
            Assert.True(fleet.Wheels[1].SteerAngle > 0f);
            fleet.WheelSpecs[0].MaxSteerAngle = 0f;
            fleet.Step(Dt);
            Assert.Equal(0f, fleet.Wheels[0].SteerAngle);
            Assert.True(fleet.Wheels[1].SteerAngle > 0f);
            fleet.Inputs[0].Steering = -1f;
            fleet.Step(Dt);
            Assert.Equal(0f, fleet.Wheels[0].SteerAngle);
            Assert.True(fleet.Wheels[1].SteerAngle < 0f);
        }

        [Fact]
        public void ACarDrivesForwardUnderTheWorldSolver()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 1f);
            fleet.Inputs[0].Throttle = 1f;
            Run(fleet, 5f);
            Assert.True(fleet.Motion(0).Linear.z > 8f, fleet.Motion(0).Linear.ToString());
            Assert.InRange(fleet.Motion(0).Linear.x, -0.2f, 0.2f);
            Assert.True(Upright(fleet, 0) > 0.99f);
        }

        [Fact]
        public void ACarPushesAFreeCrateAlongTheGround()
        {
            using WorldFleet fleet = Make(1);
            int box = fleet.World.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.5f, 0.5f), Q.Identity);
            int crate = fleet.World.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 4f)), 150f, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            Run(fleet, 1f);
            float start = fleet.World.BodyRef(crate).Pose.pos.z;
            fleet.Inputs[0].Throttle = 0.6f;
            Run(fleet, 4f);
            float moved = fleet.World.BodyRef(crate).Pose.pos.z - start;
            Assert.True(moved > 1f, moved.ToString());
            Assert.True(fleet.Body(0).Pose.pos.z < fleet.World.BodyRef(crate).Pose.pos.z);
            Assert.True(Upright(fleet, 0) > 0.95f);
        }

        [Fact]
        public void ACarParksOnAFreeDynamicPlatformThatRestsOnTheGround()
        {
            using WorldFleet fleet = Make(1);
            int deck = fleet.World.Shapes.AddBox(V3.Zero, new V3(4f, 0.25f, 4f), Q.Identity);
            int platform = fleet.World.AddDynamic(deck, new Pose(Q.Identity, new V3(0f, 0.25f, 0f)), 4000f, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            fleet.Body(0).Pose.pos.y += 0.5f;
            Run(fleet, 3f);
            V3 car = fleet.Body(0).Pose.pos;
            V3 deckAt = fleet.World.BodyRef(platform).Pose.pos;
            Run(fleet, 1f);
            float carDrift = M.Length(fleet.Body(0).Pose.pos - car);
            float deckDrift = M.Length(fleet.World.BodyRef(platform).Pose.pos - deckAt);
            Assert.True(carDrift < 0.002f, carDrift.ToString());
            Assert.True(deckDrift < 0.002f, deckDrift.ToString());
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal(platform, fleet.Contacts[w].Body);
            }

            Assert.InRange(fleet.World.BodyRef(platform).Pose.pos.y, 0.2f, 0.27f);
        }

        [Fact]
        public void ParallelVehicleStepsGiveTheSameWorld()
        {
            using WorldFleet serial = Make(16);
            using WorldFleet parallel = Make(16);
            for (int i = 0; i < 240; i++)
            {
                for (int v = 0; v < 16; v++)
                {
                    float throttle = ((i / 30 + v) & 1) == 0 ? 0.8f : 0f;
                    float steer = ((i / 45 + v) % 3) - 1f;
                    serial.Inputs[v].Throttle = throttle;
                    parallel.Inputs[v].Throttle = throttle;
                    serial.Inputs[v].Steering = steer;
                    parallel.Inputs[v].Steering = steer;
                }

                serial.Step(Dt);
                parallel.Step(Dt, true);
            }

            Assert.Equal(serial.Digest(), parallel.Digest());
        }
    }
}
