using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class HookTests
    {
        const float Dt = 1f / 60f;

        [Fact]
        public void WheelsReportLandingOnceAndLiftingOnce()
        {
            Fleet fleet = new Fleet(1, height: 2f);
            PlaneGround ground = PlaneGround.Flat;
            int landed = 0;
            for (int f = 0; f < 120; f++)
            {
                fleet.Step(ref ground, Dt);
                for (int w = 0; w < 4; w++)
                {
                    if ((fleet.Contacts[w].Events & WheelEvents.Landed) != 0)
                    {
                        landed++;
                    }
                }
            }

            Assert.Equal(4, landed);
            NoGround air = default;
            fleet.Step(ref air, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(WheelEvents.Lifted, fleet.Contacts[w].Events);
                Assert.Equal(0, fleet.Wheels[w].Grounded);
            }

            fleet.Step(ref air, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(WheelEvents.None, fleet.Contacts[w].Events);
            }
        }

        [Fact]
        public void WheelsReportTheSurfaceOfTheGroundBody()
        {
            using WorldFleet fleet = new WorldFleet(1);
            ushort mud = fleet.World.AddMaterial(new Material { Response = CollisionResponse.Collide });
            fleet.World.BodyRef(fleet.Ground).Material = mud;
            for (int f = 0; f < 10; f++)
            {
                fleet.Step(Dt);
            }

            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal((uint)mud, fleet.Contacts[w].Surface);
            }
        }

        [Fact]
        public void ADisabledVehicleKeepsItsStateAndPushesNothing()
        {
            using WorldFleet fleet = new WorldFleet(2);
            for (int f = 0; f < 60; f++)
            {
                fleet.Step(Dt);
            }

            fleet.Specs[0].Disabled = 1;
            fleet.Inputs[0].Throttle = 1f;
            fleet.Inputs[1].Throttle = 1f;
            VehicleState state = fleet.States[0];
            WheelState wheel = fleet.Wheels[0];
            Motion motion = fleet.Motion(0);
            VehicleSpec spec = fleet.Specs[0];
            VehicleWorld.Step(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.States, fleet.Inputs, fleet.Wheels, fleet.WheelSpecs, fleet.Contacts, fleet.Telemetry, fleet.Table, Dt, 0, 2);
            VehicleWorld.Store(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, 0, 2);
            Assert.Equal(state, fleet.States[0]);
            Assert.Equal(wheel, fleet.Wheels[0]);
            Assert.Equal(motion.Linear, fleet.Motion(0).Linear);
            Assert.Equal(motion.Angular, fleet.Motion(0).Angular);
            for (int w = spec.FirstWheel; w < spec.FirstWheel + spec.WheelCount; w++)
            {
                Assert.Equal(0, fleet.Contacts[w].Grounded);
                Assert.Equal(-1, fleet.Contacts[w].Body);
            }

            Assert.True(fleet.Telemetry[1].EngineTorque > 0f);
        }
    }
}
