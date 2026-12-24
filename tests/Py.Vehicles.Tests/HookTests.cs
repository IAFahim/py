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

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void WheelsReportTheSurfaceOfTheMeshTriangle(bool shapeCast)
        {
            using WorldFleet fleet = new WorldFleet(1, shapeWheels: shapeCast);
            ushort mud = fleet.World.AddMaterial(Material.Default);
            int mesh = fleet.World.Shapes.AddMesh(
                [new(-12, 0, -12), new(0, 0, 12), new(12, 0, -12)],
                [0, 1, 2], [mud]);
            Assert.True(fleet.World.TrySetCollider(fleet.Ground, mesh, 0, Filter.Default));
            for (int f = 0; f < 10; f++) fleet.Step(Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal((uint)mud, fleet.Contacts[w].Surface);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void WheelsReportTheSurfacesOfTheirHeightfieldCells(bool shapeCast)
        {
            using WorldFleet fleet = new WorldFleet(1, shapeWheels: shapeCast);
            ushort mud = fleet.World.AddMaterial(Material.Default);
            ushort grass = fleet.World.AddMaterial(Material.Default);
            int shape = fleet.World.Shapes.AddHeightfield([0, 0, 0, 0, 0, 0], 3, 2, new V3(4, 1, 8), [mud, grass]);
            Assert.True(fleet.World.TrySetCollider(fleet.Ground, shape, 0, Filter.Default));
            fleet.World.BodyRef(fleet.Ground).Pose = new Pose(Q.Identity, new V3(-4, 0, -4));
            for (int f = 0; f < 10; f++) fleet.Step(Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal((uint)(w % 2 == 0 ? mud : grass), fleet.Contacts[w].Surface);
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
            VehicleWorld.Store(ref fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.Telemetry, 0, 2);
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

        static float BrakingDistance(float grip)
        {
            using WorldFleet fleet = new WorldFleet(1);
            ushort ice = fleet.World.AddMaterial(new Material { Response = CollisionResponse.Collide });
            fleet.World.BodyRef(fleet.Ground).Material = ice;
            fleet.SurfaceGrip = new float[ice + 1];
            for (int i = 0; i <= ice; i++)
            {
                fleet.SurfaceGrip[i] = 1f;
            }

            fleet.SurfaceGrip[ice] = grip;
            fleet.Specs[0].DragCoefficient = 0f;
            fleet.Specs[0].DownforceCoefficient = 0f;
            fleet.Specs[0].MaxBrakeTorque = 40000f;
            for (int f = 0; f < 60; f++)
            {
                fleet.Step(Dt);
            }

            ref Motion motion = ref fleet.Motion(0);
            V3 forward = fleet.Body(0).Pose.rot * V3.Forward;
            motion.Linear = forward * 20f;
            for (int w = 0; w < 4; w++)
            {
                fleet.Wheels[w].AngularVelocity = 20f / fleet.WheelSpecs[w].Radius;
            }

            V3 start = fleet.Body(0).Pose.pos;
            fleet.Inputs[0].Brake = 1f;
            for (int f = 0; f < 1200 && M.Dot(fleet.Motion(0).Linear, forward) > 0.05f; f++)
            {
                fleet.Step(Dt);
            }

            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(grip, fleet.Contacts[w].Grip, 4);
            }

            return M.Dot(fleet.Body(0).Pose.pos - start, forward);
        }

        [Fact]
        public void TheSurfaceGripTableScalesTyreFriction()
        {
            float dry = BrakingDistance(1f);
            float ice = BrakingDistance(0.25f);
            float expected = 20f * 20f / (2f * 9.81f);
            Assert.InRange(dry, expected * 0.8f, expected * 1.3f);
            Assert.InRange(ice / dry, 4f * 0.85f, 4f * 1.15f);
        }
    }
}
