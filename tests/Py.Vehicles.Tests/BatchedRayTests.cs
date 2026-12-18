using System;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public unsafe class BatchedRayTests
    {
        const float Dt = 1f / 60f;
        const int Cars = 40;

        static WorldFleet Make()
        {
            WorldFleet fleet = new WorldFleet(Cars, spacing: 3f, addGround: false);
            for (int v = 0; v < Cars; v++)
            {
                Assert.Equal(v, fleet.BodyIds[v]);
                if (v % 5 == 4)
                {
                    fleet.World.BodyRef(fleet.BodyIds[v]).Pose.pos.y += 1.6f;
                    fleet.World.BodyRef(fleet.BodyIds[v]).Pose.pos.x -= 0.4f;
                }
            }

            int sphere = WheelShapes.AddRoundWheel(ref fleet.World.Shapes, 0.35f);
            for (int w = 0; w < fleet.WheelSpecs.Length; w++)
            {
                if ((w & 3) < 2 && (w / 4) % 3 == 1)
                {
                    fleet.WheelSpecs[w].Shape = sphere;
                }
            }

            const int Columns = 48;
            const int Rows = 96;
            const float Cell = 0.75f;
            V3[] vertices = new V3[(Columns + 1) * (Rows + 1)];
            int[] indices = new int[Columns * Rows * 6];
            for (int z = 0; z <= Rows; z++)
            {
                for (int x = 0; x <= Columns; x++)
                {
                    float height = ((x * 7 + z * 13) % 5) * 0.03f;
                    vertices[z * (Columns + 1) + x] = new V3(x * Cell - 6f, height, z * Cell - 6f);
                }
            }

            int n = 0;
            for (int z = 0; z < Rows; z++)
            {
                for (int x = 0; x < Columns; x++)
                {
                    int a = z * (Columns + 1) + x;
                    int c = a + Columns + 1;
                    indices[n++] = a;
                    indices[n++] = c;
                    indices[n++] = a + 1;
                    indices[n++] = a + 1;
                    indices[n++] = c;
                    indices[n++] = c + 1;
                }
            }

            int terrain = fleet.World.Shapes.AddMesh(vertices, indices);
            fleet.World.AddStatic(terrain, Pose.Identity, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            fleet.SurfaceGrip = new[] { 0.8f };
            fleet.UseWorldStep = true;
            return fleet;
        }

        static void Drive(WorldFleet fleet, int frame)
        {
            for (int v = 0; v < Cars; v++)
            {
                ref VehicleInput input = ref fleet.Inputs[v];
                input.Throttle = ((frame + v * 11) % 150) < 100 ? 1f : 0f;
                input.Brake = ((frame + v * 11) % 150) >= 130 ? 0.7f : 0f;
                input.Steering = ((v & 3) - 1.5f) * 0.3f;
            }
        }

        [Fact]
        public void BatchedWheelRaysGiveTheSameStepAsOneRayAtATime()
        {
            using WorldFleet fleet = Make();
            int wheelCount = fleet.Wheels.Length;
            VehicleBody[] chassis = new VehicleBody[Cars];
            VehicleState[] states = new VehicleState[Cars];
            WheelState[] wheels = new WheelState[wheelCount];
            WheelContact[] contacts = new WheelContact[wheelCount];
            VehicleTelemetry[] telemetry = new VehicleTelemetry[Cars];
            int onTerrain = 0;
            int onCars = 0;
            int byShape = 0;
            for (int frame = 0; frame < 240; frame++)
            {
                Drive(fleet, frame);
                fleet.World.UpdateBroadphase();
                fleet.States.CopyTo(states, 0);
                fleet.Wheels.CopyTo(wheels, 0);
                VehicleWorld.Load(in fleet.World, fleet.BodyIds, chassis, 0, Cars);
                fixed (float* grip = fleet.SurfaceGrip)
                {
                    var ground = new WorldGround(in fleet.World, grip, fleet.SurfaceGrip.Length);
                    VehicleBatch.Step(fleet.Specs, states, fleet.Inputs, chassis, 0, wheels, fleet.WheelSpecs, contacts, telemetry, fleet.Table, ref ground, fleet.World.Gravity, Dt, 0, Cars);
                }

                fleet.Step(Dt);
                Assert.Equal(VehicleDigest.Of(chassis, states, wheels), VehicleDigest.Of(fleet.Chassis, fleet.States, fleet.Wheels));
                for (int w = 0; w < wheelCount; w++)
                {
                    ref WheelContact a = ref contacts[w];
                    ref WheelContact b = ref fleet.Contacts[w];
                    Assert.Equal(a.Grounded, b.Grounded);
                    Assert.Equal(a.Body, b.Body);
                    Assert.Equal(a.Surface, b.Surface);
                    Assert.Equal(VehicleDigest.Mix(VehicleDigest.Mix(VehicleDigest.Mix(VehicleDigest.Mix(0, a.Point), a.Normal), a.GroundVelocity), a.Grip),
                        VehicleDigest.Mix(VehicleDigest.Mix(VehicleDigest.Mix(VehicleDigest.Mix(0, b.Point), b.Normal), b.GroundVelocity), b.Grip));
                    Assert.Equal(VehicleDigest.Mix(VehicleDigest.Mix(0, a.SuspensionImpulse), a.FrictionImpulse),
                        VehicleDigest.Mix(VehicleDigest.Mix(0, b.SuspensionImpulse), b.FrictionImpulse));
                    if (b.Grounded != 0)
                    {
                        if (b.Body >= Cars)
                        {
                            onTerrain++;
                        }
                        else
                        {
                            onCars++;
                        }

                        byShape += fleet.WheelSpecs[w].Shape >= 0 ? 1 : 0;
                    }
                }
            }

            Assert.True(onTerrain > 0);
            Assert.True(onCars > 0);
            Assert.True(byShape > 0);
        }
    }
}
