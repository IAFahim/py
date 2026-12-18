using System;
using Py.Vehicles;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class WorldTests
    {
        const float Dt = 1f / 60f;

        static void Run(WorldFleet fleet, float seconds, bool parallel = false)
        {
            int steps = (int)MathF.Round(seconds / Dt);
            for (int i = 0; i < steps; i++)
            {
                fleet.Step(Dt, parallel);
            }
        }

        static float WeightImpulse(WorldFleet fleet, int v)
        {
            float total = 0f;
            for (int w = 0; w < 4; w++)
            {
                total += fleet.Contacts[v * 4 + w].SuspensionImpulse.y;
            }

            return total;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACarRestsOnStaticGroundThroughWorldQueries(bool shapeWheels)
        {
            using WorldFleet fleet = new WorldFleet(1, shapeWheels);
            Run(fleet, 4f);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal(fleet.Ground, fleet.Contacts[w].Body);
                Assert.InRange(0.3f - fleet.Wheels[w].SuspensionLength, 0.04f, 0.16f);
            }

            float expected = VehiclePresets.CarMass * 9.81f * Dt;
            Assert.InRange(WeightImpulse(fleet, 0), expected * 0.97f, expected * 1.03f);
            Assert.True(M.Length(fleet.Motion(0).Linear) < 0.01f);
        }

        [Fact]
        public void RayAndShapeWheelsSettleAtTheSameHeightOnFlatGround()
        {
            using WorldFleet rays = new WorldFleet(1, false);
            using WorldFleet shapes = new WorldFleet(1, true);
            Run(rays, 3f);
            Run(shapes, 3f);
            Assert.InRange(shapes.Body(0).Pose.pos.y - rays.Body(0).Pose.pos.y, -0.01f, 0.01f);
        }

        [Fact]
        public void CylinderWheelsSettleLikeRayWheels()
        {
            using WorldFleet rays = new WorldFleet(1, false);
            using WorldFleet cylinders = new WorldFleet(1, true, true);
            Run(rays, 3f);
            Run(cylinders, 3f);
            Assert.InRange(cylinders.Body(0).Pose.pos.y - rays.Body(0).Pose.pos.y, -0.01f, 0.01f);
        }

        [Fact]
        public void WheelsIgnoreTriggersAndGroundOutsideTheirFilter()
        {
            using WorldFleet fleet = new WorldFleet(2, addGround: false);
            ushort trigger = fleet.World.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents });
            int slab = fleet.World.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
            fleet.World.AddStatic(slab, Pose.Identity, new Filter(2u, uint.MaxValue));
            fleet.World.AddStatic(slab, new Pose(Q.Identity, new V3(0f, 0.2f, 0f)), Filter.Default, trigger);
            for (int w = 0; w < 4; w++)
            {
                fleet.WheelSpecs[w].Filter = new Filter(1u, 1u);
            }

            fleet.Step(Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(0, fleet.Contacts[w].Grounded);
                Assert.Equal(1, fleet.Contacts[4 + w].Grounded);
                Assert.True(fleet.Contacts[4 + w].Point.y < 0.001f);
            }
        }

        [Fact]
        public void ACarOnAFreeDynamicPlatformPushesItDown()
        {
            using WorldFleet fleet = new WorldFleet(1, addGround: false);
            int deck = fleet.World.Shapes.AddBox(V3.Zero, new V3(4f, 0.25f, 4f), Q.Identity);
            int platform = fleet.World.AddDynamic(deck, new Pose(Q.Identity, new V3(0f, -0.25f, 0f)), 4000f, Filter.Default);
            fleet.World.BodyRef(platform).BaseMode = Modes.NoGravity;
            fleet.World.BodyRef(platform).Mode = Modes.NoGravity;
            fleet.World.MotionRef(platform).LinearDamping = 0f;
            for (int i = 0; i < 30; i++)
            {
                V3 before = fleet.World.MotionRef(platform).Linear * 4000f + fleet.Motion(0).Linear * VehiclePresets.CarMass;
                fleet.Step(Dt);
                V3 after = fleet.World.MotionRef(platform).Linear * 4000f + fleet.Motion(0).Linear * VehiclePresets.CarMass;
                V3 gravity = new V3(0f, -9.81f * Dt * VehiclePresets.CarMass, 0f);
                Assert.True(M.Length(after - before - gravity) < 0.05f, (after - before - gravity).ToString());
            }

            Assert.True(fleet.World.MotionRef(platform).Linear.y < -0.01f);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(platform, fleet.Contacts[w].Body);
            }
        }

        [Fact]
        public void SkippingVehiclesWithoutReactionsPushesExactlyWhatEveryContactPushes()
        {
            using WorldFleet fleet = new WorldFleet(4, spacing: 12f);
            int deck = fleet.World.Shapes.AddBox(V3.Zero, new V3(3f, 0.1f, 3f), Q.Identity);
            int first = fleet.World.AddDynamic(deck, new Pose(Q.Identity, new V3(12f, 0.1f, 0f)), 800f, Filter.Default);
            int second = fleet.World.AddDynamic(deck, new Pose(Q.Identity, new V3(0f, 0.1f, 24f)), 800f, Filter.Default);
            fleet.UseWorldStep = true;
            for (int v = 0; v < 4; v++)
            {
                fleet.Inputs[v].Throttle = 0.5f;
            }

            for (int frame = 0; frame < 20; frame++)
            {
                fleet.Step(Dt);
                fleet.World.UpdateBroadphase();
                VehicleWorld.Step(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.States, fleet.Inputs, fleet.Wheels, fleet.WheelSpecs, fleet.Contacts, fleet.Telemetry, fleet.Table, Dt, 0, 4);
                for (int v = 0; v < 4; v++)
                {
                    int expected = 0;
                    for (int w = 0; w < VehiclePresets.CarWheelCount; w++)
                    {
                        ref WheelContact contact = ref fleet.Contacts[v * VehiclePresets.CarWheelCount + w];
                        if (contact.Grounded != 0 && (contact.Body == first || contact.Body == second)) expected++;
                    }

                    Assert.Equal(expected, fleet.Telemetry[v].Reactions);
                }

                Assert.Equal(0, fleet.Telemetry[0].Reactions);
                Assert.Equal(0, fleet.Telemetry[3].Reactions);
                Assert.True(fleet.Telemetry[1].Reactions > 0);
                Assert.True(fleet.Telemetry[2].Reactions > 0);
                fleet.World.Pushes.Clear();
                VehicleWorld.ApplyReactions(ref fleet.World, fleet.Specs, fleet.Telemetry, fleet.Contacts);
                Push[] skipped = new Push[fleet.World.Pushes.Length];
                for (int i = 0; i < skipped.Length; i++)
                {
                    skipped[i] = fleet.World.Pushes[i];
                }

                fleet.World.Pushes.Clear();
                VehicleWorld.ApplyReactions(ref fleet.World, fleet.Contacts);
                Assert.Equal(skipped.Length, fleet.World.Pushes.Length);
                Assert.True(skipped.Length > 0);
                for (int i = 0; i < skipped.Length; i++)
                {
                    Push all = fleet.World.Pushes[i];
                    Assert.Equal(all.Body, skipped[i].Body);
                    Assert.Equal(all.Impulse, skipped[i].Impulse);
                    Assert.Equal(all.AngularImpulse, skipped[i].AngularImpulse);
                }

                fleet.World.Pushes.Clear();
            }
        }

        [Fact]
        public void StoringMotionsInRangesThenWakingMatchesTheSerialStore()
        {
            const int count = 6;
            using WorldFleet fleet = new WorldFleet(count, spacing: 8f);
            fleet.UseWorldStep = true;
            fleet.World.SolverIterations = 2;
            fleet.Specs[5].Disabled = 1;
            Motion[] serial = new Motion[count];
            int kept = 0;
            int woken = 0;
            int skipped = 0;
            for (int frame = 0; frame < 400; frame++)
            {
                float throttle = frame >= 300 ? 0.6f : 0f;
                fleet.Inputs[1].Throttle = throttle;
                fleet.Inputs[3].Throttle = frame < 30 ? 0.4f : 0f;
                fleet.World.UpdateBroadphase();
                VehicleWorld.Step(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.States, fleet.Inputs, fleet.Wheels, fleet.WheelSpecs, fleet.Contacts, fleet.Telemetry, fleet.Table, Dt, 0, count);
                Motion[] before = new Motion[count];
                for (int v = 0; v < count; v++)
                {
                    before[v] = fleet.Motion(v);
                }

                fleet.World.Pushes.Clear();
                VehicleWorld.Store(ref fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Specs, fleet.Telemetry, 0, count);
                Push[] pushes = new Push[fleet.World.Pushes.Length];
                for (int i = 0; i < pushes.Length; i++)
                {
                    pushes[i] = fleet.World.Pushes[i];
                }

                for (int v = 0; v < count; v++)
                {
                    serial[v] = fleet.Motion(v);
                    fleet.Motion(v) = before[v];
                }

                fleet.World.Pushes.Clear();
                VehicleWorld.StoreMotions(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Telemetry, 3, count);
                VehicleWorld.StoreMotions(in fleet.World, fleet.BodyIds, fleet.Chassis, fleet.Telemetry, 0, 3);
                VehicleWorld.Wake(ref fleet.World, fleet.BodyIds, fleet.Telemetry);
                Assert.Equal(pushes.Length, fleet.World.Pushes.Length);
                for (int i = 0; i < pushes.Length; i++)
                {
                    Assert.Equal(pushes[i].Body, fleet.World.Pushes[i].Body);
                    Assert.Equal(pushes[i].Impulse, fleet.World.Pushes[i].Impulse);
                }

                for (int v = 0; v < count; v++)
                {
                    Same(serial[v].Linear, fleet.Motion(v).Linear);
                    Same(serial[v].Angular, fleet.Motion(v).Angular);
                    VehicleStore store = fleet.Telemetry[v].Store;
                    kept += store == VehicleStore.Skip && v != 5 ? 1 : 0;
                    woken += store == VehicleStore.WriteAndWake ? 1 : 0;
                    skipped += store == VehicleStore.Skip && v == 5 ? 1 : 0;
                }

                Assert.Equal(VehicleStore.Skip, fleet.Telemetry[5].Store);
                VehicleWorld.ApplyReactions(ref fleet.World, fleet.Specs, fleet.Telemetry, fleet.Contacts);
                fleet.World.FixedDelta = Dt;
                fleet.World.Step();
            }

            Assert.True(kept > 0);
            Assert.True(woken > 0);
            Assert.Equal(400, skipped);
            Assert.False(fleet.World.IsSleeping(fleet.BodyIds[1]));
        }

        static void Same(V3 expected, V3 actual)
        {
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.x), BitConverter.SingleToInt32Bits(actual.x));
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.y), BitConverter.SingleToInt32Bits(actual.y));
            Assert.Equal(BitConverter.SingleToInt32Bits(expected.z), BitConverter.SingleToInt32Bits(actual.z));
        }

        [Fact]
        public void ACarRidesAKinematicPlatform()
        {
            using WorldFleet fleet = new WorldFleet(1, addGround: false);
            int deck = fleet.World.Shapes.AddBox(V3.Zero, new V3(400f, 0.25f, 400f), Q.Identity);
            int platform = fleet.World.AddKinematic(deck, new Pose(Q.Identity, new V3(0f, -0.25f, 0f)), Filter.Default);
            fleet.World.MotionRef(platform).Linear = new V3(3f, 0f, 0f);
            fleet.States[0].EngineRunning = 1;
            Run(fleet, 6f);
            Assert.InRange(fleet.Motion(0).Linear.x, 2.9f, 3.1f);
            Assert.InRange(fleet.Motion(0).Linear.z, -0.1f, 0.1f);
        }

        [Fact]
        public void ACarDrivesOverHeightfieldBumpsAndStaysUpright()
        {
            using WorldFleet fleet = new WorldFleet(1, true, addGround: false);
            const int size = 64;
            float[] heights = new float[size * size];
            for (int z = 0; z < size; z++)
            {
                for (int x = 0; x < size; x++)
                {
                    heights[z * size + x] = 0.15f * M.Sin(x * 0.7f) * M.Cos(z * 0.45f);
                }
            }

            int field = fleet.World.Shapes.AddHeightfield(heights, size, size, new V3(2f, 1f, 2f));
            fleet.World.AddStatic(field, new Pose(Q.Identity, new V3(-64f, 0f, -20f)), Filter.Default);
            fleet.Body(0).Pose.pos = new V3(0f, 0.9f, 0f);
            for (int i = 0; i < 300; i++)
            {
                fleet.Inputs[0].Throttle = 0.6f;
                fleet.Step(Dt);
            }

            V3 up = fleet.Body(0).Pose.rot * V3.Up;
            Assert.True(up.y > 0.99f, up.ToString());
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
            }

            Assert.True(fleet.Body(0).Pose.pos.z > 20f, fleet.Body(0).Pose.pos.ToString());
            Assert.True(float.IsFinite(fleet.Body(0).Pose.pos.y));
        }

        [Fact]
        public void ParallelWorldSteppingMatchesSerial()
        {
            using WorldFleet serial = new WorldFleet(64, true);
            using WorldFleet parallel = new WorldFleet(64, true);
            for (int i = 0; i < 240; i++)
            {
                for (int v = 0; v < 64; v++)
                {
                    float steer = ((v * 7 + i) % 90) / 45f - 1f;
                    serial.Inputs[v].Throttle = parallel.Inputs[v].Throttle = (v & 1) == 0 ? 1f : 0.4f;
                    serial.Inputs[v].Steering = parallel.Inputs[v].Steering = steer;
                }

                serial.Step(Dt);
                parallel.Step(Dt, true);
            }

            Assert.Equal(serial.Digest(), parallel.Digest());
        }

        [Fact]
        public void LoadAndStoreKeepWorldAngularVelocity()
        {
            using WorldFleet fleet = new WorldFleet(1);
            fleet.Body(0).Pose.rot = M.Normalize(new Q(0.1f, 0.3f, -0.2f, 0.9f));
            fleet.Motion(0).CenterOfMass = new Pose(M.AxisAngle(V3.Right, 0.4f), VehiclePresets.CarCenterOfMass);
            fleet.Motion(0).Angular = new V3(0.5f, -1.5f, 2f);
            VehicleBody body = VehicleBody.Load(fleet.Body(0).Pose, fleet.Motion(0));
            V3 expected = (fleet.Body(0).Pose.rot * fleet.Motion(0).CenterOfMass.rot) * new V3(0.5f, -1.5f, 2f);
            Assert.True(M.Length(body.AngularVelocity - expected) < 1e-5f);
            Motion copy = fleet.Motion(0);
            body.Store(ref copy);
            Assert.True(M.Length(copy.Angular - new V3(0.5f, -1.5f, 2f)) < 1e-5f);
        }
    }
}
