using System;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class SleepTests
    {
        const float Dt = 1f / 60f;

        static WorldFleet Make(int count, float spacing = 6f)
        {
            WorldFleet fleet = new WorldFleet(count, spacing: spacing);
            fleet.UseWorldStep = true;
            fleet.World.SolverIterations = 2;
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

        static bool Asleep(WorldFleet fleet, int v) => fleet.World.IsSleeping(fleet.BodyIds[v]);

        [Fact]
        public void ACarAtRestFallsAsleepAndSkipsItsStep()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            Assert.True(Asleep(fleet, 0));
            Assert.Equal(1, fleet.Telemetry[0].Asleep);
            V3 at = fleet.Body(0).Pose.pos;
            Q facing = fleet.Body(0).Pose.rot;
            Run(fleet, 2f);
            Assert.True(Asleep(fleet, 0));
            Assert.Equal(at, fleet.Body(0).Pose.pos);
            Assert.Equal(facing, fleet.Body(0).Pose.rot);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal(V3.Zero, fleet.Contacts[w].SuspensionImpulse);
                Assert.Equal(V3.Zero, fleet.Contacts[w].FrictionImpulse);
                Assert.Equal(0f, fleet.Wheels[w].AngularVelocity);
            }

            Assert.Equal(0, fleet.World.Pushes.Length);
        }

        [Fact]
        public void ACarAtRestStaysAwakeUnderTheDefaultSolver()
        {
            using WorldFleet fleet = new WorldFleet(1);
            fleet.UseWorldStep = true;
            Run(fleet, 3f);
            Assert.False(Asleep(fleet, 0));
            Assert.Equal(0, fleet.Telemetry[0].Asleep);
        }

        [Fact]
        public void ASleepingCarDrivesOffOnThrottle()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            Assert.True(Asleep(fleet, 0));
            fleet.Inputs[0].Throttle = 1f;
            Run(fleet, 3f);
            Assert.False(Asleep(fleet, 0));
            Assert.True(fleet.Motion(0).Linear.z > 4f, fleet.Motion(0).Linear.ToString());
        }

        [Fact]
        public void ASleepingCarReversesOnTheBrake()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            Assert.True(Asleep(fleet, 0));
            fleet.Inputs[0].Brake = 1f;
            Run(fleet, 3f);
            Assert.False(Asleep(fleet, 0));
            Assert.True(fleet.Motion(0).Linear.z < -1f, fleet.Motion(0).Linear.ToString());
        }

        [Fact]
        public void ASleepingCarTurnsItsWheelsWithoutWaking()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            V3 at = fleet.Body(0).Pose.pos;
            fleet.Inputs[0].Steering = 1f;
            Run(fleet, 1f);
            Assert.True(Asleep(fleet, 0));
            Assert.True(fleet.Wheels[0].SteerAngle > 0.3f, fleet.Wheels[0].SteerAngle.ToString());
            Assert.Equal(at, fleet.Body(0).Pose.pos);
        }

        [Fact]
        public void ASleepingCarFollowsItsSleepingPlatformWhenThePlatformIsPushed()
        {
            using WorldFleet fleet = Make(1);
            int deck = fleet.World.Shapes.AddBox(V3.Zero, new V3(4f, 0.25f, 4f), Q.Identity);
            int platform = fleet.World.AddDynamic(deck, new Pose(Q.Identity, new V3(0f, 0.25f, 0f)), 4000f, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            fleet.Body(0).Pose.pos.y += 0.5f;
            Run(fleet, 4f);
            Assert.True(Asleep(fleet, 0));
            Assert.True(fleet.World.IsSleeping(platform));
            Assert.Equal(0, fleet.World.Pushes.Length);
            float carStart = fleet.Body(0).Pose.pos.x;
            float deckStart = fleet.World.BodyRef(platform).Pose.pos.x;
            fleet.World.AddPush(new Push { Body = platform, VelocityChange = new V3(1.5f, 0f, 0f) });
            Run(fleet, 0.5f);
            float deckMoved = fleet.World.BodyRef(platform).Pose.pos.x - deckStart;
            float carMoved = fleet.Body(0).Pose.pos.x - carStart;
            Assert.True(deckMoved > 0.1f, deckMoved.ToString());
            Assert.True(MathF.Abs(carMoved - deckMoved) < 0.1f, carMoved + " " + deckMoved);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(platform, fleet.Contacts[w].Body);
            }
        }

        [Fact]
        public void ABoxDroppedOnASleepingCarWakesIt()
        {
            using WorldFleet fleet = Make(1);
            Run(fleet, 3f);
            Assert.True(Asleep(fleet, 0));
            float height = fleet.Body(0).Pose.pos.y;
            int box = fleet.World.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.4f, 0.4f), Q.Identity);
            int crate = fleet.World.AddDynamic(box, new Pose(Q.Identity, new V3(0f, height + 2.5f, 0f)), 300f, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            bool woke = false;
            for (int i = 0; i < 120; i++)
            {
                fleet.Step(Dt);
                woke |= !Asleep(fleet, 0);
            }

            Assert.True(woke);
            Assert.True(fleet.World.BodyRef(crate).Pose.pos.y > height, fleet.World.BodyRef(crate).Pose.pos.ToString());
            Assert.True((fleet.Body(0).Pose.rot * V3.Up).y > 0.99f);
        }

        [Fact]
        public void SleepingCarsGiveTheSameWorldInParallel()
        {
            using WorldFleet serial = Make(16);
            using WorldFleet parallel = Make(16);
            for (int i = 0; i < 480; i++)
            {
                for (int v = 0; v < 16; v++)
                {
                    float throttle = i > 240 && v < 8 && ((i / 40 + v) % 4) == 0 ? 0.7f : 0f;
                    serial.Inputs[v].Throttle = throttle;
                    parallel.Inputs[v].Throttle = throttle;
                }

                serial.Step(Dt);
                parallel.Step(Dt, true);
            }

            int sleeping = 0;
            for (int v = 0; v < 16; v++)
            {
                sleeping += Asleep(serial, v) ? 1 : 0;
                Assert.Equal(Asleep(serial, v), Asleep(parallel, v));
            }

            Assert.InRange(sleeping, 1, 15);
            Assert.Equal(serial.Digest(), parallel.Digest());
        }

        [Fact]
        public unsafe void RewindingAWorldWithSleepingCarsReplaysTheSameFrames()
        {
            using WorldFleet fleet = Make(8, 20f);
            float Throttle(int frame, int v) => frame > 200 && v < 4 && ((frame / 50 + v) % 3) == 0 ? 0.6f : 0f;
            for (int i = 0; i < 230; i++)
            {
                for (int v = 0; v < 8; v++) fleet.Inputs[v].Throttle = Throttle(i, v);
                fleet.Step(Dt);
            }

            int sleeping = 0;
            for (int v = 0; v < 8; v++) sleeping += Asleep(fleet, v) ? 1 : 0;
            Assert.InRange(sleeping, 4, 8);
            byte[] world = new byte[fleet.World.SnapshotSize];
            fixed (byte* p = world) fleet.World.Capture(p);
            VehicleState[] states = (VehicleState[])fleet.States.Clone();
            WheelState[] wheels = (WheelState[])fleet.Wheels.Clone();
            for (int i = 230; i < 400; i++)
            {
                for (int v = 0; v < 8; v++) fleet.Inputs[v].Throttle = Throttle(i, v);
                fleet.Step(Dt);
            }

            ulong first = fleet.Digest();
            fixed (byte* p = world) fleet.World.Restore(p);
            states.CopyTo(fleet.States, 0);
            wheels.CopyTo(fleet.Wheels, 0);
            for (int w = 0; w < fleet.Contacts.Length; w++)
            {
                fleet.Contacts[w].Grounded = 0;
                fleet.Contacts[w].Body = 12345;
                fleet.Contacts[w].GroundVelocity = new V3(9f, 9f, 9f);
            }

            for (int i = 230; i < 400; i++)
            {
                for (int v = 0; v < 8; v++) fleet.Inputs[v].Throttle = Throttle(i, v);
                fleet.Step(Dt);
            }

            Assert.Equal(first, fleet.Digest());
        }
    }
}
