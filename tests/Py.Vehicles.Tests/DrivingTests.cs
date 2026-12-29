using System;
using Py.Vehicles;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class DrivingTests
    {
        const float Dt = 1f / 60f;

        static void Run(Fleet fleet, ref PlaneGround ground, float seconds)
        {
            int steps = (int)MathF.Round(seconds / Dt);
            for (int i = 0; i < steps; i++)
            {
                fleet.Step(ref ground, Dt);
            }
        }

        [Fact]
        public void ACarSettlesOnItsSuspensionAndHoldsStill()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 4f);
            VehicleBody body = fleet.Bodies[0];
            Assert.True(M.Length(body.LinearVelocity) < 0.01f, body.LinearVelocity.ToString());
            Assert.True(M.Length(body.AngularVelocity) < 0.01f, body.AngularVelocity.ToString());
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                float compression = 0.3f - fleet.Wheels[w].SuspensionLength;
                Assert.InRange(compression, 0.04f, 0.16f);
            }

            V3 start = body.Position;
            Run(fleet, ref ground, 4f);
            Assert.True(M.Length(fleet.Bodies[0].Position - start) < 0.005f);
        }

        [Fact]
        public void SuspensionCarriesTheWeightOfTheCar()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 4f);
            V3 total = default;
            for (int w = 0; w < 4; w++)
            {
                total += fleet.Contacts[w].SuspensionImpulse;
            }

            float expected = VehiclePresets.CarMass * 9.81f * Dt;
            Assert.InRange(total.y, expected * 0.97f, expected * 1.03f);
        }

        [Fact]
        public void ThrottleAcceleratesForwardAndShiftsUp()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 1f);
            fleet.Inputs[0].Throttle = 1f;
            Run(fleet, ref ground, 10f);
            float speed = fleet.ForwardSpeed(0);
            Assert.True(speed > 25f, $"speed {speed}");
            Assert.True(fleet.States[0].Gear >= 2, $"gear {fleet.States[0].Gear}");
            Assert.Equal(1, fleet.States[0].EngineRunning);
            Assert.True(MathF.Abs(fleet.Bodies[0].Position.x) < 0.5f);
        }

        [Fact]
        public void BrakesStopTheCarAndItStaysStopped()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].Throttle = 1f;
            Run(fleet, ref ground, 5f);
            Assert.True(fleet.ForwardSpeed(0) > 15f);
            fleet.Inputs[0].Throttle = 0f;
            fleet.Inputs[0].Brake = 1f;
            int steps = 0;
            while (fleet.ForwardSpeed(0) > 0.05f && steps < 600)
            {
                fleet.Step(ref ground, Dt);
                steps++;
            }

            Assert.True(steps < 600, $"speed {fleet.ForwardSpeed(0)}");
            fleet.Inputs[0].Brake = 0f;
            Run(fleet, ref ground, 1f);
            V3 start = fleet.Bodies[0].Position;
            Run(fleet, ref ground, 3f);
            Assert.True(M.Length(fleet.Bodies[0].Position - start) < 0.01f, fleet.Bodies[0].LinearVelocity.ToString());
        }

        [Fact]
        public void SteeringRightTurnsTheCarRight()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].Throttle = 0.6f;
            Run(fleet, ref ground, 3f);
            fleet.Inputs[0].Steering = 1f;
            Run(fleet, ref ground, 1.5f);
            Assert.True(fleet.Bodies[0].AngularVelocity.y > 0.1f, fleet.Bodies[0].AngularVelocity.ToString());
            Assert.True(fleet.Bodies[0].Position.x > 0.5f, fleet.Bodies[0].Position.ToString());
            Assert.True(fleet.Wheels[0].SteerAngle > 0f && fleet.Wheels[1].SteerAngle > 0f);
            Assert.True(fleet.Wheels[1].SteerAngle > fleet.Wheels[0].SteerAngle);
        }

        [Fact]
        public void BrakeFromRestReversesTheCar()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 1f);
            fleet.Inputs[0].Brake = 1f;
            Run(fleet, ref ground, 3f);
            Assert.Equal(-1, fleet.States[0].Gear);
            Assert.True(fleet.ForwardSpeed(0) < -2f, $"speed {fleet.ForwardSpeed(0)}");
        }

        [Fact]
        public void HandbrakeHoldsTheCarOnASlope()
        {
            Fleet fleet = new Fleet(1, rotation: M.AxisAngle(V3.Right, -0.17f), height: 0.8f);
            PlaneGround ground = PlaneGround.Slope(0.17f);
            fleet.Inputs[0].Handbrake = 1f;
            Run(fleet, ref ground, 3f);
            V3 start = fleet.Bodies[0].Position;
            Run(fleet, ref ground, 10f);
            float drift = M.Length(fleet.Bodies[0].Position - start);
            Assert.True(drift < 0.02f, $"drift {drift}");
        }

        [Fact]
        public void AParkedCarRidesAMovingPlatform()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            ground.Velocity = new V3(3f, 0f, 0f);
            ground.Body = 5;
            fleet.Inputs[0].Handbrake = 1f;
            Run(fleet, ref ground, 6f);
            Assert.InRange(fleet.Bodies[0].LinearVelocity.x, 2.9f, 3.1f);
            Assert.True(MathF.Abs(fleet.Bodies[0].LinearVelocity.z) < 0.1f);
        }

        [Fact]
        public void WheelsPushBackOnADynamicGroundBody()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            ground.Body = 9;
            Run(fleet, ref ground, 4f);
            ImpulseTotal sink = default;
            VehicleBatch.ApplyReactions(fleet.Contacts, ref sink);
            Assert.Equal(4, sink.Count);
            float expected = -VehiclePresets.CarMass * 9.81f * Dt;
            Assert.InRange(sink.Linear.y, expected * 1.03f, expected * 0.97f);
        }

        [Fact]
        public void AnAirborneCarHasNoWheelForces()
        {
            Fleet fleet = new Fleet(1, height: 20f);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Step(ref ground, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(0, fleet.Contacts[w].Grounded);
                Assert.Equal(0.3f, fleet.Wheels[w].SuspensionLength);
                Assert.Equal(V3.Zero, fleet.Contacts[w].SuspensionImpulse);
                Assert.Equal(V3.Zero, fleet.Contacts[w].FrictionImpulse);
            }

            Assert.InRange(fleet.Bodies[0].LinearVelocity.y, -9.81f * Dt * 1.0001f, -9.81f * Dt * 0.9999f);
        }

        [Fact]
        public void ACarDroppedFromAHeightLandsAndSettles()
        {
            Fleet fleet = new Fleet(1, height: 2.5f);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 6f);
            Assert.True(M.Length(fleet.Bodies[0].LinearVelocity) < 0.02f);
            Assert.InRange(fleet.Bodies[0].Position.y, 0.55f, 0.8f);
        }

        [Theory]
        [InlineData(1, true)]
        [InlineData(-1, true)]
        [InlineData(1, false)]
        [InlineData(-1, false)]
        public void ExplicitEngineStopWinsTheCurrentAcceleratorTick(int gear, bool autoStart)
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Specs[0].AutomaticTransmission = false;
            fleet.Specs[0].EngineStartsOnThrottle = autoStart;
            fleet.Specs[0].SwapThrottleAndBrakeInReverse = true;
            VehicleTelemetry shift = default;
            Assert.True(VehicleSimulation.ShiftInto(ref fleet.States[0], in fleet.Specs[0], gear, fleet.Table, ref shift));
            fleet.Inputs[0].Throttle = gear > 0 ? 0.5f : 0f;
            fleet.Inputs[0].Brake = gear < 0 ? 0.5f : 0f;
            fleet.Inputs[0].ToggleEngine = !autoStart;
            VehicleEvents engineEvents = VehicleEvents.EngineStarted | VehicleEvents.EngineStopped;
            fleet.Step(ref ground, Dt);
            Assert.Equal(1, fleet.States[0].EngineRunning);
            Assert.Equal(VehicleEvents.EngineStarted, fleet.Telemetry[0].Events & engineEvents);
            Assert.True(fleet.Telemetry[0].EngineTorque > 0f);
            Assert.Contains(fleet.Contacts, c => c.MotorTorque != 0f);

            fleet.Inputs[0].ToggleEngine = false;
            fleet.Step(ref ground, Dt);
            Assert.Equal(VehicleEvents.None, fleet.Telemetry[0].Events & engineEvents);
            Assert.True(fleet.Telemetry[0].EngineTorque > 0f);

            fleet.Inputs[0].ToggleEngine = true;
            fleet.Step(ref ground, Dt);
            Assert.True(fleet.Telemetry[0].ThrottlePosition > 0f);
            Assert.Equal(0f, fleet.Telemetry[0].BrakePosition);
            Assert.Equal(gear, fleet.States[0].Gear);
            Assert.Equal(0, fleet.States[0].EngineRunning);
            Assert.Equal(0f, fleet.States[0].EngineAngularVelocity);
            Assert.Equal(VehicleEvents.EngineStopped, fleet.Telemetry[0].Events & engineEvents);
            Assert.Equal(0f, fleet.Telemetry[0].EngineTorque);
            Assert.All(fleet.Contacts, c => Assert.Equal(0f, c.MotorTorque));

            fleet.Inputs[0].ToggleEngine = false;
            fleet.Step(ref ground, Dt);
            Assert.Equal(autoStart ? 1 : 0, fleet.States[0].EngineRunning);
            Assert.Equal(autoStart ? VehicleEvents.EngineStarted : VehicleEvents.None, fleet.Telemetry[0].Events & engineEvents);
            if (autoStart)
            {
                Assert.True(fleet.Telemetry[0].EngineTorque > 0f);
                Assert.Contains(fleet.Contacts, c => c.MotorTorque != 0f);
            }
            else
            {
                Assert.Equal(0f, fleet.Telemetry[0].EngineTorque);
                Assert.All(fleet.Contacts, c => Assert.Equal(0f, c.MotorTorque));
                fleet.Inputs[0].ToggleEngine = true;
                fleet.Step(ref ground, Dt);
                Assert.Equal(1, fleet.States[0].EngineRunning);
                Assert.Equal(VehicleEvents.EngineStarted, fleet.Telemetry[0].Events & engineEvents);
                Assert.True(fleet.Telemetry[0].EngineTorque > 0f);
            }
        }

        [Fact]
        public void TheEngineCanBeStoppedAndRestarted()
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].Throttle = 1f;
            fleet.Step(ref ground, Dt);
            Assert.Equal(1, fleet.States[0].EngineRunning);
            Assert.True((fleet.Telemetry[0].Events & VehicleEvents.EngineStarted) != 0);
            fleet.Inputs[0].Throttle = 0f;
            fleet.Inputs[0].ToggleEngine = true;
            fleet.Step(ref ground, Dt);
            Assert.Equal(0, fleet.States[0].EngineRunning);
            Assert.True((fleet.Telemetry[0].Events & VehicleEvents.EngineStopped) != 0);
            Assert.Equal(0f, fleet.States[0].EngineAngularVelocity);
        }
    }
}
