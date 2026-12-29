using System;
using Py.Vehicles;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public class ReferenceTests
    {
        const float Dt = 1f / 60f;
        const float G = 9.81f;

        static void Run<TGround>(Fleet fleet, ref TGround ground, int steps)
            where TGround : struct, IWheelGround
        {
            for (int i = 0; i < steps; i++)
            {
                fleet.Step(ref ground, Dt);
            }
        }

        static Fleet Settled(int substeps = 12, Action<Fleet>? configure = null)
        {
            Fleet fleet = new Fleet(1);
            fleet.Specs[0].Substeps = substeps;
            configure?.Invoke(fleet);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 240);
            return fleet;
        }

        static void NoAero(Fleet fleet)
        {
            fleet.Specs[0].DragCoefficient = 0f;
            fleet.Specs[0].DownforceCoefficient = 0f;
        }

        static void NoSpinResistance(Fleet fleet)
        {
            for (int w = 0; w < 4; w++)
            {
                fleet.WheelSpecs[w].SpinResistanceTorque = 0f;
            }
        }

        static void UnityCurve(Fleet fleet)
        {
            for (int w = 0; w < 4; w++)
            {
                fleet.WheelSpecs[w].Friction = new FrictionCurve(0.2f, 1.75f, 0.6f, 1f);
                fleet.WheelSpecs[w].FrictionCircleStrength = 0.75f;
            }
        }

        static V3 Forward(in VehicleBody body) => body.Rotation * V3.Forward;

        static void Launch(Fleet fleet, float speed)
        {
            fleet.Bodies[0].LinearVelocity = Forward(fleet.Bodies[0]) * speed;
            for (int w = 0; w < 4; w++)
            {
                fleet.Wheels[w].AngularVelocity = speed / fleet.WheelSpecs[w].Radius;
                fleet.Wheels[w].StaticAnchorSet = 0;
            }
        }

        [Fact]
        public void RestHoldsTheCarAtAConstantHeight()
        {
            Fleet fleet = Settled();
            PlaneGround ground = PlaneGround.Flat;
            float start = fleet.Bodies[0].Position.y;
            float total = 0f;
            for (int i = 0; i < 60; i++)
            {
                fleet.Step(ref ground, Dt);
                Assert.InRange(fleet.Bodies[0].Position.y - start, -1e-4f, 1e-4f);
            }

            for (int w = 0; w < 4; w++)
            {
                total += fleet.Contacts[w].SuspensionImpulse.y;
            }

            Assert.InRange(total, VehiclePresets.CarMass * G * Dt * 0.999f, VehiclePresets.CarMass * G * Dt * 1.001f);
            Assert.True(MathF.Abs(fleet.Bodies[0].LinearVelocity.y) < 1e-3f);
        }

        [Fact]
        public void RestCompressionMatchesTheSpringAndDamperBalance()
        {
            Fleet fleet = Settled(12, f =>
            {
                for (int w = 0; w < 4; w++)
                {
                    f.WheelSpecs[w].AntiRollStiffness = 0f;
                }
            });
            const int n = 12;
            float weight = VehiclePresets.CarMass * G / 4f;
            float k = fleet.WheelSpecs[0].SpringStiffness;
            float c = fleet.WheelSpecs[0].SpringDamping;
            float expected = (weight + c * (n - 3f) / (2f * n) * G * Dt) / k;
            for (int w = 0; w < 4; w++)
            {
                float compression = fleet.WheelSpecs[w].SuspensionMaxLength - fleet.Wheels[w].SuspensionLength;
                Assert.InRange(compression, expected * 0.98f, expected * 1.02f);
            }
        }

        [Fact]
        public void ACarInFreeFallFeelsOnlyGravity()
        {
            Fleet fleet = new Fleet(1, height: 30f);
            fleet.Specs[0].Substeps = 12;
            NoAero(fleet);
            NoGround ground = default;
            fleet.Step(ref ground, Dt);
            Assert.Equal(-G * Dt, fleet.Bodies[0].LinearVelocity.y);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(0, fleet.Contacts[w].Grounded);
                Assert.Equal(fleet.WheelSpecs[w].SuspensionMaxLength, fleet.Wheels[w].SuspensionLength);
                Assert.Equal(default, fleet.Contacts[w].SuspensionImpulse);
                Assert.Equal(default, fleet.Contacts[w].FrictionImpulse);
                Assert.Equal(0f, fleet.Wheels[w].SlipLongitudinal);
                Assert.Equal(0f, fleet.Wheels[w].SlipLateral);
            }
        }

        [Fact]
        public void ZeroTravelWheelsStillCastAFractionOfTheirRadius()
        {
            Fleet fleet = new Fleet(1);
            for (int w = 0; w < 4; w++)
            {
                fleet.WheelSpecs[w].SuspensionMaxLength = 0f;
            }

            float wheelBottom = 0.75f - 0.15f - 0.35f;
            PlaneGround near = new PlaneGround { Normal = V3.Up, Offset = wheelBottom - 0.04f * 0.35f, Body = -1 };
            PlaneGround far = new PlaneGround { Normal = V3.Up, Offset = wheelBottom - 0.06f * 0.35f, Body = -1 };
            Fleet second = new Fleet(1);
            for (int w = 0; w < 4; w++)
            {
                second.WheelSpecs[w].SuspensionMaxLength = 0f;
            }

            fleet.Step(ref near, Dt);
            second.Step(ref far, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(1, fleet.Contacts[w].Grounded);
                Assert.Equal(0, second.Contacts[w].Grounded);
            }
        }

        [Fact]
        public void GroundFacingAwayFromTheWheelGivesNoForce()
        {
            Fleet fleet = new Fleet(1);
            FacingAwayGround ground = default;
            fleet.Step(ref ground, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(0, fleet.Contacts[w].Grounded);
                Assert.Equal(default, fleet.Contacts[w].SuspensionImpulse);
                Assert.Equal(default, fleet.Contacts[w].FrictionImpulse);
            }
        }

        [Fact]
        public void CoastingKeepsItsSpeedWithoutRollingResistance()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                NoSpinResistance(f);
            });
            Launch(fleet, 15f);
            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 30);
            float start = fleet.ForwardSpeed(0);
            Run(fleet, ref ground, 180);
            Assert.InRange(fleet.ForwardSpeed(0), start - 0.01f, start + 0.01f);
            Assert.InRange(start, 14.9f, 15.01f);
        }

        [Fact]
        public void AFreeWheelSpinsUpToTheGroundSpeed()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                NoSpinResistance(f);
            });
            fleet.Bodies[0].LinearVelocity = new V3(0f, 0f, 10f);
            for (int w = 0; w < 4; w++)
            {
                fleet.Wheels[w].AngularVelocity = 0f;
                fleet.Wheels[w].StaticAnchorSet = 0;
            }

            PlaneGround ground = PlaneGround.Flat;
            Run(fleet, ref ground, 30);
            for (int w = 0; w < 4; w++)
            {
                float rolling = fleet.ForwardSpeed(0) / fleet.WheelSpecs[w].Radius;
                Assert.InRange(fleet.Wheels[w].AngularVelocity, rolling * 0.99f, rolling * 1.01f);
            }

            Assert.InRange(fleet.ForwardSpeed(0), 9.99f, 10.01f);
        }

        [Fact]
        public void DriveForceNeverExceedsTorqueOverRadiusOrGrip()
        {
            Fleet fleet = Settled(12, NoAero);
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 300; i++)
            {
                fleet.Inputs[0].Throttle = 1f;
                fleet.Step(ref ground, Dt);
                for (int w = 2; w < 4; w++)
                {
                    ref WheelContact contact = ref fleet.Contacts[w];
                    V3 forward = fleet.Bodies[0].Rotation * V3.Forward;
                    float drive = MathF.Abs(M.Dot(contact.FrictionImpulse, forward));
                    float torqueCap = MathF.Abs(contact.MotorTorque) / fleet.WheelSpecs[w].Radius * Dt;
                    float gripCap = fleet.WheelSpecs[w].Friction.PeakGrip * contact.SuspensionImpulse.y;
                    Assert.True(drive <= torqueCap * 1.001f + 1e-4f, $"step {i} wheel {w}: {drive} > torque {torqueCap}");
                    Assert.True(drive <= gripCap * 1.001f + 1e-4f, $"step {i} wheel {w}: {drive} > grip {gripCap}");
                }
            }
        }

        [Fact]
        public void LockedWheelsStopInTheDistanceTheTailGripGives()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                UnityCurve(f);
                f.Specs[0].MaxBrakeTorque = 40000f;
                f.Specs[0].SwapThrottleAndBrakeInReverse = false;
            });
            Launch(fleet, 20f);
            float start = fleet.Bodies[0].Position.z;
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 600 && fleet.ForwardSpeed(0) > 0.01f; i++)
            {
                fleet.Inputs[0].Brake = 1f;
                fleet.Step(ref ground, Dt);
            }

            float distance = fleet.Bodies[0].Position.z - start;
            float expected = 20f * 20f / (2f * 1f * G);
            Assert.InRange(distance, expected * 0.95f, expected * 1.05f);
        }

        [Fact]
        public void ALightBrakeCannotPullHarderThanItsTorque()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                f.Specs[0].MaxBrakeTorque = 150f;
            });
            Launch(fleet, 12f);
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 120; i++)
            {
                fleet.Inputs[0].Brake = 1f;
                fleet.Step(ref ground, Dt);
                for (int w = 0; w < 4; w++)
                {
                    V3 forward = fleet.Bodies[0].Rotation * V3.Forward;
                    float force = MathF.Abs(M.Dot(fleet.Contacts[w].FrictionImpulse, forward));
                    Assert.True(force <= fleet.Contacts[w].BrakeTorque / fleet.WheelSpecs[w].Radius * Dt * 1.001f + 1e-4f);
                }
            }
        }

        [Fact]
        public void AParkedCarHoldsOnASlopeWithNoInputAndThrottleReleasesIt()
        {
            Fleet fleet = new Fleet(1, rotation: M.AxisAngle(V3.Right, -0.17f), height: 0.8f);
            PlaneGround ground = PlaneGround.Slope(-0.17f);
            Run(fleet, ref ground, 240);
            V3 start = fleet.Bodies[0].Position;
            Run(fleet, ref ground, 600);
            Assert.True(M.Length(fleet.Bodies[0].Position - start) < 0.005f, M.Length(fleet.Bodies[0].Position - start).ToString());
            for (int i = 0; i < 120; i++)
            {
                fleet.Inputs[0].Throttle = 1f;
                fleet.Step(ref ground, Dt);
            }

            Assert.True(M.Length(fleet.Bodies[0].Position - start) > 1f);
        }

        [Theory]
        [InlineData(6f)]
        [InlineData(12f)]
        [InlineData(70f)]
        public void LateralGripFollowsTheCurveForASideSlip(float degrees)
        {
            Fleet fleet = Settled(1, f =>
            {
                NoAero(f);
                UnityCurve(f);
                for (int w = 0; w < 4; w++)
                {
                    f.WheelSpecs[w].AntiRollStiffness = 0f;
                }
            });
            float angle = degrees * M.DegToRad;
            M.SinCos(angle, out float s, out float c);
            fleet.Bodies[0].LinearVelocity = new V3(s, 0f, c) * 20f;
            for (int w = 0; w < 4; w++)
            {
                fleet.Wheels[w].AngularVelocity = 20f * c / fleet.WheelSpecs[w].Radius;
                fleet.Wheels[w].SlipLateral = 0f;
                fleet.Wheels[w].SlipLongitudinal = 0f;
            }

            PlaneGround ground = PlaneGround.Flat;
            fleet.Step(ref ground, Dt);
            FrictionCurve curve = fleet.WheelSpecs[0].Friction;
            float expected = curve.Evaluate(degrees / 90f);
            for (int w = 0; w < 4; w++)
            {
                float lateral = -fleet.Contacts[w].FrictionImpulse.x;
                float load = fleet.Contacts[w].SuspensionImpulse.y;
                Assert.InRange(lateral / load, expected * 0.98f, expected * 1.02f);
            }
        }

        [Fact]
        public void ALockedWheelLosesSideGripByTheFrictionCircle()
        {
            Fleet fleet = Settled(1, f =>
            {
                NoAero(f);
                UnityCurve(f);
                f.Specs[0].MaxBrakeTorque = 40000f;
                f.Specs[0].SwapThrottleAndBrakeInReverse = false;
                for (int w = 0; w < 4; w++)
                {
                    f.WheelSpecs[w].AntiRollStiffness = 0f;
                }
            });
            float angle = 6f * M.DegToRad;
            M.SinCos(angle, out float s, out float c);
            fleet.Bodies[0].LinearVelocity = new V3(s, 0f, c) * 20f;
            for (int w = 0; w < 4; w++)
            {
                fleet.Wheels[w].AngularVelocity = 0f;
                fleet.Wheels[w].SlipLateral = 0f;
                fleet.Wheels[w].SlipLongitudinal = 1f;
            }

            fleet.Inputs[0].Brake = 1f;
            PlaneGround ground = PlaneGround.Flat;
            fleet.Step(ref ground, Dt);
            FrictionCurve curve = fleet.WheelSpecs[0].Friction;
            float circle = 0.75f * 0.75f * 0.75f;
            float expected = curve.Evaluate(6f / 90f) * (1f - circle);
            for (int w = 0; w < 4; w++)
            {
                float lateral = -fleet.Contacts[w].FrictionImpulse.x;
                float load = fleet.Contacts[w].SuspensionImpulse.y;
                Assert.InRange(lateral / load, expected * 0.98f, expected * 1.02f);
            }
        }

        [Fact]
        public void SteadyCorneringSettlesWithinTheGripLimit()
        {
            Fleet fleet = Settled(12, NoAero);
            PlaneGround ground = PlaneGround.Flat;
            float[] yaw = new float[60];
            for (int i = 0; i < 600; i++)
            {
                float speed = fleet.ForwardSpeed(0);
                fleet.Inputs[0].Steering = 0.4f;
                fleet.Inputs[0].Throttle = speed < 12f ? 0.35f : 0f;
                fleet.Step(ref ground, Dt);
                if (i >= 540)
                {
                    yaw[i - 540] = fleet.Bodies[0].AngularVelocity.y;
                }
            }

            float min = float.MaxValue;
            float max = float.MinValue;
            foreach (float value in yaw)
            {
                min = MathF.Min(min, value);
                max = MathF.Max(max, value);
            }

            Assert.True(min > 0.3f, min.ToString());
            Assert.True(max - min < 0.1f * max, $"{min} {max}");
            V3 lateral = default;
            for (int w = 0; w < 4; w++)
            {
                lateral += fleet.Contacts[w].FrictionImpulse;
            }

            float grip = fleet.WheelSpecs[0].Friction.PeakGrip * VehiclePresets.CarMass * G * Dt;
            Assert.True(MathF.Sqrt(lateral.x * lateral.x + lateral.z * lateral.z) <= grip * 1.05f);
        }

        [Fact]
        public void TheSpeedLimiterCapsWheelSpinAndCarSpeed()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                f.Specs[0].SpeedLimit = 15f;
            });
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 900; i++)
            {
                fleet.Inputs[0].Throttle = 1f;
                fleet.Step(ref ground, Dt);
                for (int w = 0; w < 4; w++)
                {
                    Assert.True(MathF.Abs(fleet.Wheels[w].AngularVelocity) <= 15f / fleet.WheelSpecs[w].Radius * 1.0001f);
                }
            }

            Assert.InRange(fleet.ForwardSpeed(0), 14.5f, 15.2f);
        }

        [Fact]
        public void TheRevLimiterCapsDrivenWheelsInGear()
        {
            Fleet fleet = Settled(12, f =>
            {
                NoAero(f);
                f.Specs[0].AutomaticTransmission = false;
            });
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].ShiftUp = true;
            fleet.Inputs[0].Throttle = 1f;
            fleet.Step(ref ground, Dt);
            fleet.Inputs[0].ShiftUp = false;
            Assert.Equal(1, fleet.States[0].Gear);
            float cap = fleet.Specs[0].EngineMaxAngularVelocity / MathF.Abs(fleet.States[0].GearRatio);
            for (int i = 0; i < 600; i++)
            {
                fleet.Step(ref ground, Dt);
                for (int w = 2; w < 4; w++)
                {
                    Assert.True(MathF.Abs(fleet.Wheels[w].AngularVelocity) <= cap * 1.0001f);
                }
            }

            Assert.True(fleet.Wheels[2].AngularVelocity > cap * 0.95f);
        }

        [Fact]
        public void SteeringMovesAtItsRateTowardsASpeedScaledTarget()
        {
            Fleet fleet = Settled(12);
            Launch(fleet, 20f);
            PlaneGround ground = PlaneGround.Flat;
            ref VehicleSpec spec = ref fleet.Specs[0];
            float previous = fleet.States[0].SteeringPosition;
            for (int i = 0; i < 30; i++)
            {
                float speed = MathF.Abs((M.Conjugate(fleet.Bodies[0].Rotation) * fleet.Bodies[0].LinearVelocity).z);
                float target = M.Lerp(spec.SteerSensitivityLowSpeed, spec.SteerSensitivityHighSpeed, M.Saturate(speed / spec.SteerSensitivityReferenceSpeed));
                fleet.Inputs[0].Steering = 1f;
                fleet.Step(ref ground, Dt);
                float position = fleet.States[0].SteeringPosition;
                Assert.True(position - previous <= spec.SteerSpeed * Dt * 1.0001f);
                Assert.True(position <= target + 1e-5f);
                previous = position;
            }

            float last = MathF.Abs((M.Conjugate(fleet.Bodies[0].Rotation) * fleet.Bodies[0].LinearVelocity).z);
            Assert.True(previous > 0.5f * M.Lerp(spec.SteerSensitivityLowSpeed, spec.SteerSensitivityHighSpeed, M.Saturate(last / spec.SteerSensitivityReferenceSpeed)));
        }

        [Theory]
        [InlineData(1f)]
        [InlineData(0.5f)]
        public void AckermannTurnsTheInnerWheelFurther(float lockFraction)
        {
            Fleet fleet = new Fleet(1);
            fleet.Specs[0].SteerSpeed = 0f;
            fleet.Specs[0].SteerSensitivityHighSpeed = 1f;
            fleet.Inputs[0].Steering = lockFraction;
            PlaneGround ground = PlaneGround.Flat;
            fleet.Step(ref ground, Dt);
            float max = fleet.WheelSpecs[0].MaxSteerAngle;
            float a = fleet.WheelSpecs[0].Ackermann;
            Assert.Equal(max * lockFraction, fleet.Wheels[0].SteerAngle, 5);
            Assert.Equal(max * lockFraction * (1f + a * lockFraction), fleet.Wheels[1].SteerAngle, 5);
        }

        [Theory]
        [InlineData(1, 1f)]
        [InlineData(2, -1f)]
        public void RemovingWheelSteeringLimitClearsPreviousAngle(int substeps, float steering)
        {
            Fleet fleet = new Fleet(1);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Specs[0].Substeps = substeps;
            fleet.Specs[0].SteerSpeed = 0f;
            fleet.Specs[0].SteerSensitivityHighSpeed = 1f;
            fleet.Inputs[0].Steering = steering;
            fleet.Step(ref ground, Dt);
            float prior = fleet.Wheels[0].SteerAngle;
            Assert.True(prior * steering > 0f);
            Assert.True(fleet.Wheels[1].SteerAngle * steering > 0f);

            float limit = fleet.WheelSpecs[0].MaxSteerAngle;
            fleet.WheelSpecs[0].MaxSteerAngle = 0f;
            fleet.Specs[0].Disabled = 1;
            fleet.Step(ref ground, Dt);
            Assert.Equal(prior, fleet.Wheels[0].SteerAngle);

            fleet.Specs[0].Disabled = 0;
            fleet.Step(ref ground, Dt);
            Assert.Equal(0f, fleet.Wheels[0].SteerAngle);
            Assert.True(fleet.Wheels[1].SteerAngle * steering > 0f);

            fleet.Inputs[0].Steering = -steering;
            fleet.Step(ref ground, Dt);
            Assert.Equal(0f, fleet.Wheels[0].SteerAngle);
            Assert.True(fleet.Wheels[1].SteerAngle * steering < 0f);
            fleet.WheelSpecs[0].MaxSteerAngle = limit;
            fleet.Step(ref ground, Dt);
            Assert.True(fleet.Wheels[0].SteerAngle * steering < 0f);
        }

        [Fact]
        public void TheGearboxShiftsUpAtTheWheelSpeedForTheShiftPoint()
        {
            Fleet fleet = Settled(12);
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].Throttle = 1f;
            fleet.Step(ref ground, Dt);
            Assert.Equal(1, fleet.States[0].Gear);
            int shifts = 0;
            for (int i = 0; i < 900 && fleet.States[0].Gear < 4; i++)
            {
                int gear = fleet.States[0].Gear;
                float ratio = fleet.States[0].GearRatio;
                fleet.Step(ref ground, Dt);
                if (fleet.States[0].Gear == gear + 1)
                {
                    shifts++;
                    float threshold = fleet.Specs[0].ShiftUpAngularVelocity / ratio * fleet.WheelSpecs[2].Radius;
                    Assert.True(fleet.Telemetry[0].RelativeForwardSpeed >= threshold, $"{fleet.Telemetry[0].RelativeForwardSpeed} < {threshold}");
                    Assert.True((fleet.Telemetry[0].Events & VehicleEvents.ShiftedUp) != 0);
                }
            }

            Assert.Equal(3, shifts);
        }

        [Fact]
        public void TheEngineRevsFreelyInNeutralAndLocksToTheWheelsInGear()
        {
            Fleet fleet = Settled(12, f => f.Specs[0].AutomaticTransmission = false);
            fleet.States[0].EngineRunning = 1;
            PlaneGround ground = PlaneGround.Flat;
            fleet.Inputs[0].Throttle = 0.5f;
            float before = fleet.States[0].EngineAngularVelocity;
            fleet.Step(ref ground, Dt);
            float fraction = M.Saturate(before / fleet.Specs[0].EngineMaxAngularVelocity);
            float torque = VehicleSimulation.SampleCurve(fleet.Table, 0, 7, fraction) * fleet.Specs[0].EngineMaxTorque * 0.5f;
            Assert.Equal(before + torque / fleet.Specs[0].EngineInertia * Dt, fleet.States[0].EngineAngularVelocity, 3);
            Run(fleet, ref ground, 240);
            Assert.Equal(fleet.Specs[0].EngineMaxAngularVelocity, fleet.States[0].EngineAngularVelocity);
            fleet.Inputs[0].ShiftUp = true;
            fleet.Step(ref ground, Dt);
            fleet.Inputs[0].ShiftUp = false;
            Run(fleet, ref ground, 30);
            float reference = (fleet.Wheels[2].AngularVelocity + fleet.Wheels[3].AngularVelocity) * 0.5f;
            fleet.Step(ref ground, Dt);
            Assert.Equal(reference * fleet.States[0].GearRatio, fleet.States[0].EngineAngularVelocity, 2);
        }

        [Fact]
        public void AeroDragTakesTheExpectedImpulse()
        {
            Fleet fleet = new Fleet(1, height: 50f);
            fleet.Specs[0].DownforceCoefficient = 0f;
            fleet.Bodies[0].LinearVelocity = new V3(0f, 0f, 30f);
            NoGround ground = default;
            fleet.Step(ref ground, Dt);
            V3 size = VehiclePresets.CarSize;
            float expected = 0.6125f * fleet.Specs[0].DragCoefficient * size.x * size.y * 30f * 30f * Dt;
            float actual = (30f - fleet.Bodies[0].LinearVelocity.z) * VehiclePresets.CarMass;
            Assert.InRange(actual, expected * 0.999f, expected * 1.001f);
        }

        [Fact]
        public void DownforceAddsToTheSuspensionLoad()
        {
            Fleet plain = Settled(12, NoAero);
            Fleet pressed = Settled(12, f =>
            {
                f.Specs[0].DragCoefficient = 0f;
                f.Specs[0].DownforceCoefficient = 0.8f;
            });
            Launch(plain, 30f);
            Launch(pressed, 30f);
            PlaneGround ground = PlaneGround.Flat;
            Run(plain, ref ground, 120);
            Run(pressed, ref ground, 120);
            float Load(Fleet f)
            {
                float total = 0f;
                for (int w = 0; w < 4; w++)
                {
                    total += f.Contacts[w].SuspensionImpulse.y;
                }

                return total / Dt;
            }

            float speed = pressed.ForwardSpeed(0);
            V3 size = VehiclePresets.CarSize;
            float expected = 0.6125f * 0.8f * size.x * size.z * speed * speed;
            Assert.InRange(Load(pressed) - Load(plain), expected * 0.9f, expected * 1.1f);
        }

        [Fact]
        public void TheAntiRollBarPushesTheCompressedSideOnlyWhenBothWheelsTouch()
        {
            Fleet with = new Fleet(1, rotation: M.AxisAngle(V3.Forward, 0.05f));
            Fleet without = new Fleet(1, rotation: M.AxisAngle(V3.Forward, 0.05f));
            with.Specs[0].Substeps = 1;
            without.Specs[0].Substeps = 1;
            for (int w = 0; w < 4; w++)
            {
                without.WheelSpecs[w].AntiRollStiffness = 0f;
            }

            PlaneGround ground = PlaneGround.Flat;
            with.Step(ref ground, Dt);
            without.Step(ref ground, Dt);
            float k = with.WheelSpecs[0].AntiRollStiffness;
            for (int w = 0; w < 4; w++)
            {
                int pair = with.WheelSpecs[w].AxlePair;
                float delta = with.Wheels[pair].SuspensionLength - with.Wheels[w].SuspensionLength;
                float extra = (with.Contacts[w].SuspensionImpulse - without.Contacts[w].SuspensionImpulse).y;
                Assert.InRange(extra, 0.5f * k * delta * Dt - 0.5f, 0.5f * k * delta * Dt + 0.5f);
            }

            Fleet lifted = new Fleet(1);
            LeftSideGround half = new LeftSideGround { Plane = PlaneGround.Flat, SplitX = 0f };
            lifted.Specs[0].Substeps = 1;
            Fleet liftedNoBar = new Fleet(1);
            liftedNoBar.Specs[0].Substeps = 1;
            for (int w = 0; w < 4; w++)
            {
                liftedNoBar.WheelSpecs[w].AntiRollStiffness = 0f;
            }

            lifted.Step(ref half, Dt);
            liftedNoBar.Step(ref half, Dt);
            for (int w = 0; w < 4; w++)
            {
                Assert.Equal(liftedNoBar.Contacts[w].SuspensionImpulse, lifted.Contacts[w].SuspensionImpulse);
            }
        }

        [Fact]
        public void DoublingTheSubstepsChangesLittle()
        {
            Fleet twelve = Settled(12, NoAero);
            Fleet twentyFour = Settled(24, NoAero);
            for (int w = 0; w < 4; w++)
            {
                Assert.InRange(twelve.Wheels[w].SuspensionLength - twentyFour.Wheels[w].SuspensionLength, -0.003f, 0.003f);
            }

            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 180; i++)
            {
                twelve.Inputs[0].Throttle = twentyFour.Inputs[0].Throttle = 0.7f;
                twelve.Inputs[0].Steering = twentyFour.Inputs[0].Steering = i > 90 ? 0.3f : 0f;
                twelve.Step(ref ground, Dt);
                twentyFour.Step(ref ground, Dt);
            }

            Assert.True(M.Length(twelve.Bodies[0].Position - twentyFour.Bodies[0].Position) < 0.25f,
                $"{twelve.Bodies[0].Position} vs {twentyFour.Bodies[0].Position}");
        }

        [Fact]
        public void SteppingVehiclesInAnyOrderGivesTheSameBits()
        {
            Fleet forward = new Fleet(6);
            Fleet backward = new Fleet(6);
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 240; i++)
            {
                for (int v = 0; v < 6; v++)
                {
                    forward.Inputs[v].Throttle = backward.Inputs[v].Throttle = (v + i) % 3 == 0 ? 1f : 0.3f;
                    forward.Inputs[v].Steering = backward.Inputs[v].Steering = v % 2 == 0 ? 0.5f : -0.2f;
                }

                forward.Step(ref ground, Dt);
                for (int v = 5; v >= 0; v--)
                {
                    backward.Step(ref ground, Dt, v, v + 1);
                }
            }

            Assert.Equal(forward.Digest(), backward.Digest());
        }

        [Fact]
        public void ADropWithNoSpeedAndNoSpinStaysFinite()
        {
            Fleet fleet = new Fleet(1, height: 1.2f);
            fleet.Specs[0].Substeps = 12;
            PlaneGround ground = PlaneGround.Flat;
            for (int i = 0; i < 120; i++)
            {
                fleet.Step(ref ground, Dt);
                for (int w = 0; w < 4; w++)
                {
                    Assert.True(float.IsFinite(fleet.Wheels[w].SlipLongitudinal));
                    Assert.True(float.IsFinite(fleet.Wheels[w].SlipLateral));
                    Assert.True(float.IsFinite(fleet.Wheels[w].AngularVelocity));
                }

                Assert.True(float.IsFinite(fleet.Bodies[0].Position.y));
            }
        }
    }
}
