using System;

namespace Py.Vehicles
{
    public static class VehiclePresets
    {
        public const int CarWheelCount = 4;
        public const int CarTableLength = 15;
        public const float CarMass = 1500f;
        public static readonly V3 CarSize = new V3(1.8f, 1.2f, 4.2f);
        public static readonly V3 CarCenterOfMass = new V3(0f, -0.25f, 0f);

        public static void WriteCarTable(Span<float> table, int start)
        {
            ReadOnlySpan<float> values = stackalloc float[CarTableLength]
            {
                0.55f, 0.75f, 0.9f, 1f, 0.97f, 0.85f, 0.65f,
                3.5f, 2.2f, 1.5f, 1.15f, 0.92f, 0.76f,
                -3.2f,
                0f,
            };
            values.CopyTo(table.Slice(start, CarTableLength));
        }

        public static VehicleSpec Car(int firstWheel, int tableStart)
        {
            return new VehicleSpec
            {
                FirstWheel = firstWheel,
                WheelCount = CarWheelCount,
                Substeps = 2,
                Dimensions = CarSize,
                VirtualScale = VehicleSpec.VirtualScaleForLength(CarSize.z),
                EngineMaxAngularVelocity = 733f,
                EngineIdleAngularVelocity = 105f,
                EngineMaxTorque = 420f,
                EngineInertia = 0.25f,
                TorqueCurveStart = tableStart,
                TorqueCurveCount = 7,
                EngineSpeedSource = EngineSpeedSource.Average,
                EngineStartsOnThrottle = true,
                AutomaticTransmission = true,
                SwapThrottleAndBrakeInReverse = true,
                ForwardGearStart = tableStart + 7,
                ForwardGearCount = 6,
                ReverseGearStart = tableStart + 13,
                ReverseGearCount = 1,
                FinalDriveRatio = 3.4f,
                ShiftUpAngularVelocity = 620f,
                ShiftDownAngularVelocity = 300f,
                SteerSpeed = 3f,
                SteerSensitivityLowSpeed = 1f,
                SteerSensitivityHighSpeed = 0.35f,
                SteerSensitivityReferenceSpeed = 40f,
                MaxBrakeTorque = 3000f,
                SpeedLimit = 0f,
                DragCoefficient = 0.3f,
                DownforceCoefficient = 0.1f,
            };
        }

        public static void WriteCarWheels(Span<WheelSpec> wheels, int first, bool rearDrive, bool frontDrive)
        {
            for (int i = 0; i < CarWheelCount; i++)
            {
                bool front = i < 2;
                bool left = (i & 1) == 0;
                bool driven = front ? frontDrive : rearDrive;
                wheels[first + i] = new WheelSpec
                {
                    SuspensionPosition = new V3(left ? -0.8f : 0.8f, -0.15f, front ? 1.35f : -1.35f),
                    SuspensionRotation = Q.Identity,
                    Radius = 0.35f,
                    Width = 0.25f,
                    Mass = 20f,
                    SuspensionMaxLength = 0.3f,
                    SpringStiffness = 45000f,
                    SpringDamping = 3200f,
                    AntiRollStiffness = 20000f,
                    Friction = FrictionCurve.Road,
                    FrictionCircleStrength = 0.6f,
                    AxlePair = left ? i + 1 : i - 1,
                    MaxSteerAngle = front ? 0.61f : 0f,
                    Ackermann = front ? 0.15f : 0f,
                    MotorShare = driven ? 1f : 0f,
                    BrakeShare = front ? 1f : 0.6f,
                    HandbrakeShare = front ? 0f : 2f,
                    SpinResistanceTorque = 8f,
                    Filter = Filter.Default,
                    Shape = WheelShapes.Ray,
                };
            }
        }

        public static VehicleBody CarBody(V3 position, Q rotation) =>
            VehicleBody.FromBox(position, rotation, CarMass, CarSize, CarCenterOfMass);
    }
}
