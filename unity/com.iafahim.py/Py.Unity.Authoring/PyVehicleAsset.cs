#if PY_ENTITIES
using Py.Vehicles;
using UnityEngine;

namespace Py.Unity
{
    [CreateAssetMenu(menuName = "py/Vehicle", fileName = "py Vehicle")]
    public sealed class PyVehicleAsset : ScriptableObject
    {
        static VehicleSpec Car => VehiclePresets.Car(0, 0);

        static WheelSpec CarWheel(int index)
        {
            var wheels = new WheelSpec[VehiclePresets.CarWheelCount];
            VehiclePresets.WriteCarWheels(wheels, 0, true, false);
            return wheels[index];
        }

        static float[] CarTable(int start, int count)
        {
            var table = new float[VehiclePresets.CarTableLength];
            VehiclePresets.WriteCarTable(table, 0);
            var part = new float[count];
            System.Array.Copy(table, start, part, 0, count);
            return part;
        }

        static PyWheelPlacement[] CarPlacements()
        {
            var placements = new PyWheelPlacement[VehiclePresets.CarWheelCount];
            for (int i = 0; i < placements.Length; i++)
            {
                var wheel = CarWheel(i);
                placements[i] = new PyWheelPlacement
                {
                    Position = PyAuthoringMath.ToVector(wheel.SuspensionPosition),
                    MaxSteerDegrees = wheel.MaxSteerAngle / PyAuthoringMath.DegreesToRadians,
                    Ackermann = wheel.Ackermann,
                    MotorShare = wheel.MotorShare,
                    BrakeShare = wheel.BrakeShare,
                    HandbrakeShare = wheel.HandbrakeShare,
                    AxlePair = wheel.AxlePair
                };
            }
            return placements;
        }

        [Header("Chassis")]
        [Tooltip("Mass in kg.")]
        [Min(1f)] public float Mass = VehiclePresets.CarMass;
        [Tooltip("Full size of the chassis box in metres: width, height, length.")]
        public Vector3 Size = PyAuthoringMath.ToVector(VehiclePresets.CarSize);
        [Tooltip("Centre of mass in metres from the chassis pivot. Lower is harder to roll over.")]
        public Vector3 CenterOfMass = PyAuthoringMath.ToVector(VehiclePresets.CarCenterOfMass);
        [Tooltip("Velocity lost per second to damping, besides drag. 0 for none.")]
        [Min(0f)] public float LinearDamping;
        [Tooltip("Spin lost per second to damping. 0 for none.")]
        [Min(0f)] public float AngularDamping;
        [Tooltip("Wheel and suspension substeps per fixed tick. More is steadier and costs time.")]
        [Range(1, 48)] public int Substeps = Car.Substeps;
        [Tooltip("The layers the chassis is on.")]
        public LayerMask BelongsTo = -1;
        [Tooltip("The layers the chassis collides with.")]
        public LayerMask CollidesWith = -1;

        [Header("Wheels")]
        [Tooltip("One entry per wheel.")]
        public PyWheelPlacement[] Wheels = CarPlacements();
        [Tooltip("The layers the wheels drive on.")]
        public LayerMask WheelsCollideWith = -1;
        [Tooltip("Wheel radius in metres.")]
        [Min(0.01f)] public float WheelRadius = CarWheel(0).Radius;
        [Tooltip("Wheel width in metres.")]
        [Min(0.01f)] public float WheelWidth = CarWheel(0).Width;
        [Tooltip("Wheel mass in kg.")]
        [Min(0.01f)] public float WheelMass = CarWheel(0).Mass;
        [Tooltip("Suspension travel in metres.")]
        [Min(0.01f)] public float SuspensionLength = CarWheel(0).SuspensionMaxLength;
        [Tooltip("Spring stiffness in newtons per metre.")]
        [Min(0f)] public float SpringStiffness = CarWheel(0).SpringStiffness;
        [Tooltip("Spring damping in newton seconds per metre.")]
        [Min(0f)] public float SpringDamping = CarWheel(0).SpringDamping;
        [Tooltip("Anti-roll bar stiffness in newtons per metre between the two wheels of an axle.")]
        [Min(0f)] public float AntiRollStiffness = CarWheel(0).AntiRollStiffness;
        [Tooltip("Slip at which the tyre grips most (0.1 is 10 percent).")]
        [Min(0f)] public float PeakSlip = CarWheel(0).Friction.PeakSlip;
        [Tooltip("Grip at Peak Slip, as a multiple of the load.")]
        [Min(0f)] public float PeakGrip = CarWheel(0).Friction.PeakGrip;
        [Tooltip("Slip past which the tyre is fully sliding.")]
        [Min(0f)] public float TailSlip = CarWheel(0).Friction.TailSlip;
        [Tooltip("Grip while fully sliding, as a multiple of the load.")]
        [Min(0f)] public float TailGrip = CarWheel(0).Friction.TailGrip;
        [Tooltip("How much braking or driving takes grip away from cornering, 0 to 1.")]
        [Range(0f, 1f)] public float FrictionCircleStrength = CarWheel(0).FrictionCircleStrength;
        [Tooltip("Rolling resistance in newton metres.")]
        [Min(0f)] public float SpinResistanceTorque = CarWheel(0).SpinResistanceTorque;

        [Header("Engine")]
        [Tooltip("Peak torque in newton metres.")]
        [Min(0f)] public float EngineMaxTorque = Car.EngineMaxTorque;
        [Tooltip("Top engine speed in radians per second (733 is about 7,000 rpm).")]
        [Min(1f)] public float EngineMaxAngularVelocity = Car.EngineMaxAngularVelocity;
        [Tooltip("Idle engine speed in radians per second (105 is about 1,000 rpm).")]
        [Min(0f)] public float EngineIdleAngularVelocity = Car.EngineIdleAngularVelocity;
        [Tooltip("Engine inertia in kg square metres. Higher revs up slower.")]
        [Min(0.001f)] public float EngineInertia = Car.EngineInertia;
        [Tooltip("Torque from idle to top speed, as a fraction of the peak, evenly spaced.")]
        public float[] TorqueCurve = CarTable(Car.TorqueCurveStart, Car.TorqueCurveCount);
        [Tooltip("Start the engine when the throttle is pressed.")]
        public bool EngineStartsOnThrottle = Car.EngineStartsOnThrottle;

        [Header("Gearbox")]
        [Tooltip("Shift by itself.")]
        public bool AutomaticTransmission = Car.AutomaticTransmission;
        [Tooltip("Forward gear ratios, first gear first.")]
        public float[] ForwardGears = CarTable(Car.ForwardGearStart, Car.ForwardGearCount);
        [Tooltip("Reverse gear ratio. Negative.")]
        public float ReverseGear = CarTable(Car.ReverseGearStart, 1)[0];
        [Tooltip("Final drive ratio, multiplied with every gear.")]
        [Min(0.01f)] public float FinalDriveRatio = Car.FinalDriveRatio;
        [Tooltip("Engine speed that shifts up, in radians per second.")]
        [Min(0f)] public float ShiftUpAngularVelocity = Car.ShiftUpAngularVelocity;
        [Tooltip("Engine speed that shifts down, in radians per second.")]
        [Min(0f)] public float ShiftDownAngularVelocity = Car.ShiftDownAngularVelocity;
        [Tooltip("In reverse, the brake pedal drives and the throttle brakes.")]
        public bool SwapThrottleAndBrakeInReverse = Car.SwapThrottleAndBrakeInReverse;

        [Header("Steering and brakes")]
        [Tooltip("How fast the wheels turn to the stick, per second.")]
        [Min(0f)] public float SteerSpeed = Car.SteerSpeed;
        [Tooltip("Steering at a standstill, 0 to 1.")]
        [Range(0f, 1f)] public float SteerSensitivityLowSpeed = Car.SteerSensitivityLowSpeed;
        [Tooltip("Steering at the reference speed and above, 0 to 1.")]
        [Range(0f, 1f)] public float SteerSensitivityHighSpeed = Car.SteerSensitivityHighSpeed;
        [Tooltip("Speed in metres per second at which steering reaches the high-speed sensitivity.")]
        [Min(0.01f)] public float SteerSensitivityReferenceSpeed = Car.SteerSensitivityReferenceSpeed;
        [Tooltip("Full brake torque in newton metres, before each wheel's brake share.")]
        [Min(0f)] public float MaxBrakeTorque = Car.MaxBrakeTorque;

        [Header("Air")]
        [Tooltip("Top speed in metres per second. 0 for none.")]
        [Min(0f)] public float SpeedLimit = Car.SpeedLimit;
        [Tooltip("Air drag coefficient.")]
        [Min(0f)] public float DragCoefficient = Car.DragCoefficient;
        [Tooltip("Downforce coefficient.")]
        [Min(0f)] public float DownforceCoefficient = Car.DownforceCoefficient;

        public PyVehicleDefinition ToDefinition()
        {
            var spec = Car;
            spec.FirstWheel = 0;
            spec.WheelCount = Wheels.Length;
            spec.Substeps = Substeps;
            spec.Dimensions = PyAuthoringMath.ToPy(Size);
            spec.VirtualScale = VehicleSpec.VirtualScaleForLength(Size.z);
            spec.EngineMaxAngularVelocity = EngineMaxAngularVelocity;
            spec.EngineIdleAngularVelocity = EngineIdleAngularVelocity;
            spec.EngineMaxTorque = EngineMaxTorque;
            spec.EngineInertia = EngineInertia;
            spec.TorqueCurveStart = 0;
            spec.TorqueCurveCount = TorqueCurve.Length;
            spec.EngineStartsOnThrottle = EngineStartsOnThrottle;
            spec.AutomaticTransmission = AutomaticTransmission;
            spec.SwapThrottleAndBrakeInReverse = SwapThrottleAndBrakeInReverse;
            spec.ForwardGearStart = TorqueCurve.Length;
            spec.ForwardGearCount = ForwardGears.Length;
            spec.ReverseGearStart = TorqueCurve.Length + ForwardGears.Length;
            spec.ReverseGearCount = 1;
            spec.FinalDriveRatio = FinalDriveRatio;
            spec.ShiftUpAngularVelocity = ShiftUpAngularVelocity;
            spec.ShiftDownAngularVelocity = ShiftDownAngularVelocity;
            spec.SteerSpeed = SteerSpeed;
            spec.SteerSensitivityLowSpeed = SteerSensitivityLowSpeed;
            spec.SteerSensitivityHighSpeed = SteerSensitivityHighSpeed;
            spec.SteerSensitivityReferenceSpeed = SteerSensitivityReferenceSpeed;
            spec.MaxBrakeTorque = MaxBrakeTorque;
            spec.SpeedLimit = SpeedLimit;
            spec.DragCoefficient = DragCoefficient;
            spec.DownforceCoefficient = DownforceCoefficient;
            return new PyVehicleDefinition
            {
                Spec = spec,
                HalfExtents = PyAuthoringMath.ToPy(Size) * 0.5f,
                CenterOfMass = PyAuthoringMath.ToPy(CenterOfMass),
                Filter = PyAuthoringMath.ToFilter(BelongsTo, CollidesWith),
                Mass = Mass,
                LinearDamping = LinearDamping,
                AngularDamping = AngularDamping
            };
        }

        public WheelSpec ToWheel(int index)
        {
            var placement = Wheels[index];
            var wheel = CarWheel(0);
            wheel.SuspensionPosition = PyAuthoringMath.ToPy(placement.Position);
            wheel.SuspensionRotation = Q.Identity;
            wheel.Radius = WheelRadius;
            wheel.Width = WheelWidth;
            wheel.Mass = WheelMass;
            wheel.SuspensionMaxLength = SuspensionLength;
            wheel.SpringStiffness = SpringStiffness;
            wheel.SpringDamping = SpringDamping;
            wheel.AntiRollStiffness = AntiRollStiffness;
            wheel.Friction = new FrictionCurve(PeakSlip, PeakGrip, TailSlip, TailGrip);
            wheel.FrictionCircleStrength = FrictionCircleStrength;
            wheel.AxlePair = placement.AxlePair;
            wheel.MaxSteerAngle = placement.MaxSteerDegrees * PyAuthoringMath.DegreesToRadians;
            wheel.Ackermann = placement.Ackermann;
            wheel.MotorShare = placement.MotorShare;
            wheel.BrakeShare = placement.BrakeShare;
            wheel.HandbrakeShare = placement.HandbrakeShare;
            wheel.SpinResistanceTorque = SpinResistanceTorque;
            wheel.Filter = new Filter(0xffffffffu, (uint)WheelsCollideWith.value);
            wheel.Shape = WheelShapes.Ray;
            return wheel;
        }

        public int TableLength => TorqueCurve.Length + ForwardGears.Length + 1;

        public float TableValue(int index) =>
            index < TorqueCurve.Length ? TorqueCurve[index] :
            index < TorqueCurve.Length + ForwardGears.Length ? ForwardGears[index - TorqueCurve.Length] :
            ReverseGear;
    }
}
#endif
