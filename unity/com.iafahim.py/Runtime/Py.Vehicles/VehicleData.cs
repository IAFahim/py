using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py.Vehicles
{
    [StructLayout(LayoutKind.Sequential)]
    public struct FrictionCurve
    {
        public float PeakSlip;
        public float PeakGrip;
        public float TailSlip;
        public float TailGrip;

        public FrictionCurve(float peakSlip, float peakGrip, float tailSlip, float tailGrip)
        {
            PeakSlip = peakSlip;
            PeakGrip = peakGrip;
            TailSlip = tailSlip;
            TailGrip = tailGrip;
        }

        public static FrictionCurve Road => new FrictionCurve(0.1f, 1.1f, 0.6f, 0.9f);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float Evaluate(float slip)
        {
            if (slip <= 0f || PeakSlip <= 0f || TailSlip <= PeakSlip)
            {
                return 0f;
            }

            if (slip <= PeakSlip)
            {
                return PeakGrip * (slip / PeakSlip);
            }

            if (slip >= TailSlip)
            {
                return TailGrip;
            }

            return M.Lerp(PeakGrip, TailGrip, (slip - PeakSlip) / (TailSlip - PeakSlip));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float MaximumGrip(float slip) => slip < PeakSlip ? PeakGrip : Evaluate(slip);
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct WheelSpec
    {
        public V3 SuspensionPosition;
        public Q SuspensionRotation;
        public float Radius;
        public float Width;
        public float Mass;
        public float SuspensionMaxLength;
        public float SpringStiffness;
        public float SpringDamping;
        public float AntiRollStiffness;
        public FrictionCurve Friction;
        public float FrictionCircleStrength;
        public int AxlePair;
        public float MaxSteerAngle;
        public float Ackermann;
        public float MotorShare;
        public float BrakeShare;
        public float HandbrakeShare;
        public float SpinResistanceTorque;
        public Filter Filter;
        public int Shape;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct WheelState
    {
        public float SteerAngle;
        public float AngularVelocity;
        public float RotationAngle;
        public float SuspensionLength;
        public float SlipLongitudinal;
        public float SlipLateral;
        public V3 StaticAnchor;
        public byte StaticAnchorSet;
        public byte Grounded;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct WheelContact
    {
        public V3 Point;
        public V3 Normal;
        public V3 GroundVelocity;
        public V3 SuspensionImpulse;
        public V3 FrictionImpulse;
        public float SpeedLongitudinal;
        public float SpeedLateral;
        public float MotorTorque;
        public float BrakeTorque;
        public int Body;
        public uint Surface;
        public float Grip;
        public byte Grounded;
        public WheelEvents Events;
    }

    public enum WheelEvents : byte
    {
        None = 0,
        Landed = 1,
        Lifted = 2,
    }

    public enum EngineSpeedSource : byte
    {
        Average,
        Minimum,
        Maximum,
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct VehicleSpec
    {
        public int Disabled;
        public int FirstWheel;
        public int WheelCount;
        public int Substeps;
        public V3 Dimensions;
        public float VirtualScale;
        public float EngineMaxAngularVelocity;
        public float EngineIdleAngularVelocity;
        public float EngineMaxTorque;
        public float EngineInertia;
        public int TorqueCurveStart;
        public int TorqueCurveCount;
        public EngineSpeedSource EngineSpeedSource;
        public bool EngineStartsOnThrottle;
        public bool AutomaticTransmission;
        public bool SwapThrottleAndBrakeInReverse;
        public int ForwardGearStart;
        public int ForwardGearCount;
        public int ReverseGearStart;
        public int ReverseGearCount;
        public float FinalDriveRatio;
        public float ShiftUpAngularVelocity;
        public float ShiftDownAngularVelocity;
        public float SteerSpeed;
        public float SteerSensitivityLowSpeed;
        public float SteerSensitivityHighSpeed;
        public float SteerSensitivityReferenceSpeed;
        public float MaxBrakeTorque;
        public float SpeedLimit;
        public float DragCoefficient;
        public V3 DragOffset;
        public float DownforceCoefficient;
        public V3 DownforceOffset;

        public static float VirtualScaleForLength(float length) => M.Clamp(length * 0.25f, 0.01f, 1f);
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct VehicleState
    {
        public float SteeringPosition;
        public float EngineAngularVelocity;
        public float GearRatio;
        public int Gear;
        public int EngineRunning;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct VehicleInput
    {
        public float Steering;
        public float Throttle;
        public float Brake;
        public float Handbrake;
        public bool ShiftUp;
        public bool ShiftDown;
        public bool ToggleEngine;
    }

    [Flags]
    public enum VehicleEvents : byte
    {
        None = 0,
        ShiftedUp = 1,
        ShiftedDown = 2,
        EngineStarted = 4,
        EngineStopped = 8,
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct VehicleTelemetry
    {
        public float EngineTorque;
        public float ThrottlePosition;
        public float BrakePosition;
        public float WheelSpeed;
        public float RelativeForwardSpeed;
        public VehicleEvents Events;
        public byte Asleep;
        public byte Reactions;
        public VehicleStore Store;
    }

    public enum VehicleStore : byte
    {
        Skip = 0,
        Write = 1,
        WriteAndWake = 2,
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct WheelCast
    {
        public V3 Origin;
        public V3 Direction;
        public Q Rotation;
        public float Length;
        public float Radius;
        public float Width;
        public Filter Filter;
        public int Shape;
        public int IgnoreBody;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct WheelGroundHit
    {
        public V3 Point;
        public V3 Normal;
        public V3 BodyVelocity;
        public float Distance;
        public int Body;
        public uint Surface;
        public float GripLoss;
    }

    public interface IWheelGround
    {
        bool CastWheel(in WheelCast cast, out WheelGroundHit hit);
    }
}
