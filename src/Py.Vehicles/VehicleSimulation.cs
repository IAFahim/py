using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py.Vehicles
{
    internal struct WheelSpin
    {
        public float Radius;
        public float SpeedLongitudinal;
        public float MotorIncrement;
        public float BrakeIncrement;
        public float FrictionToAngular;
        public float PeakSpeed;
        public float TailSpeed;
        public float PeakForce;
        public float TailForce;
        public float RiseSlope;
        public float FallSlope;
        public float StopScale;
        public bool Grounded;
        public bool Braking;
        public bool CurveValid;
    }

    public static partial class VehicleSimulation
    {
        public const int MaxWheelsPerVehicle = 32;
        public const int LongitudinalSlices = 12;
        const float StaticFrictionAngularVelocity = 0.5f;
        const float StaticAnchorBias = 0.2f;
        const float AirDensityHalf = 0.6125f;
        const float MinimumSlipSpeed = 0.2f;

        [StructLayout(LayoutKind.Sequential)]
        internal struct WheelFrame
        {
            public V3 Origin;
            public V3 Direction;
            public V3 Forward;
            public V3 Right;
            public V3 Up;
            public V3 Tread;
            public V3 SuspensionStepImpulse;
            public V3 FrictionStepImpulse;
            public float SubstepLength;
            public float InverseInertia;
            public float AngularVelocityLimit;
            public float MassForward;
            public float MassRight;
            public float MotorIncrement;
            public float BrakeIncrement;
            public float FrictionToAngular;
            public float StopScale;
            public float InputForce;
            public float InverseCoupling;
            public float RiseGrip;
            public float FallGrip;
            public float InversePeakSlip;
            public int CurveValid;
            public float MaxLength;
            public float RestLoad;
            public float Steer;
            public int DisableStatic;
        }

        public static VehicleTelemetry Step<TGround>(
            ref VehicleBody body,
            int bodyIndex,
            ref VehicleState state,
            in VehicleSpec spec,
            in VehicleInput input,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            ReadOnlySpan<float> table,
            ref TGround ground,
            V3 gravity,
            float deltaTime)
            where TGround : struct, IWheelGround
        {
            VehicleTelemetry telemetry = default;
            int count = wheels.Length;
            if (count > MaxWheelsPerVehicle)
            {
                count = MaxWheelsPerVehicle;
            }

            if (wheelSpecs.Length < count)
            {
                count = wheelSpecs.Length;
            }

            if (contacts.Length < count)
            {
                count = contacts.Length;
            }

            if (spec.Disabled != 0)
            {
                for (int i = 0; i < count; i++)
                {
                    contacts[i] = default;
                    contacts[i].Body = -1;
                }

                return telemetry;
            }

            if (!(deltaTime > 0f))
            {
                return telemetry;
            }

            Span<WheelFrame> frames = stackalloc WheelFrame[count];
            Prepare(ref body, bodyIndex, ref state, in spec, in input, wheels.Slice(0, count), wheelSpecs.Slice(0, count), contacts.Slice(0, count), frames, table, ref ground, deltaTime, ref telemetry);
            Solve(ref body, in spec, wheels.Slice(0, count), wheelSpecs.Slice(0, count), contacts.Slice(0, count), frames, in gravity, deltaTime);

            for (int i = 0; i < count; i++)
            {
                ref WheelState wheel = ref wheels[i];
                wheel.RotationAngle = WrapAngle(wheel.RotationAngle + wheel.AngularVelocity * deltaTime);
            }

            return telemetry;
        }

        internal static bool Rest<TGround>(
            ref VehicleBody body,
            int bodyIndex,
            ref VehicleState state,
            in VehicleSpec spec,
            in VehicleInput input,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            ReadOnlySpan<float> table,
            ref TGround ground,
            float restSpeed,
            float deltaTime,
            out VehicleTelemetry telemetry)
            where TGround : struct, IWheelGround
        {
            telemetry = default;
            int count = wheels.Length;
            if (count == 0 || count > MaxWheelsPerVehicle || wheelSpecs.Length < count || contacts.Length < count || spec.Disabled != 0 || !(deltaTime > 0f))
            {
                return false;
            }

            Span<WheelState> saved = stackalloc WheelState[count];
            wheels.CopyTo(saved);
            Span<WheelFrame> frames = stackalloc WheelFrame[count];
            float limit = restSpeed * restSpeed;
            bool resting = true;
            for (int i = 0; i < count; i++)
            {
                CastWheel(ref body, bodyIndex, ref wheels[i], in wheelSpecs[i], ref contacts[i], ref frames[i], ref ground);
                if (contacts[i].Grounded == 0 || !(M.LengthSq(contacts[i].GroundVelocity) < limit))
                {
                    resting = false;
                    break;
                }
            }

            if (resting)
            {
                VehicleBody savedBody = body;
                VehicleState savedState = state;
                Control(ref body, ref state, in spec, in input, wheels, wheelSpecs.Slice(0, count), contacts.Slice(0, count), frames, table, deltaTime, ref telemetry);
                body = savedBody;
                for (int i = 0; i < count; i++)
                {
                    if (contacts[i].MotorTorque != 0f)
                    {
                        state = savedState;
                        telemetry = default;
                        resting = false;
                        break;
                    }
                }
            }

            if (!resting)
            {
                saved.CopyTo(wheels);
                return false;
            }

            for (int i = 0; i < count; i++)
            {
                wheels[i].AngularVelocity = 0f;
            }

            telemetry.Asleep = 1;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static float WrapAngle(float angle)
        {
            const float turn = M.TwoPi;
            const float twoTurns = 2f * M.TwoPi;
            if (angle >= 0f)
            {
                if (angle < turn)
                {
                    return angle;
                }

                if (angle < twoTurns)
                {
                    return angle - turn;
                }
            }
            else
            {
                if (angle > -turn)
                {
                    return angle;
                }

                if (angle < -turn && angle > -twoTurns)
                {
                    return angle + turn;
                }
            }

            return angle % turn;
        }

        internal static void Prepare<TGround>(
            ref VehicleBody body,
            int bodyIndex,
            ref VehicleState state,
            in VehicleSpec spec,
            in VehicleInput input,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            ReadOnlySpan<float> table,
            ref TGround ground,
            float deltaTime,
            ref VehicleTelemetry telemetry)
            where TGround : struct, IWheelGround
        {
            int count = frames.Length;
            for (int i = 0; i < count; i++)
            {
                CastWheel(ref body, bodyIndex, ref wheels[i], in wheelSpecs[i], ref contacts[i], ref frames[i], ref ground);
            }

            Control(ref body, ref state, in spec, in input, wheels, wheelSpecs, contacts, frames, table, deltaTime, ref telemetry);

            int grounded = 0;
            for (int i = 0; i < count; i++)
            {
                ref WheelFrame frame = ref frames[i];
                ref readonly WheelState wheel = ref wheels[i];
                if (BitConverter.SingleToInt32Bits(wheel.SteerAngle) != BitConverter.SingleToInt32Bits(frame.Steer))
                {
                    ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                    Orient(Steered(in body, in wheelSpec, wheel.SteerAngle), ref frame);
                    frame.Tread = frame.Origin + frame.Direction * (wheel.SuspensionLength + wheelSpec.Radius);
                }

                grounded += contacts[i].Grounded;
            }

            if (grounded > 0)
            {
                V3 com = body.WorldCenterOfMass;
                Q inertiaFrame = body.InertiaFrame;
                float share = 1f / grounded;
                for (int i = 0; i < count; i++)
                {
                    if (contacts[i].Grounded != 0)
                    {
                        ref WheelFrame frame = ref frames[i];
                        frame.MassForward = body.EffectiveMass(inertiaFrame, frame.Forward, frame.Tread, com) * share;
                        frame.MassRight = body.EffectiveMass(inertiaFrame, frame.Right, frame.Tread, com) * share;
                    }
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static Q Steered(in VehicleBody body, in WheelSpec spec, float steer) =>
            VehicleMath.TurnY(body.Rotation * spec.SuspensionRotation, steer);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Orient(Q steered, ref WheelFrame frame)
        {
            VehicleMath.Basis(steered, out frame.Right, out frame.Up, out frame.Forward);
            frame.Direction = -frame.Up;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void UpdateFrame(in VehicleBody body, in WheelState wheel, in WheelSpec spec, ref WheelFrame frame)
        {
            frame.Origin = body.Position + body.Rotation.Rotate(spec.SuspensionPosition);
            Orient(Steered(in body, in spec, wheel.SteerAngle), ref frame);
            frame.Tread = frame.Origin + frame.Direction * (wheel.SuspensionLength + spec.Radius);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void MakeCast(in VehicleBody body, int bodyIndex, in WheelState wheel, in WheelSpec spec, ref WheelFrame frame, out WheelCast cast)
        {
            Q steered = Steered(in body, in spec, wheel.SteerAngle);
            frame.Origin = body.Position + body.Rotation.Rotate(spec.SuspensionPosition);
            frame.Steer = wheel.SteerAngle;
            Orient(steered, ref frame);
            float radius = spec.Radius < 1e-6f ? 1e-6f : spec.Radius;
            float castLength = spec.SuspensionMaxLength;
            float minimumCast = radius * 0.05f;
            if (castLength < minimumCast)
            {
                castLength = minimumCast;
            }

            cast.Origin = frame.Origin;
            cast.Direction = frame.Direction;
            cast.Rotation = steered;
            cast.Length = castLength;
            cast.Radius = radius;
            cast.Width = spec.Width;
            cast.Filter = spec.Filter;
            cast.Shape = spec.Shape;
            cast.IgnoreBody = bodyIndex;
        }

        internal static void CastWheel<TGround>(
            ref VehicleBody body,
            int bodyIndex,
            ref WheelState wheel,
            in WheelSpec spec,
            ref WheelContact contact,
            ref WheelFrame frame,
            ref TGround ground)
            where TGround : struct, IWheelGround
        {
            contact = default;
            contact.Body = -1;
            frame = default;
            MakeCast(in body, bodyIndex, in wheel, in spec, ref frame, out WheelCast cast);
            float radius = cast.Radius;
            float inertia = spec.Mass * radius * radius;
            frame.InverseInertia = inertia < 1e-6f ? 1e6f : 1f / inertia;

            if (ground.CastWheel(in cast, out WheelGroundHit hit) && M.Dot(hit.Normal, frame.Up) > 0f)
            {
                contact.Grounded = 1;
                contact.Point = hit.Point;
                contact.Normal = hit.Normal;
                contact.Body = hit.Body;
                contact.GroundVelocity = hit.BodyVelocity;
                contact.Surface = hit.Surface;
                contact.Grip = hit.GripLoss <= 0f ? 1f : hit.GripLoss >= 1f ? 0f : 1f - hit.GripLoss;
                wheel.SuspensionLength = M.Clamp(hit.Distance, 0f, spec.SuspensionMaxLength > 0f ? spec.SuspensionMaxLength : 0f);
            }
            else
            {
                wheel.SuspensionLength = spec.SuspensionMaxLength > 0f ? spec.SuspensionMaxLength : 0f;
            }

            if (contact.Grounded != wheel.Grounded)
            {
                contact.Events = contact.Grounded != 0 ? WheelEvents.Landed : WheelEvents.Lifted;
                wheel.Grounded = contact.Grounded;
            }

            frame.Tread = frame.Origin + frame.Direction * (wheel.SuspensionLength + spec.Radius);
            frame.SubstepLength = wheel.SuspensionLength;
        }

        internal static void Control(
            ref VehicleBody body,
            ref VehicleState state,
            in VehicleSpec spec,
            in VehicleInput input,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            ReadOnlySpan<float> table,
            float deltaTime,
            ref VehicleTelemetry telemetry)
        {
            V3 localVelocity = body.Rotation.InverseRotate(body.LinearVelocity);
            float forwardSpeed = localVelocity.z;

            float sensitivityBlend = spec.SteerSensitivityReferenceSpeed > 0f
                ? M.Saturate(MathF.Abs(forwardSpeed) / spec.SteerSensitivityReferenceSpeed)
                : 0f;
            float targetSteering = M.Lerp(
                spec.SteerSensitivityLowSpeed * input.Steering,
                spec.SteerSensitivityHighSpeed * input.Steering,
                sensitivityBlend);
            state.SteeringPosition = spec.SteerSpeed > 0f
                ? VehicleMath.StepTowards(state.SteeringPosition, targetSteering, spec.SteerSpeed * deltaTime)
                : targetSteering;

            int drivenCount = 0;
            float motorShareSum = 0f;
            bool minimum = spec.EngineSpeedSource == EngineSpeedSource.Minimum;
            bool maximum = spec.EngineSpeedSource == EngineSpeedSource.Maximum;
            float referenceAngularVelocity = 0f;
            float referenceMagnitude = minimum ? float.PositiveInfinity : -1f;
            float referenceRadius = 0f;
            V3 referenceGroundVelocity = default;

            for (int i = 0; i < wheels.Length; i++)
            {
                ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                if (!(wheelSpec.MotorShare > 0f))
                {
                    continue;
                }

                drivenCount++;
                motorShareSum += wheelSpec.MotorShare;
                float angularVelocity = wheels[i].AngularVelocity;
                float magnitude = MathF.Abs(angularVelocity);
                if (maximum ? magnitude > referenceMagnitude : minimum ? magnitude < referenceMagnitude : false)
                {
                    referenceMagnitude = magnitude;
                    referenceAngularVelocity = angularVelocity;
                    referenceRadius = wheelSpec.Radius;
                    referenceGroundVelocity = contacts[i].GroundVelocity;
                }
                else if (!minimum && !maximum)
                {
                    referenceAngularVelocity += angularVelocity;
                    referenceRadius += wheelSpec.Radius;
                    referenceGroundVelocity += contacts[i].GroundVelocity;
                }
            }

            if (!minimum && !maximum && drivenCount > 0)
            {
                float inverse = 1f / drivenCount;
                referenceAngularVelocity *= inverse;
                referenceRadius *= inverse;
                referenceGroundVelocity *= inverse;
            }

            telemetry.WheelSpeed = referenceAngularVelocity * referenceRadius;
            V3 bodyForward = body.Rotation.Rotate(V3.Forward);
            telemetry.RelativeForwardSpeed = forwardSpeed - M.Dot(referenceGroundVelocity, bodyForward);

            float swapThreshold = 0.3f * spec.VirtualScale;
            if (spec.SwapThrottleAndBrakeInReverse
                && (telemetry.RelativeForwardSpeed < -swapThreshold || state.GearRatio < 0f)
                && telemetry.WheelSpeed < swapThreshold)
            {
                telemetry.ThrottlePosition = input.Brake;
                telemetry.BrakePosition = input.Throttle;
            }
            else
            {
                telemetry.ThrottlePosition = input.Throttle;
                telemetry.BrakePosition = input.Brake;
            }

            if (input.ToggleEngine)
            {
                SetEngine(ref state, state.EngineRunning == 0, ref telemetry);
            }
            else if (state.EngineRunning == 0 && spec.EngineStartsOnThrottle && telemetry.ThrottlePosition > 0f)
            {
                SetEngine(ref state, true, ref telemetry);
            }

            bool connected = state.GearRatio != 0f && drivenCount > 0;
            if (state.EngineRunning == 0)
            {
                state.EngineAngularVelocity = 0f;
            }
            else if (connected)
            {
                state.EngineAngularVelocity = referenceAngularVelocity * state.GearRatio;
            }

            float engineFraction = spec.EngineMaxAngularVelocity > 0f
                ? M.Saturate(state.EngineAngularVelocity / spec.EngineMaxAngularVelocity)
                : 0f;
            float throttle = state.EngineRunning != 0 && telemetry.ThrottlePosition > 0f ? telemetry.ThrottlePosition : 0f;
            telemetry.EngineTorque = SampleCurve(table, spec.TorqueCurveStart, spec.TorqueCurveCount, engineFraction) * spec.EngineMaxTorque * throttle;

            if (!connected && spec.EngineInertia > 0f)
            {
                state.EngineAngularVelocity += telemetry.EngineTorque / spec.EngineInertia * deltaTime;
            }

            state.EngineAngularVelocity = M.Clamp(state.EngineAngularVelocity, 0f, spec.EngineMaxAngularVelocity);

            if (spec.AutomaticTransmission)
            {
                AutoShift(ref state, in spec, in input, telemetry.RelativeForwardSpeed, referenceRadius, table, ref telemetry);
            }
            else if (input.ShiftUp)
            {
                ShiftInto(ref state, in spec, state.Gear + 1, table, ref telemetry);
            }
            else if (input.ShiftDown)
            {
                ShiftInto(ref state, in spec, state.Gear - 1, table, ref telemetry);
            }

            connected = state.GearRatio != 0f && drivenCount > 0;
            float transmissionTorque = state.GearRatio * telemetry.EngineTorque;
            int disableStatic = MathF.Abs(transmissionTorque) > 0.01f ? 1 : 0;
            float speedLimit = spec.SpeedLimit;

            for (int i = 0; i < wheels.Length; i++)
            {
                ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                ref WheelState wheel = ref wheels[i];
                ref WheelContact contact = ref contacts[i];
                ref WheelFrame frame = ref frames[i];

                if (wheelSpec.MaxSteerAngle != 0f)
                {
                    float steer = state.SteeringPosition * wheelSpec.MaxSteerAngle;
                    if (wheelSpec.Ackermann != 0f)
                    {
                        float side = wheelSpec.SuspensionPosition.x < 0f ? -1f : 1f;
                        if (side == M.Sign(steer))
                        {
                            float fraction = MathF.Abs(steer) / MathF.Abs(wheelSpec.MaxSteerAngle);
                            steer *= M.Lerp(1f, 1f + wheelSpec.Ackermann, fraction);
                        }
                    }

                    wheel.SteerAngle = steer;
                }
                else
                {
                    wheel.SteerAngle = 0f;
                }

                frame.DisableStatic = disableStatic;
                contact.MotorTorque = connected && wheelSpec.MotorShare != 0f && motorShareSum > 0f
                    ? wheelSpec.MotorShare / motorShareSum * transmissionTorque
                    : 0f;

                float brake = telemetry.BrakePosition * spec.MaxBrakeTorque * wheelSpec.BrakeShare;
                float handbrake = input.Handbrake * spec.MaxBrakeTorque * wheelSpec.HandbrakeShare;
                float brakeTorque = brake > handbrake ? brake : handbrake;
                if (MathF.Abs(contact.MotorTorque) <= 1e-6f && wheelSpec.SpinResistanceTorque > brakeTorque)
                {
                    brakeTorque = wheelSpec.SpinResistanceTorque;
                }

                contact.BrakeTorque = brakeTorque > 0f ? brakeTorque : 0f;
                if (contact.BrakeTorque != 0f)
                {
                    contact.MotorTorque = 0f;
                }

                float wheelLimit = speedLimit > 0f && wheelSpec.Radius > 0f ? speedLimit / wheelSpec.Radius : float.PositiveInfinity;
                float powertrainLimit = connected && wheelSpec.MotorShare != 0f
                    ? spec.EngineMaxAngularVelocity / MathF.Abs(state.GearRatio)
                    : float.PositiveInfinity;
                frame.AngularVelocityLimit = wheelLimit < powertrainLimit ? wheelLimit : powertrainLimit;
            }

            if (spec.DragCoefficient > 0f || spec.DownforceCoefficient > 0f)
            {
                V3 area = new V3(
                    spec.Dimensions.y * spec.Dimensions.z,
                    spec.Dimensions.x * spec.Dimensions.z,
                    spec.Dimensions.x * spec.Dimensions.y);
                V3 com = body.WorldCenterOfMass;
                if (spec.DragCoefficient > 0f)
                {
                    float c = -AirDensityHalf * spec.DragCoefficient;
                    V3 localDrag = new V3(
                        c * area.x * localVelocity.x * MathF.Abs(localVelocity.x),
                        c * area.y * localVelocity.y * MathF.Abs(localVelocity.y),
                        c * area.z * localVelocity.z * MathF.Abs(localVelocity.z)) * deltaTime;
                    V3 point = body.Position + body.Rotation.Rotate(body.CenterOfMass + spec.DragOffset);
                    body.ApplyImpulse(body.Rotation.Rotate(localDrag), point, com);
                }

                if (spec.DownforceCoefficient > 0f)
                {
                    V3 impulse = body.Rotation.Rotate(V3.Up) * (-AirDensityHalf * spec.DownforceCoefficient * area.y * localVelocity.z * localVelocity.z * deltaTime);
                    V3 point = body.Position + body.Rotation.Rotate(body.CenterOfMass + spec.DownforceOffset);
                    body.ApplyImpulse(impulse, point, com);
                }
            }
        }

        static void SetEngine(ref VehicleState state, bool running, ref VehicleTelemetry telemetry)
        {
            if (running && state.EngineRunning == 0)
            {
                state.EngineRunning = 1;
                telemetry.Events |= VehicleEvents.EngineStarted;
            }
            else if (!running && state.EngineRunning != 0)
            {
                state.EngineRunning = 0;
                state.EngineAngularVelocity = 0f;
                telemetry.Events |= VehicleEvents.EngineStopped;
            }
        }

        public static float SampleCurve(ReadOnlySpan<float> table, int start, int count, float x)
        {
            if (count <= 0)
            {
                return 1f;
            }

            if (count == 1)
            {
                return table[start];
            }

            float position = M.Saturate(x) * (count - 1);
            int index = (int)position;
            if (index >= count - 1)
            {
                return table[start + count - 1];
            }

            float t = position - index;
            return M.Lerp(table[start + index], table[start + index + 1], t);
        }

        public static bool ShiftInto(ref VehicleState state, in VehicleSpec spec, int gear, ReadOnlySpan<float> table, ref VehicleTelemetry telemetry)
        {
            int current = state.Gear;
            if (gear == current)
            {
                return false;
            }

            float ratio;
            if (gear == 0)
            {
                ratio = 0f;
            }
            else if (gear > 0)
            {
                if (gear > spec.ForwardGearCount)
                {
                    return false;
                }

                ratio = table[spec.ForwardGearStart + gear - 1] * spec.FinalDriveRatio;
            }
            else
            {
                if (-gear > spec.ReverseGearCount)
                {
                    return false;
                }

                ratio = table[spec.ReverseGearStart - gear - 1] * spec.FinalDriveRatio;
            }

            state.GearRatio = ratio;
            state.Gear = gear;
            telemetry.Events |= gear > current ? VehicleEvents.ShiftedUp : VehicleEvents.ShiftedDown;
            return true;
        }

        internal static void AutoShift(ref VehicleState state, in VehicleSpec spec, in VehicleInput input, float speed, float wheelRadius, ReadOnlySpan<float> table, ref VehicleTelemetry telemetry)
        {
            if (state.Gear == 0)
            {
                float threshold = 0.4f * spec.VirtualScale;
                if (speed > -threshold && input.Throttle > 0f)
                {
                    ShiftInto(ref state, in spec, 1, table, ref telemetry);
                }
                else if (speed < threshold && input.Brake > 0f)
                {
                    ShiftInto(ref state, in spec, -1, table, ref telemetry);
                }

                return;
            }

            if (state.GearRatio == 0f)
            {
                return;
            }

            float inverseRatio = 1f / state.GearRatio;
            float upSpeed = spec.ShiftUpAngularVelocity * inverseRatio * wheelRadius;
            float downSpeed = spec.ShiftDownAngularVelocity * inverseRatio * wheelRadius;

            if (state.Gear > 0)
            {
                if (speed >= upSpeed)
                {
                    ShiftInto(ref state, in spec, state.Gear + 1, table, ref telemetry);
                }
                else if (speed < downSpeed)
                {
                    if (state.Gear == 1)
                    {
                        if (input.Throttle == 0f && speed < spec.VirtualScale && state.EngineAngularVelocity <= spec.EngineIdleAngularVelocity)
                        {
                            ShiftInto(ref state, in spec, 0, table, ref telemetry);
                        }
                    }
                    else
                    {
                        ShiftInto(ref state, in spec, state.Gear - 1, table, ref telemetry);
                    }
                }
            }
            else
            {
                if (speed <= upSpeed)
                {
                    ShiftInto(ref state, in spec, state.Gear - 1, table, ref telemetry);
                }
                else if (speed > downSpeed)
                {
                    if (state.Gear == -1)
                    {
                        if (input.Brake == 0f && speed > -spec.VirtualScale)
                        {
                            ShiftInto(ref state, in spec, 0, table, ref telemetry);
                        }
                    }
                    else
                    {
                        ShiftInto(ref state, in spec, state.Gear + 1, table, ref telemetry);
                    }
                }
            }
        }

        internal static void SolveConstants(
            in VehicleBody body,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            in V3 gravity,
            float sliceTime,
            in V3 com,
            in Q inertiaFrame)
        {
            for (int i = 0; i < frames.Length; i++)
            {
                ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                ref WheelContact contact = ref contacts[i];
                ref WheelFrame frame = ref frames[i];
                float radius = wheelSpec.Radius;
                float inertiaTimesSlice = frame.InverseInertia * sliceTime;
                frame.MotorIncrement = contact.MotorTorque * inertiaTimesSlice;
                frame.BrakeIncrement = contact.BrakeTorque * inertiaTimesSlice;
                frame.FrictionToAngular = radius * inertiaTimesSlice;
                frame.StopScale = frame.FrictionToAngular > 0f ? 1f / (radius * frame.FrictionToAngular) : float.PositiveInfinity;
                frame.InputForce = contact.BrakeTorque > 0f ? contact.BrakeTorque / radius : MathF.Abs(contact.MotorTorque) / radius;
                float coupling = (frame.MassForward > 0f ? 1f / frame.MassForward : 0f) + radius * radius * frame.InverseInertia;
                frame.InverseCoupling = coupling > 0f ? 1f / coupling : 0f;
                FrictionCurve curve = wheelSpec.Friction;
                bool curveValid = curve.PeakSlip > 0f && curve.TailSlip > curve.PeakSlip;
                frame.CurveValid = curveValid ? 1 : 0;
                frame.RiseGrip = curveValid ? curve.PeakGrip / curve.PeakSlip : 0f;
                frame.FallGrip = curveValid ? (curve.TailGrip - curve.PeakGrip) / (curve.TailSlip - curve.PeakSlip) : 0f;
                frame.InversePeakSlip = 1f / curve.PeakSlip;
                frame.MaxLength = wheelSpec.SuspensionMaxLength > 0f ? wheelSpec.SuspensionMaxLength : 0f;
                frame.RestLoad = 0f;
                if (contact.Grounded != 0 && !(wheelSpec.SuspensionMaxLength > 0f))
                {
                    float restLoad = body.EffectiveMass(inertiaFrame, frame.Direction, frame.Tread, com) * M.Dot(gravity, frame.Direction);
                    frame.RestLoad = restLoad < 0f ? 0f : restLoad;
                }
            }

        }

        internal static void SolveScalar(
            ref VehicleBody body,
            in VehicleSpec spec,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            in V3 gravity,
            float deltaTime)
        {
            int substeps = spec.Substeps < 1 ? 1 : spec.Substeps;
            float h = deltaTime / substeps;
            float inverseH = 1f / h;
            V3 gravityVelocity = gravity * h;
            float sliceTime = h / LongitudinalSlices;
            float staticThreshold = spec.VirtualScale * 0.2f;
            float virtualScale = spec.VirtualScale;
            V3 com = body.WorldCenterOfMass;
            Q inertiaFrame = body.InertiaFrame;
            SolveConstants(in body, wheelSpecs, contacts, frames, in gravity, sliceTime, in com, in inertiaFrame);

            for (int substep = 0; substep < substeps; substep++)
            {

                for (int i = 0; i < wheels.Length; i++)
                {
                    ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                    ref WheelState wheel = ref wheels[i];
                    ref WheelContact contact = ref contacts[i];
                    ref WheelFrame frame = ref frames[i];
                    bool grounded = contact.Grounded != 0;
                    FrictionCurve curve = wheelSpec.Friction;
                    float radius = wheelSpec.Radius;

                    V3 treadVelocity = body.PointVelocity(frame.Tread, com) - contact.GroundVelocity;
                    V3 planar = M.ProjectOnPlane(treadVelocity, contact.Normal);
                    contact.SpeedLongitudinal = M.Dot(planar, frame.Forward);
                    contact.SpeedLateral = M.Dot(planar, frame.Right);
                    float absSpeedX = MathF.Abs(contact.SpeedLongitudinal);
                    float absSpeedY = MathF.Abs(contact.SpeedLateral);

                    float load = 0f;
                    if (grounded)
                    {
                        V3 suspensionVelocity = body.PointVelocity(frame.Origin, com) + gravityVelocity - contact.GroundVelocity;
                        float previous = frame.SubstepLength;
                        float length = previous + M.Dot(suspensionVelocity, contact.Normal) * h;
                        float maxLength = frame.MaxLength;
                        length = M.Clamp(length, 0f, maxLength);
                        frame.SubstepLength = length;
                        float force = (maxLength - length) * wheelSpec.SpringStiffness - (length - previous) * inverseH * wheelSpec.SpringDamping;
                        if (force < 0f)
                        {
                            force = 0f;
                        }

                        frame.SuspensionStepImpulse = contact.Normal * (force * h);
                        contact.SuspensionImpulse += frame.SuspensionStepImpulse;
                        load = force;

                        if (!(wheelSpec.SuspensionMaxLength > 0f))
                        {
                            load = frame.RestLoad;
                        }
                    }
                    else
                    {
                        frame.SuspensionStepImpulse = default;
                        contact.SuspensionImpulse = default;
                    }

                    float gripLoad = load * contact.Grip;
                    bool curveValid = frame.CurveValid != 0;
                    float maxFrictionX = MaximumGrip(in curve, frame.RiseGrip, frame.FallGrip, curveValid, MathF.Abs(wheel.SlipLongitudinal)) * gripLoad;
                    float maxFrictionY = MaximumGrip(in curve, frame.RiseGrip, frame.FallGrip, curveValid, MathF.Abs(wheel.SlipLateral)) * gripLoad;

                    float clampedForward = absSpeedX < virtualScale ? virtualScale : absSpeedX;
                    wheel.SlipLateral = grounded ? M.Atan2(contact.SpeedLateral, clampedForward) * (1f / M.HalfPi) : 0f;
                    float frictionY = (wheel.SlipLateral >= 0f ? -1f : 1f) * Grip(in curve, frame.RiseGrip, frame.FallGrip, curveValid, MathF.Abs(wheel.SlipLateral)) * gripLoad;

                    float motorIncrement = frame.MotorIncrement;
                    float frictionToAngular = frame.FrictionToAngular;
                    float slipSpeed = absSpeedX < MinimumSlipSpeed ? MinimumSlipSpeed : absSpeedX;
                    if (contact.SpeedLongitudinal < 0f)
                    {
                        slipSpeed = -slipSpeed;
                    }

                    float inverseSlipSpeed = 1f / slipSpeed;
                    float slipScale = gripLoad * MathF.Abs(inverseSlipSpeed);
                    float peakSpeed = curve.PeakSlip * MathF.Abs(slipSpeed);
                    float tailSpeed = curve.TailSlip * MathF.Abs(slipSpeed);
                    float peakForce = curveValid ? curve.PeakGrip * gripLoad : 0f;
                    float tailForce = curveValid ? curve.TailGrip * gripLoad : 0f;
                    float riseSlope = frame.RiseGrip * slipScale;
                    float fallSlope = frame.FallGrip * slipScale;
                    float driveDelta = (wheel.AngularVelocity + motorIncrement * LongitudinalSlices) * radius - contact.SpeedLongitudinal;
                    float angularVelocity = wheel.AngularVelocity;
                    bool braking = contact.BrakeTorque > 0f;

                    WheelSpin spin;
                    spin.Radius = radius;
                    spin.SpeedLongitudinal = contact.SpeedLongitudinal;
                    spin.MotorIncrement = motorIncrement;
                    spin.BrakeIncrement = frame.BrakeIncrement;
                    spin.FrictionToAngular = frictionToAngular;
                    spin.PeakSpeed = peakSpeed;
                    spin.TailSpeed = tailSpeed;
                    spin.PeakForce = peakForce;
                    spin.TailForce = tailForce;
                    spin.RiseSlope = riseSlope;
                    spin.FallSlope = fallSlope;
                    spin.StopScale = frame.StopScale;
                    spin.Grounded = grounded;
                    spin.Braking = braking;
                    spin.CurveValid = curveValid;
                    float frictionX = Spin(in spin, ref angularVelocity, true);

                    wheel.SlipLongitudinal = grounded ? (angularVelocity * radius - contact.SpeedLongitudinal) * inverseSlipSpeed : 0f;

                    float inputForce = frame.InputForce;
                    float stopX;
                    if (braking)
                    {
                        stopX = MathF.Abs(angularVelocity * radius - contact.SpeedLongitudinal) * frame.MassForward * inverseH;
                    }
                    else
                    {
                        stopX = frame.InverseCoupling > 0f ? MathF.Abs(driveDelta) * inverseH * frame.InverseCoupling : float.PositiveInfinity;
                    }
                    if (stopX < inputForce)
                    {
                        inputForce = stopX;
                    }

                    frictionX = M.Clamp(frictionX, -inputForce, inputForce);
                    float stopY = absSpeedY * frame.MassRight * inverseH;
                    frictionY = M.Clamp(frictionY, -stopY, stopY);

                    wheel.SlipLongitudinal = M.Clamp(wheel.SlipLongitudinal, -1f, 1f);
                    wheel.SlipLateral = M.Clamp(wheel.SlipLateral, -1f, 1f);

                    float limit = frame.AngularVelocityLimit;
                    if (limit < float.PositiveInfinity && limit > 0f)
                    {
                        angularVelocity = M.Clamp(angularVelocity, -limit, limit);
                        if (grounded)
                        {
                            float overspeed = absSpeedX - limit * radius;
                            if (overspeed > 0f)
                            {
                                frictionX += load * overspeed * (contact.SpeedLongitudinal >= 0f ? -1f : 1f);
                            }
                        }
                    }

                    wheel.AngularVelocity = angularVelocity;

                    if (frame.DisableStatic == 0
                        && grounded
                        && absSpeedX < staticThreshold
                        && absSpeedY < staticThreshold
                        && contact.MotorTorque == 0f
                        && MathF.Abs(angularVelocity) < StaticFrictionAngularVelocity)
                    {
                        if (wheel.StaticAnchorSet == 0)
                        {
                            wheel.StaticAnchorSet = 1;
                            wheel.StaticAnchor = frame.Tread;
                        }
                        else
                        {
                            wheel.StaticAnchor += M.ProjectOnPlane(contact.GroundVelocity * h, frame.Up);
                        }

                        V3 drift = M.ProjectOnPlane(wheel.StaticAnchor - frame.Tread, frame.Up) * (StaticAnchorBias * inverseH);
                        V3 correction = drift - M.ProjectOnPlane(treadVelocity, frame.Up);
                        frictionX = M.Dot(correction, frame.Forward) * frame.MassForward * inverseH;
                        frictionY = M.Dot(correction, frame.Right) * frame.MassRight * inverseH;
                    }
                    else
                    {
                        wheel.StaticAnchorSet = 0;
                    }

                    frictionX = M.Clamp(frictionX, -maxFrictionX, maxFrictionX);
                    frictionY = M.Clamp(frictionY, -maxFrictionY, maxFrictionY);

                    float circle = M.Saturate(MathF.Abs(wheel.SlipLongitudinal) * frame.InversePeakSlip) * wheelSpec.FrictionCircleStrength;
                    frictionY *= 1f - circle * circle * circle;

                    frame.FrictionStepImpulse = (frame.Forward * frictionX + frame.Right * frictionY) * h;
                    contact.FrictionImpulse += frame.FrictionStepImpulse;
                }

                V3 linear = default;
                V3 angular = default;
                for (int i = 0; i < wheels.Length; i++)
                {
                    ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                    ref WheelFrame frame = ref frames[i];
                    ref WheelContact contact = ref contacts[i];
                    int pair = wheelSpec.AxlePair;
                    if ((uint)pair < (uint)wheels.Length
                        && wheelSpec.AntiRollStiffness > 0f
                        && wheelSpec.SuspensionMaxLength > 0f
                        && contact.Grounded != 0
                        && contacts[pair].Grounded != 0)
                    {
                        float difference = frames[pair].SubstepLength - frame.SubstepLength;
                        V3 antiRoll = contact.Normal * (difference * wheelSpec.AntiRollStiffness * 0.5f * h);
                        frame.SuspensionStepImpulse += antiRoll;
                        contact.SuspensionImpulse += antiRoll;
                    }

                    linear += frame.SuspensionStepImpulse;
                    angular += M.Cross(frame.Origin - com, frame.SuspensionStepImpulse);
                    linear += frame.FrictionStepImpulse;
                    angular += M.Cross(frame.Tread - com, frame.FrictionStepImpulse);
                }

                body.ApplyLinearImpulse(linear);
                body.ApplyAngularImpulse(inertiaFrame, angular);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Grip(in FrictionCurve curve, float rise, float fall, bool valid, float slip) =>
            !valid || slip <= 0f ? 0f
            : slip <= curve.PeakSlip ? slip * rise
            : slip >= curve.TailSlip ? curve.TailGrip
            : curve.PeakGrip + (slip - curve.PeakSlip) * fall;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float MaximumGrip(in FrictionCurve curve, float rise, float fall, bool valid, float slip) =>
            slip < curve.PeakSlip ? curve.PeakGrip : Grip(in curve, rise, fall, valid, slip);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static float Spin(in WheelSpin spin, ref float angularVelocity, bool closedForm)
        {
            float frictionX = 0f;
            const float inverseSlices = 1f / LongitudinalSlices;
            int slicesLeft = LongitudinalSlices;
            if (closedForm && spin.Grounded && spin.CurveValid)
            {
                float rate = spin.RiseSlope * spin.FrictionToAngular * spin.Radius;
                float side = angularVelocity > 0f ? 1f : angularVelocity < 0f ? -1f : 0f;
                if (rate > 0f && rate <= 1f && (!spin.Braking || side != 0f))
                {
                    float keep = 1f - rate;
                    float push = spin.Braking ? 0f : spin.MotorIncrement * spin.Radius;
                    float pull = spin.Braking ? side * spin.BrakeIncrement * spin.Radius : 0f;
                    float first = angularVelocity * spin.Radius + push - spin.SpeedLongitudinal;
                    float settle = (push - pull) / rate;
                    bool inside = MathF.Abs(first) <= spin.PeakSpeed && MathF.Abs(settle) <= spin.PeakSpeed;
                    if (inside && spin.Braking)
                    {
                        float margin = spin.BrakeIncrement * spin.Radius;
                        float a = (spin.SpeedLongitudinal + keep * first) * side;
                        float b = (spin.SpeedLongitudinal + keep * settle) * side;
                        inside = a > margin && b > margin;
                    }

                    if (inside)
                    {
                        float keep2 = keep * keep;
                        float keep4 = keep2 * keep2;
                        float keep8 = keep4 * keep4;
                        float keepLast = keep8 * keep2 * keep;
                        float keepAll = keepLast * keep;
                        float sum = settle * LongitudinalSlices + (first - settle) * ((1f - keepAll) / rate);
                        frictionX = spin.RiseSlope * sum * inverseSlices;
                        float last = settle + (first - settle) * keepLast;
                        angularVelocity = (spin.SpeedLongitudinal + keep * last - pull) / spin.Radius;
                        slicesLeft = 0;
                    }
                }
            }

            if (slicesLeft > 0 && closedForm && spin.Grounded && spin.CurveValid
                && (SpinStiff(in spin, ref angularVelocity, ref frictionX) || SpinTail(in spin, ref angularVelocity, ref frictionX)))
            {
                return frictionX;
            }

            for (int slice = 0; slice < slicesLeft; slice++)
            {
                float sliceStart = angularVelocity;
                float sliceForce = 0f;
                if (!spin.Braking)
                {
                    angularVelocity += spin.MotorIncrement;
                }

                if (spin.Grounded)
                {
                    float speedDelta = angularVelocity * spin.Radius - spin.SpeedLongitudinal;
                    float absDelta = MathF.Abs(speedDelta);
                    sliceForce = absDelta <= spin.PeakSpeed
                        ? absDelta * spin.RiseSlope
                        : absDelta >= spin.TailSpeed ? spin.TailForce : spin.PeakForce + (absDelta - spin.PeakSpeed) * spin.FallSlope;
                    float sliceStop = absDelta * spin.StopScale;
                    if (sliceForce > sliceStop)
                    {
                        sliceForce = sliceStop;
                    }

                    sliceForce *= M.Sign(speedDelta);
                    angularVelocity -= sliceForce * spin.FrictionToAngular;
                    frictionX += sliceForce * inverseSlices;
                }

                if (spin.Braking)
                {
                    if (angularVelocity > 0f)
                    {
                        angularVelocity = angularVelocity > spin.BrakeIncrement ? angularVelocity - spin.BrakeIncrement : 0f;
                    }
                    else if (angularVelocity < 0f)
                    {
                        angularVelocity = angularVelocity < -spin.BrakeIncrement ? angularVelocity + spin.BrakeIncrement : 0f;
                    }
                }

                if (angularVelocity == sliceStart)
                {
                    frictionX += sliceForce * inverseSlices * (slicesLeft - 1 - slice);
                    break;
                }
            }
            return frictionX;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool SpinStiff(in WheelSpin spin, ref float angularVelocity, ref float frictionX)
        {
            if (!(spin.RiseSlope * spin.FrictionToAngular * spin.Radius > 1f))
            {
                return false;
            }

            const float inverseSlices = 1f / LongitudinalSlices;
            float start = spin.Braking ? angularVelocity : angularVelocity + spin.MotorIncrement;
            float first = start * spin.Radius - spin.SpeedLongitudinal;
            if (!(MathF.Abs(first) <= spin.PeakSpeed))
            {
                return false;
            }

            float firstForce = first * spin.StopScale;
            float settled = start - firstForce * spin.FrictionToAngular;
            float step;
            if (spin.Braking)
            {
                float side = settled > 0f ? 1f : settled < 0f ? -1f : 0f;
                if (!(side * settled > spin.BrakeIncrement))
                {
                    return false;
                }

                step = -side * spin.BrakeIncrement * spin.Radius;
                settled -= side * spin.BrakeIncrement;
            }
            else
            {
                step = spin.MotorIncrement * spin.Radius;
            }

            if (!(MathF.Abs(step) <= spin.PeakSpeed))
            {
                return false;
            }

            frictionX = (firstForce + step * spin.StopScale * (LongitudinalSlices - 1)) * inverseSlices;
            angularVelocity = settled;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool SpinTail(in WheelSpin spin, ref float angularVelocity, ref float frictionX)
        {
            const float last = LongitudinalSlices - 1;
            float start = spin.Braking ? angularVelocity : angularVelocity + spin.MotorIncrement;
            float first = start * spin.Radius - spin.SpeedLongitudinal;
            float sign = first > 0f ? 1f : first < 0f ? -1f : 0f;
            float force = sign * spin.TailForce;
            float slip = force * spin.FrictionToAngular;
            float perSlice;
            if (spin.Braking)
            {
                float after = start - slip;
                float side = after > 0f ? 1f : after < 0f ? -1f : 0f;
                perSlice = slip + side * spin.BrakeIncrement;
                float afterLast = after - last * perSlice;
                if (!(side * after > spin.BrakeIncrement && side * afterLast > spin.BrakeIncrement))
                {
                    return false;
                }
            }
            else
            {
                perSlice = slip - spin.MotorIncrement;
            }

            float lastDelta = first - last * perSlice * spin.Radius;
            if (!(sign * first >= spin.TailSpeed && sign * lastDelta >= spin.TailSpeed
                && sign * first * spin.StopScale >= spin.TailForce && sign * lastDelta * spin.StopScale >= spin.TailForce))
            {
                return false;
            }

            angularVelocity -= LongitudinalSlices * perSlice;
            frictionX = force;
            return true;
        }

        public static void WheelPose(in VehicleBody body, in WheelSpec spec, in WheelState wheel, out V3 position, out Q rotation)
        {
            Q steered = body.Rotation * spec.SuspensionRotation * VehicleMath.AroundY(wheel.SteerAngle);
            position = body.Position + body.Rotation.Rotate(spec.SuspensionPosition) + steered.Rotate(V3.Down) * wheel.SuspensionLength;
            rotation = steered * M.AxisAngle(V3.Right, wheel.RotationAngle);
        }
    }
}
