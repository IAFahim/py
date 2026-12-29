using System;
using System.Runtime.CompilerServices;
#if NET8_0_OR_GREATER
using F4 = System.Runtime.Intrinsics.Vector128<float>;
using M4 = System.Runtime.Intrinsics.Vector128<float>;
#else
using F4 = Py.Vehicles.Scalar4;
using M4 = Py.Vehicles.Mask4;
#endif

namespace Py.Vehicles
{
    internal struct WheelGroup
    {
        public L3 Tread;
        public L3 TreadArm;
        public L3 OriginArm;
        public L3 Forward;
        public L3 Right;
        public L3 Up;
        public L3 Normal;
        public L3 GroundVelocity;
        public L3 GroundDrift;
        public L3 StaticAnchor;
        public L3 SuspensionImpulse;
        public L3 FrictionImpulse;
        public L3 SuspensionStep;
        public L3 FrictionStep;
        public F4 MaxLength;
        public F4 SpringStiffness;
        public F4 SpringDamping;
        public F4 RestLoad;
        public F4 Grip;
        public F4 RiseGrip;
        public F4 FallGrip;
        public F4 PeakSlip;
        public F4 PeakGrip;
        public F4 TailSlip;
        public F4 TailGrip;
        public F4 MotorIncrement;
        public F4 Radius;
        public F4 InputForce;
        public F4 MassForward;
        public F4 InverseCoupling;
        public F4 MassRight;
        public F4 Limit;
        public F4 InversePeakSlip;
        public F4 CircleStrength;
        public F4 AntiRoll;
        public F4 SubstepLength;
        public F4 SlipLongitudinal;
        public F4 SlipLateral;
        public F4 AngularVelocity;
        public F4 SpeedLongitudinal;
        public F4 SpeedLateral;
        public M4 Grounded;
        public M4 Suspended;
        public M4 CurveValid;
        public M4 Braking;
        public M4 Coupled;
        public M4 StaticAllowed;
        public M4 Limited;
        public M4 AnchorSet;
    }

    internal struct LaneStep
    {
        public L3 LinearVelocity;
        public L3 AngularVelocity;
        public L3 Gravity;
        public F4 H;
        public F4 InverseH;
        public F4 VirtualScale;
        public F4 Threshold;
        public F4 AnchorGain;
    }

    public static partial class VehicleSimulation
    {
        const int LaneWidth = 4;

        internal static void Solve(
            ref VehicleBody body,
            in VehicleSpec spec,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            in V3 gravity,
            float deltaTime)
        {
            if (spec.Substeps < 2 || wheels.Length < 2)
            {
                SolveScalar(ref body, in spec, wheels, wheelSpecs, contacts, frames, in gravity, deltaTime);
            }
            else
            {
                SolveLanes(ref body, in spec, wheels, wheelSpecs, contacts, frames, in gravity, deltaTime);
            }
        }

        [SkipLocalsInit]
        internal static void SolveLanes(
            ref VehicleBody body,
            in VehicleSpec spec,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            in V3 gravity,
            float deltaTime)
        {
            int count = wheels.Length;
            if (count == 0)
            {
                return;
            }

            int substeps = spec.Substeps < 1 ? 1 : spec.Substeps;
            float h = deltaTime / substeps;
            float inverseH = 1f / h;
            V3 gravityVelocity = gravity * h;
            float sliceTime = h / LongitudinalSlices;
            float staticThreshold = spec.VirtualScale * 0.2f;
            float virtualScale = spec.VirtualScale;
            float anchorGain = StaticAnchorBias * inverseH;
            V3 com = body.WorldCenterOfMass;
            Q inertiaFrame = body.InertiaFrame;
            SolveConstants(in body, wheelSpecs, contacts, frames, in gravity, sliceTime, in com, in inertiaFrame);

            int groupCount = (count + LaneWidth - 1) / LaneWidth;
            Span<WheelGroup> groups = stackalloc WheelGroup[groupCount];
            Span<WheelSpin> spins = stackalloc WheelSpin[count];
            Span<int> pairs = stackalloc int[count];
            for (int i = 0; i < count; i++)
            {
                ref readonly WheelSpec wheelSpec = ref wheelSpecs[i];
                ref WheelContact contact = ref contacts[i];
                ref WheelFrame frame = ref frames[i];
                ref WheelSpin spin = ref spins[i];
                spin = default;
                spin.Radius = wheelSpec.Radius;
                spin.MotorIncrement = frame.MotorIncrement;
                spin.BrakeIncrement = frame.BrakeIncrement;
                spin.FrictionToAngular = frame.FrictionToAngular;
                spin.StopScale = frame.StopScale;
                spin.Grounded = contact.Grounded != 0;
                spin.Braking = contact.BrakeTorque > 0f;
                spin.CurveValid = frame.CurveValid != 0;
                int pair = wheelSpec.AxlePair;
                bool antiRoll = (uint)pair < (uint)count
                    && wheelSpec.AntiRollStiffness > 0f
                    && wheelSpec.SuspensionMaxLength > 0f
                    && contact.Grounded != 0
                    && contacts[pair].Grounded != 0;
                pairs[i] = antiRoll ? pair : -1;
            }

            for (int g = 0; g < groupCount; g++)
            {
                Gather(ref groups[g], g * LaneWidth, count, wheels, wheelSpecs, contacts, frames, in com, h);
            }

            F4 hLane = Wide.Splat(h);
            F4 inverseHLane = Wide.Splat(inverseH);
            F4 virtualLane = Wide.Splat(virtualScale);
            F4 thresholdLane = Wide.Splat(staticThreshold);
            F4 anchorGainLane = Wide.Splat(anchorGain);
            F4 half = Wide.Splat(0.5f);
            L3 gravityLane = L3.Splat(gravityVelocity);

            for (int substep = 0; substep < substeps; substep++)
            {
                LaneStep shared;
                shared.LinearVelocity = L3.Splat(body.LinearVelocity);
                shared.AngularVelocity = L3.Splat(body.AngularVelocity);
                shared.Gravity = gravityLane;
                shared.H = hLane;
                shared.InverseH = inverseHLane;
                shared.VirtualScale = virtualLane;
                shared.Threshold = thresholdLane;
                shared.AnchorGain = anchorGainLane;
                for (int g = 0; g < groupCount; g++)
                {
                    int baseIndex = g * LaneWidth;
                    int active = count - baseIndex < LaneWidth ? count - baseIndex : LaneWidth;
                    StepGroup(ref groups[g], in shared, spins.Slice(baseIndex, active));
                }

                V3 linear = default;
                V3 angular = default;
                for (int g = 0; g < groupCount; g++)
                {
                    ref WheelGroup lane = ref groups[g];
                    int baseIndex = g * LaneWidth;
                    int active = count - baseIndex < LaneWidth ? count - baseIndex : LaneWidth;
                    M4 rolling = default;
                    float p0 = 0f, p1 = 0f, p2 = 0f, p3 = 0f;
                    for (int k = 0; k < active; k++)
                    {
                        int pair = pairs[baseIndex + k];
                        if (pair >= 0)
                        {
                            float length = Wide.Get(groups[pair / LaneWidth].SubstepLength, pair % LaneWidth);
                            if (k == 0) p0 = length;
                            else if (k == 1) p1 = length;
                            else if (k == 2) p2 = length;
                            else p3 = length;
                        }
                    }

                    bool r0 = active > 0 && pairs[baseIndex] >= 0;
                    bool r1 = active > 1 && pairs[baseIndex + 1] >= 0;
                    bool r2 = active > 2 && pairs[baseIndex + 2] >= 0;
                    bool r3 = active > 3 && pairs[baseIndex + 3] >= 0;
                    if (r0 | r1 | r2 | r3)
                    {
                        rolling = Wide.Mask(r0, r1, r2, r3);
                        F4 difference = Wide.Of(p0, p1, p2, p3) - lane.SubstepLength;
                        L3 antiRoll = lane.Normal * (difference * lane.AntiRoll * half * hLane);
                        lane.SuspensionStep = L3.Select(rolling, lane.SuspensionStep + antiRoll, lane.SuspensionStep);
                        lane.SuspensionImpulse = L3.Select(rolling, lane.SuspensionImpulse + antiRoll, lane.SuspensionImpulse);
                    }

                    L3 suspensionTorque = L3.Cross(lane.OriginArm, lane.SuspensionStep);
                    L3 frictionTorque = L3.Cross(lane.TreadArm, lane.FrictionStep);
                    if (active == LaneWidth)
                    {
                        Accumulate(ref linear, ref angular, in lane.SuspensionStep, in suspensionTorque, in lane.FrictionStep, in frictionTorque, 0);
                        Accumulate(ref linear, ref angular, in lane.SuspensionStep, in suspensionTorque, in lane.FrictionStep, in frictionTorque, 1);
                        Accumulate(ref linear, ref angular, in lane.SuspensionStep, in suspensionTorque, in lane.FrictionStep, in frictionTorque, 2);
                        Accumulate(ref linear, ref angular, in lane.SuspensionStep, in suspensionTorque, in lane.FrictionStep, in frictionTorque, 3);
                    }
                    else
                    {
                        for (int k = 0; k < active; k++)
                        {
                            Accumulate(ref linear, ref angular, in lane.SuspensionStep, in suspensionTorque, in lane.FrictionStep, in frictionTorque, k);
                        }
                    }
                }

                body.ApplyLinearImpulse(linear);
                body.ApplyAngularImpulse(inertiaFrame, angular);
            }

            for (int g = 0; g < groupCount; g++)
            {
                Scatter(ref groups[g], g * LaneWidth, count, wheels, contacts, frames);
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void StepGroup(ref WheelGroup lane, in LaneStep shared, Span<WheelSpin> spins)
        {
            F4 zero = Wide.Splat(0f);
            F4 one = Wide.Splat(1f);
            F4 minusOne = Wide.Splat(-1f);
            F4 inverseHalfPi = Wide.Splat(1f / M.HalfPi);
            F4 minimumSlip = Wide.Splat(MinimumSlipSpeed);
            F4 slices = Wide.Splat(LongitudinalSlices);
            F4 staticSpin = Wide.Splat(StaticFrictionAngularVelocity);
            F4 infinity = Wide.Splat(float.PositiveInfinity);
            L3 linearVelocity = shared.LinearVelocity;
            L3 angularVelocityBody = shared.AngularVelocity;
            L3 gravityLane = shared.Gravity;
            F4 hLane = shared.H;
            F4 inverseHLane = shared.InverseH;
            F4 virtualLane = shared.VirtualScale;
            F4 thresholdLane = shared.Threshold;
            F4 anchorGainLane = shared.AnchorGain;
            M4 grounded = lane.Grounded;

            L3 treadVelocity = linearVelocity + L3.Cross(angularVelocityBody, lane.TreadArm) - lane.GroundVelocity;
            L3 planar = L3.ProjectOnPlane(treadVelocity, lane.Normal);
            F4 speedX = L3.Dot(planar, lane.Forward);
            F4 speedY = L3.Dot(planar, lane.Right);
            lane.SpeedLongitudinal = speedX;
            lane.SpeedLateral = speedY;
            F4 absSpeedX = Wide.Abs(speedX);
            F4 absSpeedY = Wide.Abs(speedY);

            L3 suspensionVelocity = linearVelocity + L3.Cross(angularVelocityBody, lane.OriginArm) + gravityLane - lane.GroundVelocity;
            F4 previous = lane.SubstepLength;
            F4 length = previous + L3.Dot(suspensionVelocity, lane.Normal) * hLane;
            length = Lanes.Clamp(length, zero, lane.MaxLength);
            F4 force = (lane.MaxLength - length) * lane.SpringStiffness - (length - previous) * inverseHLane * lane.SpringDamping;
            force = Wide.Select(Wide.Lt(force, zero), zero, force);
            lane.SubstepLength = Wide.Select(grounded, length, previous);
            L3 suspensionStep = L3.Select(grounded, lane.Normal * (force * hLane), default);
            lane.SuspensionStep = suspensionStep;
            lane.SuspensionImpulse = L3.Select(grounded, lane.SuspensionImpulse + suspensionStep, default);
            F4 load = Wide.Select(grounded, Wide.Select(lane.Suspended, force, lane.RestLoad), zero);

            F4 gripLoad = load * lane.Grip;
            F4 maxFrictionX = MaximumGrip(ref lane, Wide.Abs(lane.SlipLongitudinal)) * gripLoad;
            F4 maxFrictionY = MaximumGrip(ref lane, Wide.Abs(lane.SlipLateral)) * gripLoad;

            F4 clampedForward = Wide.Select(Wide.Lt(absSpeedX, virtualLane), virtualLane, absSpeedX);
            F4 slipLateral = Wide.Select(grounded, Lanes.Atan2(speedY, clampedForward) * inverseHalfPi, zero);
            F4 frictionY = Wide.Select(Wide.Ge(slipLateral, zero), minusOne, one) * Grip(ref lane, Wide.Abs(slipLateral)) * gripLoad;

            F4 slipSpeed = Wide.Select(Wide.Lt(absSpeedX, minimumSlip), minimumSlip, absSpeedX);
            slipSpeed = Wide.Select(Wide.Lt(speedX, zero), -slipSpeed, slipSpeed);
            F4 inverseSlipSpeed = one / slipSpeed;
            F4 absSlipSpeed = Wide.Abs(slipSpeed);
            F4 slipScale = gripLoad * Wide.Abs(inverseSlipSpeed);
            F4 peakSpeed = lane.PeakSlip * absSlipSpeed;
            F4 tailSpeed = lane.TailSlip * absSlipSpeed;
            F4 peakForce = Wide.Select(lane.CurveValid, lane.PeakGrip * gripLoad, zero);
            F4 tailForce = Wide.Select(lane.CurveValid, lane.TailGrip * gripLoad, zero);
            F4 riseSlope = lane.RiseGrip * slipScale;
            F4 fallSlope = lane.FallGrip * slipScale;
            F4 radius = lane.Radius;
            F4 driveDelta = (lane.AngularVelocity + lane.MotorIncrement * slices) * radius - speedX;

            F4 angularVelocity = lane.AngularVelocity;
            F4 frictionX = SpinLanes(spins, ref angularVelocity, speedX, peakSpeed, tailSpeed, peakForce, tailForce, riseSlope, fallSlope);

            F4 relative = angularVelocity * radius - speedX;
            F4 slipLongitudinal = Wide.Select(grounded, relative * inverseSlipSpeed, zero);

            F4 brakeStop = Wide.Abs(relative) * lane.MassForward * inverseHLane;
            F4 driveStop = Wide.Select(lane.Coupled, Wide.Abs(driveDelta) * inverseHLane * lane.InverseCoupling, infinity);
            F4 stopX = Wide.Select(lane.Braking, brakeStop, driveStop);
            F4 inputForce = Wide.Select(Wide.Lt(stopX, lane.InputForce), stopX, lane.InputForce);

            frictionX = Lanes.Clamp(frictionX, -inputForce, inputForce);
            F4 stopY = absSpeedY * lane.MassRight * inverseHLane;
            frictionY = Lanes.Clamp(frictionY, -stopY, stopY);

            slipLongitudinal = Lanes.Clamp(slipLongitudinal, minusOne, one);
            lane.SlipLongitudinal = slipLongitudinal;
            lane.SlipLateral = Lanes.Clamp(slipLateral, minusOne, one);

            M4 limited = lane.Limited;
            if (Wide.Any(limited))
            {
                F4 limit = lane.Limit;
                angularVelocity = Wide.Select(limited, Lanes.Clamp(angularVelocity, -limit, limit), angularVelocity);
                F4 overspeed = absSpeedX - limit * radius;
                F4 boosted = frictionX + load * overspeed * Wide.Select(Wide.Ge(speedX, zero), minusOne, one);
                frictionX = Wide.Select(limited & grounded & Wide.Gt(overspeed, zero), boosted, frictionX);
            }

            lane.AngularVelocity = angularVelocity;

            M4 anchored = lane.StaticAllowed
                & Wide.Lt(absSpeedX, thresholdLane)
                & Wide.Lt(absSpeedY, thresholdLane)
                & Wide.Lt(Wide.Abs(angularVelocity), staticSpin);
            if (Wide.Any(anchored))
            {
                L3 anchor = L3.Select(lane.AnchorSet, lane.StaticAnchor + lane.GroundDrift, lane.Tread);
                lane.StaticAnchor = L3.Select(anchored, anchor, lane.StaticAnchor);
                L3 drift = L3.ProjectOnPlane(anchor - lane.Tread, lane.Up) * anchorGainLane;
                L3 correction = drift - L3.ProjectOnPlane(treadVelocity, lane.Up);
                frictionX = Wide.Select(anchored, L3.Dot(correction, lane.Forward) * lane.MassForward * inverseHLane, frictionX);
                frictionY = Wide.Select(anchored, L3.Dot(correction, lane.Right) * lane.MassRight * inverseHLane, frictionY);
            }

            lane.AnchorSet = anchored;

            frictionX = Lanes.Clamp(frictionX, -maxFrictionX, maxFrictionX);
            frictionY = Lanes.Clamp(frictionY, -maxFrictionY, maxFrictionY);

            F4 circle = Lanes.Clamp(Wide.Abs(slipLongitudinal) * lane.InversePeakSlip, zero, one) * lane.CircleStrength;
            frictionY = frictionY * (one - circle * circle * circle);

            L3 frictionStep = (lane.Forward * frictionX + lane.Right * frictionY) * hLane;
            lane.FrictionStep = frictionStep;
            lane.FrictionImpulse = lane.FrictionImpulse + frictionStep;
        }

        static void Gather(
            ref WheelGroup lane,
            int baseIndex,
            int count,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames,
            in V3 com,
            float h)
        {
            int last = count - 1;
            int i0 = baseIndex;
            int i1 = baseIndex + 1 < count ? baseIndex + 1 : last;
            int i2 = baseIndex + 2 < count ? baseIndex + 2 : last;
            int i3 = baseIndex + 3 < count ? baseIndex + 3 : last;
            ref readonly WheelSpec s0 = ref wheelSpecs[i0];
            ref readonly WheelSpec s1 = ref wheelSpecs[i1];
            ref readonly WheelSpec s2 = ref wheelSpecs[i2];
            ref readonly WheelSpec s3 = ref wheelSpecs[i3];
            ref WheelContact c0 = ref contacts[i0];
            ref WheelContact c1 = ref contacts[i1];
            ref WheelContact c2 = ref contacts[i2];
            ref WheelContact c3 = ref contacts[i3];
            ref WheelFrame f0 = ref frames[i0];
            ref WheelFrame f1 = ref frames[i1];
            ref WheelFrame f2 = ref frames[i2];
            ref WheelFrame f3 = ref frames[i3];
            ref WheelState w0 = ref wheels[i0];
            ref WheelState w1 = ref wheels[i1];
            ref WheelState w2 = ref wheels[i2];
            ref WheelState w3 = ref wheels[i3];

            lane.Tread = L3.Of(f0.Tread, f1.Tread, f2.Tread, f3.Tread);
            lane.TreadArm = L3.Of(f0.Tread - com, f1.Tread - com, f2.Tread - com, f3.Tread - com);
            lane.OriginArm = L3.Of(f0.Origin - com, f1.Origin - com, f2.Origin - com, f3.Origin - com);
            lane.Forward = L3.Of(f0.Forward, f1.Forward, f2.Forward, f3.Forward);
            lane.Right = L3.Of(f0.Right, f1.Right, f2.Right, f3.Right);
            lane.Up = L3.Of(f0.Up, f1.Up, f2.Up, f3.Up);
            lane.Normal = L3.Of(c0.Normal, c1.Normal, c2.Normal, c3.Normal);
            lane.GroundVelocity = L3.Of(c0.GroundVelocity, c1.GroundVelocity, c2.GroundVelocity, c3.GroundVelocity);
            lane.GroundDrift = L3.Of(
                M.ProjectOnPlane(c0.GroundVelocity * h, f0.Up),
                M.ProjectOnPlane(c1.GroundVelocity * h, f1.Up),
                M.ProjectOnPlane(c2.GroundVelocity * h, f2.Up),
                M.ProjectOnPlane(c3.GroundVelocity * h, f3.Up));
            lane.StaticAnchor = L3.Of(w0.StaticAnchor, w1.StaticAnchor, w2.StaticAnchor, w3.StaticAnchor);
            lane.SuspensionImpulse = L3.Of(c0.SuspensionImpulse, c1.SuspensionImpulse, c2.SuspensionImpulse, c3.SuspensionImpulse);
            lane.FrictionImpulse = L3.Of(c0.FrictionImpulse, c1.FrictionImpulse, c2.FrictionImpulse, c3.FrictionImpulse);
            lane.SuspensionStep = default;
            lane.FrictionStep = default;
            lane.MaxLength = Wide.Of(f0.MaxLength, f1.MaxLength, f2.MaxLength, f3.MaxLength);
            lane.SpringStiffness = Wide.Of(s0.SpringStiffness, s1.SpringStiffness, s2.SpringStiffness, s3.SpringStiffness);
            lane.SpringDamping = Wide.Of(s0.SpringDamping, s1.SpringDamping, s2.SpringDamping, s3.SpringDamping);
            lane.RestLoad = Wide.Of(f0.RestLoad, f1.RestLoad, f2.RestLoad, f3.RestLoad);
            lane.Grip = Wide.Of(c0.Grip, c1.Grip, c2.Grip, c3.Grip);
            lane.RiseGrip = Wide.Of(f0.RiseGrip, f1.RiseGrip, f2.RiseGrip, f3.RiseGrip);
            lane.FallGrip = Wide.Of(f0.FallGrip, f1.FallGrip, f2.FallGrip, f3.FallGrip);
            lane.PeakSlip = Wide.Of(s0.Friction.PeakSlip, s1.Friction.PeakSlip, s2.Friction.PeakSlip, s3.Friction.PeakSlip);
            lane.PeakGrip = Wide.Of(s0.Friction.PeakGrip, s1.Friction.PeakGrip, s2.Friction.PeakGrip, s3.Friction.PeakGrip);
            lane.TailSlip = Wide.Of(s0.Friction.TailSlip, s1.Friction.TailSlip, s2.Friction.TailSlip, s3.Friction.TailSlip);
            lane.TailGrip = Wide.Of(s0.Friction.TailGrip, s1.Friction.TailGrip, s2.Friction.TailGrip, s3.Friction.TailGrip);
            lane.MotorIncrement = Wide.Of(f0.MotorIncrement, f1.MotorIncrement, f2.MotorIncrement, f3.MotorIncrement);
            lane.Radius = Wide.Of(s0.Radius, s1.Radius, s2.Radius, s3.Radius);
            lane.InputForce = Wide.Of(f0.InputForce, f1.InputForce, f2.InputForce, f3.InputForce);
            lane.MassForward = Wide.Of(f0.MassForward, f1.MassForward, f2.MassForward, f3.MassForward);
            lane.InverseCoupling = Wide.Of(f0.InverseCoupling, f1.InverseCoupling, f2.InverseCoupling, f3.InverseCoupling);
            lane.MassRight = Wide.Of(f0.MassRight, f1.MassRight, f2.MassRight, f3.MassRight);
            lane.Limit = Wide.Of(f0.AngularVelocityLimit, f1.AngularVelocityLimit, f2.AngularVelocityLimit, f3.AngularVelocityLimit);
            lane.InversePeakSlip = Wide.Of(f0.InversePeakSlip, f1.InversePeakSlip, f2.InversePeakSlip, f3.InversePeakSlip);
            lane.CircleStrength = Wide.Of(s0.FrictionCircleStrength, s1.FrictionCircleStrength, s2.FrictionCircleStrength, s3.FrictionCircleStrength);
            lane.AntiRoll = Wide.Of(s0.AntiRollStiffness, s1.AntiRollStiffness, s2.AntiRollStiffness, s3.AntiRollStiffness);
            lane.SubstepLength = Wide.Of(f0.SubstepLength, f1.SubstepLength, f2.SubstepLength, f3.SubstepLength);
            lane.SlipLongitudinal = Wide.Of(w0.SlipLongitudinal, w1.SlipLongitudinal, w2.SlipLongitudinal, w3.SlipLongitudinal);
            lane.SlipLateral = Wide.Of(w0.SlipLateral, w1.SlipLateral, w2.SlipLateral, w3.SlipLateral);
            lane.AngularVelocity = Wide.Of(w0.AngularVelocity, w1.AngularVelocity, w2.AngularVelocity, w3.AngularVelocity);
            lane.SpeedLongitudinal = Wide.Of(c0.SpeedLongitudinal, c1.SpeedLongitudinal, c2.SpeedLongitudinal, c3.SpeedLongitudinal);
            lane.SpeedLateral = Wide.Of(c0.SpeedLateral, c1.SpeedLateral, c2.SpeedLateral, c3.SpeedLateral);
            lane.Grounded = Wide.Mask(c0.Grounded != 0, c1.Grounded != 0, c2.Grounded != 0, c3.Grounded != 0);
            lane.Suspended = Wide.Mask(s0.SuspensionMaxLength > 0f, s1.SuspensionMaxLength > 0f, s2.SuspensionMaxLength > 0f, s3.SuspensionMaxLength > 0f);
            lane.CurveValid = Wide.Mask(f0.CurveValid != 0, f1.CurveValid != 0, f2.CurveValid != 0, f3.CurveValid != 0);
            lane.Braking = Wide.Mask(c0.BrakeTorque > 0f, c1.BrakeTorque > 0f, c2.BrakeTorque > 0f, c3.BrakeTorque > 0f);
            lane.Coupled = Wide.Mask(f0.InverseCoupling > 0f, f1.InverseCoupling > 0f, f2.InverseCoupling > 0f, f3.InverseCoupling > 0f);
            lane.StaticAllowed = Wide.Mask(
                f0.DisableStatic == 0 && c0.Grounded != 0 && c0.MotorTorque == 0f,
                f1.DisableStatic == 0 && c1.Grounded != 0 && c1.MotorTorque == 0f,
                f2.DisableStatic == 0 && c2.Grounded != 0 && c2.MotorTorque == 0f,
                f3.DisableStatic == 0 && c3.Grounded != 0 && c3.MotorTorque == 0f);
            lane.Limited = Wide.Mask(
                f0.AngularVelocityLimit < float.PositiveInfinity && f0.AngularVelocityLimit > 0f,
                f1.AngularVelocityLimit < float.PositiveInfinity && f1.AngularVelocityLimit > 0f,
                f2.AngularVelocityLimit < float.PositiveInfinity && f2.AngularVelocityLimit > 0f,
                f3.AngularVelocityLimit < float.PositiveInfinity && f3.AngularVelocityLimit > 0f);
            lane.AnchorSet = Wide.Mask(w0.StaticAnchorSet != 0, w1.StaticAnchorSet != 0, w2.StaticAnchorSet != 0, w3.StaticAnchorSet != 0);
        }

        static void Scatter(
            ref WheelGroup lane,
            int baseIndex,
            int count,
            Span<WheelState> wheels,
            Span<WheelContact> contacts,
            Span<WheelFrame> frames)
        {
            int active = count - baseIndex < LaneWidth ? count - baseIndex : LaneWidth;
            for (int k = 0; k < active; k++)
            {
                int i = baseIndex + k;
                ref WheelState wheel = ref wheels[i];
                ref WheelContact contact = ref contacts[i];
                ref WheelFrame frame = ref frames[i];
                wheel.SlipLongitudinal = Wide.Get(lane.SlipLongitudinal, k);
                wheel.SlipLateral = Wide.Get(lane.SlipLateral, k);
                wheel.AngularVelocity = Wide.Get(lane.AngularVelocity, k);
                wheel.StaticAnchor = lane.StaticAnchor.Lane(k);
                wheel.StaticAnchorSet = Wide.Bit(lane.AnchorSet, k) ? (byte)1 : (byte)0;
                contact.SpeedLongitudinal = Wide.Get(lane.SpeedLongitudinal, k);
                contact.SpeedLateral = Wide.Get(lane.SpeedLateral, k);
                contact.SuspensionImpulse = lane.SuspensionImpulse.Lane(k);
                contact.FrictionImpulse = lane.FrictionImpulse.Lane(k);
                frame.SubstepLength = Wide.Get(lane.SubstepLength, k);
                frame.SuspensionStepImpulse = lane.SuspensionStep.Lane(k);
                frame.FrictionStepImpulse = lane.FrictionStep.Lane(k);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Accumulate(ref V3 linear, ref V3 angular, in L3 suspension, in L3 suspensionTorque, in L3 friction, in L3 frictionTorque, int k)
        {
            linear += suspension.Lane(k);
            angular += suspensionTorque.Lane(k);
            linear += friction.Lane(k);
            angular += frictionTorque.Lane(k);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static F4 Grip(ref WheelGroup lane, F4 slip)
        {
            F4 zero = Wide.Splat(0f);
            F4 fall = lane.PeakGrip + (slip - lane.PeakSlip) * lane.FallGrip;
            F4 upper = Wide.Select(Wide.Ge(slip, lane.TailSlip), lane.TailGrip, fall);
            F4 curve = Wide.Select(Wide.Le(slip, lane.PeakSlip), slip * lane.RiseGrip, upper);
            return Wide.Select(Wide.Not(lane.CurveValid) | Wide.Le(slip, zero), zero, curve);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static F4 MaximumGrip(ref WheelGroup lane, F4 slip) =>
            Wide.Select(Wide.Lt(slip, lane.PeakSlip), lane.PeakGrip, Grip(ref lane, slip));

        static F4 SpinLanes(
            Span<WheelSpin> spins,
            ref F4 angularVelocity,
            F4 speed,
            F4 peakSpeed,
            F4 tailSpeed,
            F4 peakForce,
            F4 tailForce,
            F4 riseSlope,
            F4 fallSlope)
        {
            float a0 = Wide.Get(angularVelocity, 0), a1 = Wide.Get(angularVelocity, 1), a2 = Wide.Get(angularVelocity, 2), a3 = Wide.Get(angularVelocity, 3);
            float x0 = SpinLane(ref spins[0], ref a0, Wide.Get(speed, 0), Wide.Get(peakSpeed, 0), Wide.Get(tailSpeed, 0), Wide.Get(peakForce, 0), Wide.Get(tailForce, 0), Wide.Get(riseSlope, 0), Wide.Get(fallSlope, 0));
            float x1 = 0f, x2 = 0f, x3 = 0f;
            if (spins.Length > 1)
            {
                x1 = SpinLane(ref spins[1], ref a1, Wide.Get(speed, 1), Wide.Get(peakSpeed, 1), Wide.Get(tailSpeed, 1), Wide.Get(peakForce, 1), Wide.Get(tailForce, 1), Wide.Get(riseSlope, 1), Wide.Get(fallSlope, 1));
            }

            if (spins.Length > 2)
            {
                x2 = SpinLane(ref spins[2], ref a2, Wide.Get(speed, 2), Wide.Get(peakSpeed, 2), Wide.Get(tailSpeed, 2), Wide.Get(peakForce, 2), Wide.Get(tailForce, 2), Wide.Get(riseSlope, 2), Wide.Get(fallSlope, 2));
            }

            if (spins.Length > 3)
            {
                x3 = SpinLane(ref spins[3], ref a3, Wide.Get(speed, 3), Wide.Get(peakSpeed, 3), Wide.Get(tailSpeed, 3), Wide.Get(peakForce, 3), Wide.Get(tailForce, 3), Wide.Get(riseSlope, 3), Wide.Get(fallSlope, 3));
            }

            angularVelocity = Wide.Of(a0, a1, a2, a3);
            return Wide.Of(x0, x1, x2, x3);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float SpinLane(ref WheelSpin spin, ref float angularVelocity, float speed, float peakSpeed, float tailSpeed, float peakForce, float tailForce, float riseSlope, float fallSlope)
        {
            spin.SpeedLongitudinal = speed;
            spin.PeakSpeed = peakSpeed;
            spin.TailSpeed = tailSpeed;
            spin.PeakForce = peakForce;
            spin.TailForce = tailForce;
            spin.RiseSlope = riseSlope;
            spin.FallSlope = fallSlope;
            return Spin(in spin, ref angularVelocity, true);
        }
    }
}
