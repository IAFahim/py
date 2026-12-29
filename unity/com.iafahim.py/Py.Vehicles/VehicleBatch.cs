using System;
using System.Runtime.CompilerServices;

namespace Py.Vehicles
{
    public interface IImpulseSink
    {
        void ApplyImpulse(int body, V3 impulse, V3 point);
    }

    public static class VehicleBatch
    {
        public static void Step<TGround>(
            ReadOnlySpan<VehicleSpec> specs,
            Span<VehicleState> states,
            ReadOnlySpan<VehicleInput> inputs,
            Span<VehicleBody> bodies,
            int bodyIndexOffset,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<VehicleTelemetry> telemetry,
            ReadOnlySpan<float> table,
            ref TGround ground,
            V3 gravity,
            float deltaTime,
            int start,
            int end)
            where TGround : struct, IWheelGround
        {
            for (int v = start; v < end; v++)
            {
                ref readonly VehicleSpec spec = ref specs[v];
                telemetry[v] = VehicleSimulation.Step(
                    ref bodies[v],
                    bodyIndexOffset + v,
                    ref states[v],
                    in spec,
                    in inputs[v],
                    wheels.Slice(spec.FirstWheel, spec.WheelCount),
                    wheelSpecs.Slice(spec.FirstWheel, spec.WheelCount),
                    contacts.Slice(spec.FirstWheel, spec.WheelCount),
                    table,
                    ref ground,
                    gravity,
                    deltaTime);
            }
        }

        public static void ApplyReactions<TSink>(ReadOnlySpan<WheelContact> contacts, ref TSink sink)
            where TSink : struct, IImpulseSink
        {
            for (int i = 0; i < contacts.Length; i++)
            {
                ref readonly WheelContact contact = ref contacts[i];
                if (contact.Grounded != 0 && contact.Body >= 0)
                {
                    sink.ApplyImpulse(contact.Body, -(contact.SuspensionImpulse + contact.FrictionImpulse), contact.Point);
                }
            }
        }
    }

    public static unsafe class VehicleDigest
    {
        const ulong Offset = 14695981039346656037UL;
        const ulong Prime = 0x9E3779B97F4A7C15UL;
        const ulong LaneB = 0xC2B2AE3D27D4EB4FUL;
        const ulong LaneC = 0x165667B19E3779F9UL;
        const ulong LaneD = 0x27D4EB2F165667C5UL;

        public static ulong Start => Offset;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, uint value) => (hash ^ value) * Prime;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, float value) => Mix(hash, *(uint*)&value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, V3 value) => Mix(Mix(Mix(hash, value.x), value.y), value.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, Q value) => Mix(Mix(Mix(Mix(hash, value.x), value.y), value.z), value.w);

        public static ulong Mix(ulong hash, in VehicleBody body)
        {
            hash = Mix(hash, body.Position);
            hash = Mix(hash, body.Rotation);
            hash = Mix(hash, body.LinearVelocity);
            return Mix(hash, body.AngularVelocity);
        }

        public static ulong Mix(ulong hash, in VehicleState state)
        {
            hash = Mix(hash, state.SteeringPosition);
            hash = Mix(hash, state.EngineAngularVelocity);
            hash = Mix(hash, state.GearRatio);
            hash = Mix(hash, (uint)state.Gear);
            return Mix(hash, (uint)state.EngineRunning);
        }

        public static ulong Mix(ulong hash, in WheelState wheel)
        {
            hash = Mix(hash, wheel.SteerAngle);
            hash = Mix(hash, wheel.AngularVelocity);
            hash = Mix(hash, wheel.RotationAngle);
            hash = Mix(hash, wheel.SuspensionLength);
            hash = Mix(hash, wheel.SlipLongitudinal);
            hash = Mix(hash, wheel.SlipLateral);
            hash = Mix(hash, wheel.StaticAnchor);
            return Mix(hash, (uint)wheel.StaticAnchorSet | ((uint)wheel.Grounded << 8));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Finish(ulong hash)
        {
            hash ^= hash >> 33;
            hash *= 0xFF51AFD7ED558CCDUL;
            hash ^= hash >> 33;
            hash *= 0xC4CEB9FE1A85EC53UL;
            return hash ^ (hash >> 33);
        }

        public static ulong Of(ReadOnlySpan<VehicleBody> bodies, ReadOnlySpan<VehicleState> states, ReadOnlySpan<WheelState> wheels)
        {
            ulong a = Offset;
            ulong b = LaneB;
            ulong c = LaneC;
            ulong d = LaneD;
            for (int i = 0; i < bodies.Length; i++)
            {
                ref readonly VehicleBody body = ref bodies[i];
                a = Mix(Mix(Mix(a, body.Position.x), body.Rotation.x), body.LinearVelocity.x);
                b = Mix(Mix(Mix(b, body.Position.y), body.Rotation.y), body.LinearVelocity.y);
                c = Mix(Mix(Mix(c, body.Position.z), body.Rotation.z), body.LinearVelocity.z);
                d = Mix(Mix(Mix(Mix(d, body.Rotation.w), body.AngularVelocity.x), body.AngularVelocity.y), body.AngularVelocity.z);
            }

            for (int i = 0; i < states.Length; i++)
            {
                ref readonly VehicleState state = ref states[i];
                a = Mix(a, state.SteeringPosition);
                b = Mix(b, state.EngineAngularVelocity);
                c = Mix(c, state.GearRatio);
                d = Mix(d, (uint)state.Gear ^ ((uint)state.EngineRunning << 31));
            }

            for (int i = 0; i < wheels.Length; i++)
            {
                ref readonly WheelState wheel = ref wheels[i];
                a = Mix(Mix(Mix(a, wheel.SteerAngle), wheel.SlipLongitudinal), wheel.StaticAnchor.y);
                b = Mix(Mix(Mix(b, wheel.AngularVelocity), wheel.SlipLateral), wheel.StaticAnchor.z);
                c = Mix(Mix(c, wheel.RotationAngle), wheel.StaticAnchor.x);
                d = Mix(Mix(d, wheel.SuspensionLength), (uint)wheel.StaticAnchorSet | ((uint)wheel.Grounded << 8));
            }

            return Finish(Finish(a) ^ Finish(b) * Prime ^ Finish(c) * LaneB ^ Finish(d) * LaneC ^ (ulong)(bodies.Length + states.Length + wheels.Length));
        }
    }
}
