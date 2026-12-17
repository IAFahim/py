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
        const ulong Prime = 1099511628211UL;

        public static ulong Start => Offset;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, uint value)
        {
            hash = (hash ^ (value & 0xffu)) * Prime;
            hash = (hash ^ ((value >> 8) & 0xffu)) * Prime;
            hash = (hash ^ ((value >> 16) & 0xffu)) * Prime;
            return (hash ^ (value >> 24)) * Prime;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong hash, float value) => Mix(hash, *(uint*)&value);

        public static ulong Mix(ulong hash, V3 value) => Mix(Mix(Mix(hash, value.x), value.y), value.z);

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
            hash = Mix(hash, (uint)wheel.StaticAnchorSet);
            return Mix(hash, (uint)wheel.Grounded);
        }

        public static ulong Of(ReadOnlySpan<VehicleBody> bodies, ReadOnlySpan<VehicleState> states, ReadOnlySpan<WheelState> wheels)
        {
            ulong hash = Offset;
            for (int i = 0; i < bodies.Length; i++)
            {
                hash = Mix(hash, in bodies[i]);
            }

            for (int i = 0; i < states.Length; i++)
            {
                hash = Mix(hash, in states[i]);
            }

            for (int i = 0; i < wheels.Length; i++)
            {
                hash = Mix(hash, in wheels[i]);
            }

            return hash;
        }
    }
}
