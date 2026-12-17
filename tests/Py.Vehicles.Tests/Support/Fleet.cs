using System;
using Py.Vehicles;

namespace Py.Vehicles.Testing
{
    public struct PlaneGround : IWheelGround
    {
        public V3 Normal;
        public float Offset;
        public V3 Velocity;
        public int Body;

        public static PlaneGround Flat => new PlaneGround { Normal = V3.Up, Offset = 0f, Body = -1 };

        public static PlaneGround Slope(float angle)
        {
            M.SinCos(angle, out float s, out float c);
            return new PlaneGround { Normal = new V3(0f, c, s), Offset = 0f, Body = -1 };
        }

        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            hit = default;
            float approach = M.Dot(Normal, cast.Direction);
            if (approach >= 0f)
            {
                return false;
            }

            float height = M.Dot(Normal, cast.Origin) - Offset;
            float distance = (cast.Radius - height) / approach;
            if (distance > cast.Length)
            {
                return false;
            }

            if (distance < 0f)
            {
                distance = 0f;
            }

            V3 center = cast.Origin + cast.Direction * distance;
            hit.Distance = distance;
            hit.Normal = Normal;
            hit.Point = center - Normal * cast.Radius;
            hit.Body = Body;
            hit.BodyVelocity = Velocity;
            return true;
        }
    }

    public struct ImpulseTotal : IImpulseSink
    {
        public V3 Linear;
        public int Count;

        public void ApplyImpulse(int body, V3 impulse, V3 point)
        {
            Linear += impulse;
            Count++;
        }
    }

    public sealed class Fleet
    {
        public readonly int Count;
        public readonly VehicleSpec[] Specs;
        public readonly VehicleState[] States;
        public readonly VehicleInput[] Inputs;
        public readonly VehicleBody[] Bodies;
        public readonly WheelState[] Wheels;
        public readonly WheelSpec[] WheelSpecs;
        public readonly WheelContact[] Contacts;
        public readonly VehicleTelemetry[] Telemetry;
        public readonly float[] Table;
        public V3 Gravity = new V3(0f, -9.81f, 0f);

        public Fleet(int count, float spacing = 6f, Q rotation = default, float height = 0.75f)
        {
            if (rotation.w == 0f && rotation.x == 0f && rotation.y == 0f && rotation.z == 0f)
            {
                rotation = Q.Identity;
            }

            Count = count;
            Specs = new VehicleSpec[count];
            States = new VehicleState[count];
            Inputs = new VehicleInput[count];
            Bodies = new VehicleBody[count];
            Wheels = new WheelState[count * VehiclePresets.CarWheelCount];
            WheelSpecs = new WheelSpec[count * VehiclePresets.CarWheelCount];
            Contacts = new WheelContact[count * VehiclePresets.CarWheelCount];
            Telemetry = new VehicleTelemetry[count];
            Table = new float[VehiclePresets.CarTableLength];
            VehiclePresets.WriteCarTable(Table, 0);
            int side = Math.Max(1, (int)MathF.Ceiling(MathF.Sqrt(count)));
            for (int v = 0; v < count; v++)
            {
                int first = v * VehiclePresets.CarWheelCount;
                Specs[v] = VehiclePresets.Car(first, 0);
                VehiclePresets.WriteCarWheels(WheelSpecs, first, true, false);
                V3 position = new V3((v % side) * spacing, height, (v / side) * spacing * 2f);
                Bodies[v] = VehiclePresets.CarBody(position, rotation);
            }
        }

        public void Step<TGround>(ref TGround ground, float deltaTime)
            where TGround : struct, IWheelGround
        {
            Step(ref ground, deltaTime, 0, Count);
        }

        public void Step<TGround>(ref TGround ground, float deltaTime, int start, int end)
            where TGround : struct, IWheelGround
        {
            VehicleBatch.Step<TGround>(Specs, States, Inputs, Bodies, 0, Wheels, WheelSpecs, Contacts, Telemetry, Table, ref ground, Gravity, deltaTime, start, end);
            for (int v = start; v < end; v++)
            {
                Integrate(ref Bodies[v], Gravity, deltaTime);
            }
        }

        public static void Integrate(ref VehicleBody body, V3 gravity, float deltaTime)
        {
            body.LinearVelocity += gravity * deltaTime;
            V3 com = body.WorldCenterOfMass;
            com += body.LinearVelocity * deltaTime;
            body.Rotation = M.Integrate(body.Rotation, body.AngularVelocity, deltaTime);
            body.Position = com - body.Rotation.Rotate(body.CenterOfMass);
        }

        public ulong Digest() => VehicleDigest.Of(Bodies, States, Wheels);

        public Snapshot Capture()
        {
            Snapshot snapshot = new Snapshot(Count);
            Bodies.CopyTo(snapshot.Bodies, 0);
            States.CopyTo(snapshot.States, 0);
            Wheels.CopyTo(snapshot.Wheels, 0);
            return snapshot;
        }

        public void Restore(Snapshot snapshot)
        {
            snapshot.Bodies.CopyTo(Bodies, 0);
            snapshot.States.CopyTo(States, 0);
            snapshot.Wheels.CopyTo(Wheels, 0);
        }

        public sealed class Snapshot
        {
            public readonly VehicleBody[] Bodies;
            public readonly VehicleState[] States;
            public readonly WheelState[] Wheels;

            public Snapshot(int count)
            {
                Bodies = new VehicleBody[count];
                States = new VehicleState[count];
                Wheels = new WheelState[count * VehiclePresets.CarWheelCount];
            }
        }

        public float ForwardSpeed(int v) => M.Dot(Bodies[v].LinearVelocity, Bodies[v].Rotation.Rotate(V3.Forward));
    }
}
