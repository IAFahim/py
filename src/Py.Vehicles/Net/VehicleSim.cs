using System;
using System.Runtime.CompilerServices;

namespace Py.Vehicles
{
    public struct VehicleSimHeader
    {
        public uint Magic;
        public int WorldBytes;
        public int Cars;
        public int Wheels;
        public long Tick;
        public int Length;
        public int Reserved;
    }

    public unsafe struct VehicleSim : IDisposable
    {
        public const uint Magic = 0x4D535650u;
        public const int HeaderBytes = 64;
        public World World;
        public Buf<int> BodyIds;
        public Buf<VehicleBody> Chassis;
        public Buf<VehicleSpec> Specs;
        public Buf<VehicleState> States;
        public Buf<VehicleInput> Inputs;
        public Buf<WheelState> Wheels;
        public Buf<WheelSpec> WheelSpecs;
        public Buf<WheelContact> Contacts;
        public Buf<VehicleTelemetry> Telemetry;
        public Buf<float> Table;
        public Buf<float> SurfaceGrip;
        public float DeltaTime;
        public int Workers;

        public static VehicleSim Create(World world, int cars, float deltaTime)
        {
            var sim = default(VehicleSim);
            sim.World = world;
            int c = cars < 1 ? 1 : cars;
            sim.BodyIds = new Buf<int>(c);
            sim.Chassis = new Buf<VehicleBody>(c);
            sim.Specs = new Buf<VehicleSpec>(c);
            sim.States = new Buf<VehicleState>(c);
            sim.Inputs = new Buf<VehicleInput>(c);
            sim.Telemetry = new Buf<VehicleTelemetry>(c);
            sim.Wheels = new Buf<WheelState>(c * 4);
            sim.WheelSpecs = new Buf<WheelSpec>(c * 4);
            sim.Contacts = new Buf<WheelContact>(c * 4);
            sim.Table = new Buf<float>(32);
            sim.SurfaceGrip = new Buf<float>(1);
            sim.DeltaTime = deltaTime;
            sim.Workers = 1;
            return sim;
        }

        public readonly int CarCount => BodyIds.Length;

        public int AddTable(ReadOnlySpan<float> values)
        {
            int start = Table.Length;
            for (int i = 0; i < values.Length; i++) Table.Add(values[i]);
            return start;
        }

        public int AddCar(int body, VehicleSpec spec, ReadOnlySpan<WheelSpec> wheels)
        {
            spec.FirstWheel = Wheels.Length;
            spec.WheelCount = wheels.Length;
            for (int w = 0; w < wheels.Length; w++)
            {
                WheelSpecs.Add(wheels[w]);
                Wheels.Add(default);
                Contacts.Add(default);
            }

            Chassis.Add(VehicleBody.Load(World.Bodies[body].Pose, World.MotionRef(body)));
            States.Add(default);
            Inputs.Add(default);
            Telemetry.Add(default);
            Specs.Add(spec);
            return BodyIds.Add(body);
        }

        public void Step()
        {
            int n = BodyIds.Length;
            World.UpdateBroadphase();
            VehicleWorld.Step(
                in World,
                new ReadOnlySpan<int>(BodyIds.Ptr, n),
                new Span<VehicleBody>(Chassis.Ptr, n),
                new ReadOnlySpan<VehicleSpec>(Specs.Ptr, n),
                new Span<VehicleState>(States.Ptr, n),
                new ReadOnlySpan<VehicleInput>(Inputs.Ptr, n),
                new Span<WheelState>(Wheels.Ptr, Wheels.Length),
                new ReadOnlySpan<WheelSpec>(WheelSpecs.Ptr, WheelSpecs.Length),
                new Span<WheelContact>(Contacts.Ptr, Contacts.Length),
                new Span<VehicleTelemetry>(Telemetry.Ptr, n),
                new ReadOnlySpan<float>(Table.Ptr, Table.Length),
                new ReadOnlySpan<float>(SurfaceGrip.Ptr, SurfaceGrip.Length),
                DeltaTime,
                0,
                n);
            VehicleWorld.StoreMotions(in World, new ReadOnlySpan<int>(BodyIds.Ptr, n), new ReadOnlySpan<VehicleBody>(Chassis.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n), 0, n);
            VehicleWorld.Wake(ref World, new ReadOnlySpan<int>(BodyIds.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n));
            VehicleWorld.ApplyReactions(ref World, new ReadOnlySpan<VehicleSpec>(Specs.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n), new ReadOnlySpan<WheelContact>(Contacts.Ptr, Contacts.Length));
            World.FixedDelta = DeltaTime;
            World.Step(Workers);
        }

        public readonly int StateSize => HeaderBytes + World.SnapshotSize + BodyIds.Length * (sizeof(VehicleState) + sizeof(VehicleInput)) + Wheels.Length * sizeof(WheelState);

        [SkipLocalsInit]
        public readonly int Capture(byte* dst, int capacity)
        {
            int worldBytes = World.SnapshotSize;
            int n = BodyIds.Length;
            int total = HeaderBytes + worldBytes + n * (sizeof(VehicleState) + sizeof(VehicleInput)) + Wheels.Length * sizeof(WheelState);
            if (total > capacity) return -1;
            var h = (VehicleSimHeader*)dst;
            new Span<byte>(dst, HeaderBytes).Clear();
            h->Magic = Magic;
            h->WorldBytes = worldBytes;
            h->Cars = n;
            h->Wheels = Wheels.Length;
            h->Tick = World.Tick;
            h->Length = total;
            byte* p = dst + HeaderBytes;
            World.Capture(p);
            p += worldBytes;
            Copy(States.Ptr, p, n * sizeof(VehicleState));
            p += n * sizeof(VehicleState);
            Copy(Wheels.Ptr, p, Wheels.Length * sizeof(WheelState));
            p += Wheels.Length * sizeof(WheelState);
            Copy(Inputs.Ptr, p, n * sizeof(VehicleInput));
            return total;
        }

        public static bool Read(byte* src, int length, out VehicleSimHeader header)
        {
            header = default;
            if (src == null || length < HeaderBytes) return false;
            header = *(VehicleSimHeader*)src;
            return header.Magic == Magic && header.Length == length && header.WorldBytes > 0 && header.Cars >= 0 && header.Wheels >= 0;
        }

        public bool Restore(byte* src, int length)
        {
            if (!Read(src, length, out var h) || h.Cars != BodyIds.Length || h.Wheels != Wheels.Length) return false;
            int n = h.Cars;
            if ((long)HeaderBytes + h.WorldBytes + (long)n * (sizeof(VehicleState) + sizeof(VehicleInput)) + (long)h.Wheels * sizeof(WheelState) != length) return false;
            byte* p = src + HeaderBytes;
            World.Restore(p);
            p += h.WorldBytes;
            Copy(p, States.Ptr, n * sizeof(VehicleState));
            p += n * sizeof(VehicleState);
            Copy(p, Wheels.Ptr, h.Wheels * sizeof(WheelState));
            p += h.Wheels * sizeof(WheelState);
            Copy(p, Inputs.Ptr, n * sizeof(VehicleInput));
            return true;
        }

        public static bool ReadInputs(byte* src, int length, VehicleInput* dst, int count)
        {
            if (!Read(src, length, out var h) || h.Cars != count) return false;
            Copy(src + length - count * sizeof(VehicleInput), dst, count * sizeof(VehicleInput));
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Copy(void* from, void* to, int bytes)
        {
            if (bytes > 0) Buffer.MemoryCopy(from, to, bytes, bytes);
        }

        public readonly Pose CarPose(int car) => World.Bodies[BodyIds.Ptr[car]].Pose;

        public readonly ulong CarDigest(int car)
        {
            int id = BodyIds.Ptr[car];
            ulong hash = VehicleDigest.Start;
            hash = VehicleDigest.Mix(hash, VehicleBody.Load(World.Bodies[id].Pose, World.MotionRef(id)));
            hash = VehicleDigest.Mix(hash, in States.Ptr[car]);
            ref readonly VehicleSpec spec = ref Specs.Ptr[car];
            for (int w = spec.FirstWheel; w < spec.FirstWheel + spec.WheelCount; w++) hash = VehicleDigest.Mix(hash, in Wheels.Ptr[w]);
            return VehicleDigest.Finish(hash);
        }

        public readonly ulong Digest()
        {
            ulong hash = World.Digest();
            for (int v = 0; v < BodyIds.Length; v++) hash = VehicleDigest.Mix(hash, in States.Ptr[v]);
            for (int w = 0; w < Wheels.Length; w++) hash = VehicleDigest.Mix(hash, in Wheels.Ptr[w]);
            return VehicleDigest.Finish(hash);
        }

        public void Dispose()
        {
            World.Dispose();
            BodyIds.Dispose();
            Chassis.Dispose();
            Specs.Dispose();
            States.Dispose();
            Inputs.Dispose();
            Wheels.Dispose();
            WheelSpecs.Dispose();
            Contacts.Dispose();
            Telemetry.Dispose();
            Table.Dispose();
            SurfaceGrip.Dispose();
        }
    }
}
