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
        public Buf<Body> Templates;
        public Buf<Motion> MotionTemplates;
        public float DeltaTime;
        public int Workers;

        public static VehicleSim Create(World world, int cars, float deltaTime)
        {
            var sim = default(VehicleSim);
            sim.World = world;
            int c = cars < 1 ? 1 : cars;
            sim.BodyIds = Buf<int>.Exact(c);
            sim.Chassis = Buf<VehicleBody>.Exact(c);
            sim.Specs = Buf<VehicleSpec>.Exact(c);
            sim.States = Buf<VehicleState>.Exact(c);
            sim.Inputs = Buf<VehicleInput>.Exact(c);
            sim.Telemetry = Buf<VehicleTelemetry>.Exact(c);
            sim.Wheels = Buf<WheelState>.Exact(c * 4);
            sim.WheelSpecs = Buf<WheelSpec>.Exact(c * 4);
            sim.Contacts = Buf<WheelContact>.Exact(c * 4);
            sim.Table = new Buf<float>(32);
            sim.SurfaceGrip = new Buf<float>(1);
            sim.Templates = Buf<Body>.Exact(c);
            sim.MotionTemplates = Buf<Motion>.Exact(c);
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
            Templates.Add(World.Bodies[body]);
            MotionTemplates.Add(World.MotionRef(body));
            return BodyIds.Add(body);
        }

        public readonly bool IsActive(int car) => (uint)car < (uint)BodyIds.Length && World.Bodies.Ptr[BodyIds.Ptr[car]].IsAlive;

        public readonly int ActiveCount
        {
            get
            {
                int n = 0;
                for (int v = 0; v < BodyIds.Length; v++) n += World.Bodies.Ptr[BodyIds.Ptr[v]].IsAlive ? 1 : 0;
                return n;
            }
        }

        public bool Despawn(int car)
        {
            if (!IsActive(car)) return false;
            World.Remove(BodyIds.Ptr[car]);
            Clear(car);
            return true;
        }

        public bool Spawn(int car, in Pose pose, V3 linear, V3 angular)
        {
            if ((uint)car >= (uint)BodyIds.Length || IsActive(car)) return false;
            int id = BodyIds.Ptr[car];
            Body body = Templates.Ptr[car];
            body.Pose = pose;
            Motion motion = MotionTemplates.Ptr[car];
            motion.Linear = linear;
            motion.Angular = angular;
            if (!World.Revive(id, in body, in motion)) return false;
            Clear(car);
            Chassis.Ptr[car] = VehicleBody.Load(pose, World.MotionRef(id));
            return true;
        }

        void Clear(int car)
        {
            States.Ptr[car] = default;
            Inputs.Ptr[car] = default;
            Telemetry.Ptr[car] = default;
            ref readonly VehicleSpec spec = ref Specs.Ptr[car];
            for (int w = spec.FirstWheel; w < spec.FirstWheel + spec.WheelCount; w++)
            {
                Wheels.Ptr[w] = default;
                Contacts.Ptr[w] = default;
            }
        }

        public void Step()
        {
            int n = BodyIds.Length;
            World.UpdateBroadphase();
            int start = 0;
            while (start < n)
            {
                while (start < n && !World.Bodies.Ptr[BodyIds.Ptr[start]].IsAlive) Telemetry.Ptr[start++] = default;
                int end = start;
                while (end < n && World.Bodies.Ptr[BodyIds.Ptr[end]].IsAlive) end++;
                if (end > start) StepRange(start, end);
                start = end;
            }

            start = 0;
            while (start < n)
            {
                while (start < n && !World.Bodies.Ptr[BodyIds.Ptr[start]].IsAlive) start++;
                int end = start;
                while (end < n && World.Bodies.Ptr[BodyIds.Ptr[end]].IsAlive) end++;
                if (end > start) VehicleWorld.StoreMotions(in World, new ReadOnlySpan<int>(BodyIds.Ptr, n), new ReadOnlySpan<VehicleBody>(Chassis.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n), start, end);
                start = end;
            }

            VehicleWorld.Wake(ref World, new ReadOnlySpan<int>(BodyIds.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n));
            VehicleWorld.ApplyReactions(ref World, new ReadOnlySpan<VehicleSpec>(Specs.Ptr, n), new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, n), new ReadOnlySpan<WheelContact>(Contacts.Ptr, Contacts.Length));
            World.FixedDelta = DeltaTime;
            World.Step(Workers);
        }

        void StepRange(int start, int end)
        {
            int n = BodyIds.Length;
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
                start,
                end);
        }

        public readonly int StateSize => HeaderBytes + World.SnapshotSize + BodyIds.Length * (sizeof(VehicleState) + sizeof(VehicleInput)) + Wheels.Length * sizeof(WheelState);

        [SkipLocalsInit]
        public readonly int Capture(byte* dst, int capacity)
        {
            World.SnapshotLayout layout;
            World.Layout(&layout);
            int n = BodyIds.Length;
            long size = HeaderBytes + layout.Total + (long)n * (sizeof(VehicleState) + sizeof(VehicleInput)) + (long)Wheels.Length * sizeof(WheelState);
            if (size > capacity) return -1;
            int worldBytes = (int)layout.Total;
            int total = (int)size;
            var h = (VehicleSimHeader*)dst;
            new Span<byte>(dst, HeaderBytes).Clear();
            h->Magic = Magic;
            h->WorldBytes = worldBytes;
            h->Cars = n;
            h->Wheels = Wheels.Length;
            h->Tick = World.Tick;
            h->Length = total;
            byte* p = dst + HeaderBytes;
            World.CaptureRange(&layout, p, 0, worldBytes);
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
            Templates.Dispose();
            MotionTemplates.Dispose();
        }
    }
}
