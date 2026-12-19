using System;
using System.Runtime.InteropServices;
using Py.Vehicles;

namespace Py.Vehicles.Testing
{
    public static class NetScene
    {
        public const uint GroundLayer = 1u;
        public const uint CarLayer = 2u;
        public const float Dt = 1f / 60f;
        public const float Spacing = 10f;

        public static VehicleSim Build(int cars, bool terrain = false, bool racing = false, int workers = 1)
        {
            World world = World.Create(cars + 16);
            world.DynamicTree.Layered = true;
            var groundFilter = new Filter(GroundLayer, 0xffffffffu);
            if (terrain)
            {
                const int size = 129;
                float[] heights = new float[size * size];
                uint s = 0x1234567u;
                for (int z = 0; z < size; z++)
                {
                    for (int x = 0; x < size; x++)
                    {
                        s ^= s << 13;
                        s ^= s >> 17;
                        s ^= s << 5;
                        float wave = MathF.Sin(x * 0.7f) * MathF.Cos(z * 0.45f);
                        heights[z * size + x] = 0.1f * wave + ((s >> 8) * (1f / 16777216f) - 0.5f) * 0.1f;
                    }
                }

                int hf = world.Shapes.AddHeightfield(heights, size, size, new V3(2f, 1f, 2f));
                world.AddStatic(hf, new Pose(Q.Identity, new V3(-128f, 0f, -40f)), groundFilter);
            }
            else
            {
                int plane = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(10000f, 0.5f, 10000f), Q.Identity);
                world.AddStatic(plane, Pose.Identity, groundFilter);
            }

            int chassis = racing
                ? world.Shapes.AddBox(VehiclePresets.RacingShapeCenter, VehiclePresets.RacingSize * 0.5f, Q.Identity)
                : world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
            VehicleSim sim = VehicleSim.Create(world, cars, Dt);
            sim.Workers = workers;
            Span<float> table = stackalloc float[Math.Max(VehiclePresets.CarTableLength, VehiclePresets.RacingTableLength)];
            int tableLength = racing ? VehiclePresets.RacingTableLength : VehiclePresets.CarTableLength;
            if (racing) VehiclePresets.WriteRacingTable(table, 0);
            else VehiclePresets.WriteCarTable(table, 0);
            int tableStart = sim.AddTable(table.Slice(0, tableLength));
            Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
            for (int v = 0; v < cars; v++)
            {
                if (racing) VehiclePresets.WriteRacingWheels(wheels, 0);
                else VehiclePresets.WriteCarWheels(wheels, 0, true, false);
                for (int w = 0; w < wheels.Length; w++) wheels[w].Filter = new Filter(GroundLayer, GroundLayer);
                float height = racing ? 1.15f : 0.75f;
                if (terrain) height += 0.1f;
                V3 position = new V3(v * Spacing, height, 0f);
                int id = sim.World.AddDynamic(chassis, new Pose(Q.Identity, position), racing ? VehiclePresets.RacingMass : VehiclePresets.CarMass, new Filter(CarLayer, 0xffffffffu));
                ref Motion m = ref sim.World.MotionRef(id);
                m.CenterOfMass = new Pose(Q.Identity, racing ? VehiclePresets.RacingCenterOfMass : VehiclePresets.CarCenterOfMass);
                m.LinearDamping = 0f;
                m.AngularDamping = racing ? VehiclePresets.RacingAngularDamping : 0f;
                VehicleSpec spec = racing ? VehiclePresets.RacingCar(0, tableStart) : VehiclePresets.Car(0, tableStart);
                sim.AddCar(id, spec, wheels);
            }

            sim.World.UpdateBroadphase();
            return sim;
        }

        public static VehicleInput Drive(int car, long tick, bool steps)
        {
            float phase = tick * 0.02f + car * 1.7f;
            VehicleInput input = default;
            if (steps)
            {
                long block = (tick + car * 13) / 23;
                input.Throttle = (block & 3) == 3 ? 0.2f : 1f;
                input.Steering = (block % 5) switch { 0 => -0.25f, 1 => 0.1f, 2 => 0.25f, 3 => -0.05f, _ => 0f };
                input.Brake = (block % 7) == 6 ? 0.6f : 0f;
            }
            else
            {
                input.Throttle = 0.7f + 0.3f * MathF.Sin(phase * 0.5f);
                input.Steering = 0.12f * MathF.Sin(tick * 0.02f);
            }

            return input;
        }
    }

    public sealed unsafe class NetHarness : IDisposable
    {
        public VehicleNetServer Server;
        public readonly VehicleNetClient[] Clients;
        public readonly NetLink[] Up;
        public readonly NetLink[] Down;
        public readonly VehicleNetSettings Settings;
        public readonly int Cars;
        public readonly bool Steps;
        public long Time;
        public bool HasShot;
        public int Shooter;
        public ShotCommand Shot;
        readonly byte* packet;
        readonly int capacity;

        public NetHarness(int cars, int clients, in NetLinkSettings up, in NetLinkSettings down, in VehicleNetSettings settings, int workers = 1, bool steps = false, bool terrain = false)
        {
            Cars = cars;
            Steps = steps;
            Settings = settings;
            Span<int> map = stackalloc int[clients];
            for (int c = 0; c < clients; c++) map[c] = c;
            Server = VehicleNetServer.Create(NetScene.Build(cars, terrain, false, workers), settings, map);
            Clients = new VehicleNetClient[clients];
            Up = new NetLink[clients];
            Down = new NetLink[clients];
            for (int c = 0; c < clients; c++)
            {
                Clients[c] = VehicleNetClient.Create(NetScene.Build(cars, terrain, false, workers), settings, c);
                NetLinkSettings u = up;
                NetLinkSettings d = down;
                u.Seed = up.Seed + (uint)c * 7919u;
                d.Seed = down.Seed + (uint)c * 104729u;
                Up[c] = NetLink.Create(u);
                Down[c] = NetLink.Create(d);
            }

            capacity = Math.Max(Server.MaxSnapshotPacket, Clients.Length > 0 ? Clients[0].MaxInputPacket : 0);
            packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        }

        public long ServerTick => Server.Tick;

        public void ReceiveAtServer()
        {
            for (int c = 0; c < Clients.Length; c++)
            {
                int n;
                while ((n = Up[c].Receive(Time, packet, capacity)) >= 0) Server.Receive(c, packet, n);
            }
        }

        public void StepServer()
        {
            for (int v = Clients.Length; v < Cars; v++) Server.Sim.Inputs.Ptr[v] = NetScene.Drive(v, Server.Tick, Steps);
            Server.Step();
        }

        public void SendSnapshots()
        {
            if (Server.Tick % Settings.SendInterval != 0) return;
            for (int c = 0; c < Clients.Length; c++)
            {
                int n = Server.WriteSnapshot(c, packet, capacity);
                if (n > 0) Down[c].Send(Time, packet, n);
            }
        }

        public void StepClient(int c)
        {
            ref VehicleNetClient client = ref Clients[c];
            int n;
            while ((n = Down[c].Receive(Time, packet, capacity)) >= 0) client.Receive(packet, n);
            client.Step(NetScene.Drive(c, Server.Tick + Settings.Lead - 1, Steps), Server.Tick);
            bool shoot = HasShot && Shooter == c;
            n = client.WriteInput(packet, capacity, in Shot, shoot);
            if (shoot) HasShot = false;
            if (n > 0) Up[c].Send(Time, packet, n);
        }

        public void ReceiveAtClient(int c)
        {
            int n;
            while ((n = Down[c].Receive(Time, packet, capacity)) >= 0) Clients[c].Receive(packet, n);
        }

        public int SendInput(int c)
        {
            bool shoot = HasShot && Shooter == c;
            int n = Clients[c].WriteInput(packet, capacity, in Shot, shoot);
            if (shoot) HasShot = false;
            if (n > 0) Up[c].Send(Time, packet, n);
            return n;
        }

        public int StepClientAdaptive(int c)
        {
            ReceiveAtClient(c);
            int ticks = Clients[c].Step(NetScene.Drive(c, Clients[c].Tick, Steps));
            SendInput(c);
            return ticks;
        }

        public void TickAdaptive()
        {
            ReceiveAtServer();
            StepServer();
            SendSnapshots();
            for (int c = 0; c < Clients.Length; c++) StepClientAdaptive(c);
            Time++;
        }

        public void Tick()
        {
            ReceiveAtServer();
            StepServer();
            SendSnapshots();
            for (int c = 0; c < Clients.Length; c++) StepClient(c);
            Time++;
        }

        public void Dispose()
        {
            Server.Dispose();
            for (int c = 0; c < Clients.Length; c++)
            {
                Clients[c].Dispose();
                Up[c].Dispose();
                Down[c].Dispose();
            }

            NativeMemory.AlignedFree(packet);
        }
    }
}
