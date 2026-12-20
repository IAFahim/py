using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;
using Py.Vehicles;
using Py.Vehicles.Testing;

namespace Py.Micro
{
    static unsafe class NetBenchSetup
    {
        public const int MaxState = 64 * 1024;

        public static VehicleNetSettings Settings(int lead)
        {
            var s = VehicleNetSettings.Default(MaxState);
            s.Lead = lead;
            return s;
        }

        public static NetLinkSettings Link(int latency) => NetLinkSettings.Lossless(latency, 72 * 1024, 64);

        public static int InputPacket(byte* dst, long tick, int car)
        {
            var h = (InputPacketHeader*)dst;
            *h = default;
            h->Magic = InputPacketHeader.Value;
            h->Count = 1;
            h->Ack = tick - 1;
            h->FirstTick = tick;
            *(VehicleInput*)(dst + sizeof(InputPacketHeader)) = NetScene.Drive(car, tick, true);
            return sizeof(InputPacketHeader) + sizeof(VehicleInput);
        }
    }

    [MemoryDiagnoser]
    public unsafe class NetServerBench
    {
        const int Cars = 16;
        VehicleNetServer server;
        byte* start;
        byte* packet;
        byte* input;
        int startLength;
        int capacity;
        long t0;

        [GlobalSetup]
        public void Setup()
        {
            Span<int> map = stackalloc int[Cars];
            for (int c = 0; c < Cars; c++) map[c] = c;
            server = VehicleNetServer.Create(NetScene.Build(Cars), NetBenchSetup.Settings(8), map);
            input = (byte*)NativeMemory.AlignedAlloc(1024, 64);
            capacity = server.MaxSnapshotPacket;
            packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
            start = (byte*)NativeMemory.AlignedAlloc(NetBenchSetup.MaxState, 64);
            for (int t = 0; t < 120; t++)
            {
                Feed();
                server.Step();
            }

            t0 = server.Tick;
            startLength = server.Sim.Capture(start, NetBenchSetup.MaxState);
            Feed();
            server.Step();
            for (int c = 0; c < Cars; c++) server.Acked.Ptr[c] = t0;
        }

        void Feed()
        {
            for (int c = 0; c < Cars; c++)
            {
                int n = NetBenchSetup.InputPacket(input, server.Tick, c);
                server.Receive(c, input, n);
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            server.Dispose();
            NativeMemory.AlignedFree(start);
            NativeMemory.AlignedFree(packet);
            NativeMemory.AlignedFree(input);
        }

        [Benchmark]
        public int ServerTick16Clients()
        {
            server.Sim.Restore(start, startLength);
            Feed();
            server.Step();
            int bytes = 0;
            for (int c = 0; c < Cars; c++) bytes += server.WriteSnapshot(c, packet, capacity);
            return bytes;
        }

        [Benchmark]
        public bool RestoreAndStep()
        {
            server.Sim.Restore(start, startLength);
            return server.Step();
        }

        [Benchmark]
        public bool RestoreOnly() => server.Sim.Restore(start, startLength);

        [Benchmark(OperationsPerInvoke = Cars)]
        public int EncodeDeltaPerClient()
        {
            int bytes = 0;
            for (int c = 0; c < Cars; c++) bytes += server.WriteSnapshot(c, packet, capacity);
            return bytes;
        }

        [Benchmark(OperationsPerInvoke = Cars)]
        public int EncodeFullPerClient()
        {
            int bytes = 0;
            for (int c = 0; c < Cars; c++)
            {
                long acked = server.Acked.Ptr[c];
                server.Acked.Ptr[c] = long.MinValue;
                bytes += server.WriteSnapshot(c, packet, capacity);
                server.Acked.Ptr[c] = acked;
            }

            return bytes;
        }

        [Benchmark(OperationsPerInvoke = Cars)]
        public int ReceivePerClient()
        {
            int ok = 0;
            for (int c = 0; c < Cars; c++)
            {
                int n = NetBenchSetup.InputPacket(input, server.Tick, c);
                ok += server.Receive(c, input, n) ? 1 : 0;
            }

            return ok;
        }

        [Benchmark]
        public float InputFor() => server.InputFor(3, server.Tick).Throttle;

        [Benchmark]
        public bool Shoot()
        {
            var shot = new ShotCommand { Tick = server.Tick - 4, Fraction = 0.5f, From = new V3(-5f, 0.75f, 2f), To = new V3(200f, 0.75f, 2f), Filter = Filter.Default };
            bool hit = server.Shoot(0, in shot);
            server.Shots.Clear();
            return hit;
        }

        [Benchmark]
        public ulong SimDigest() => server.Sim.Digest();

        [Benchmark]
        public ulong CarDigest() => server.Sim.CarDigest(5);

        [Benchmark]
        public float CarPose() => server.Sim.CarPose(5).pos.z;

        [Benchmark]
        public int Capture() => server.Sim.Capture(packet, capacity);

        [Benchmark]
        public bool Read() => VehicleSim.Read(start, startLength, out _);

        [Benchmark]
        public bool ReadInputs()
        {
            VehicleInput* inputs = stackalloc VehicleInput[Cars];
            return VehicleSim.ReadInputs(start, startLength, inputs, Cars);
        }
    }

    [MemoryDiagnoser]
    public unsafe class NetClientBench
    {
        const int Cars = 16;
        const int Lead = 10;
        NetHarness harness = null!;
        byte* predicted;
        byte* delta;
        byte* packet;
        int predictedLength;
        int deltaLength;
        long newest;
        VehicleInput drive;

        [GlobalSetup]
        public void Setup()
        {
            harness = new NetHarness(Cars, 1, NetBenchSetup.Link(0), NetBenchSetup.Link(0), NetBenchSetup.Settings(Lead), steps: true);
            for (int t = 0; t < 120; t++) harness.Tick();
            ref VehicleNetClient client = ref harness.Clients[0];
            newest = client.Newest;
            if (client.Tick != newest + Lead || client.Applied != newest) throw new InvalidOperationException($"client at {client.Tick}, newest {newest}");
            predicted = (byte*)NativeMemory.AlignedAlloc(NetBenchSetup.MaxState, 64);
            predictedLength = client.Sim.Capture(predicted, NetBenchSetup.MaxState);
            harness.ReceiveAtServer();
            harness.StepServer();
            harness.Server.Acked.Ptr[0] = newest;
            delta = (byte*)NativeMemory.AlignedAlloc((nuint)harness.Server.MaxSnapshotPacket, 64);
            deltaLength = harness.Server.WriteSnapshot(0, delta, harness.Server.MaxSnapshotPacket);
            packet = (byte*)NativeMemory.AlignedAlloc(4096, 64);
            drive = NetScene.Drive(0, newest + Lead, true);
            Rollback10();
            if (client.LastResimTicks != Lead) throw new InvalidOperationException($"resimulated {client.LastResimTicks}");
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            harness.Dispose();
            NativeMemory.AlignedFree(predicted);
            NativeMemory.AlignedFree(delta);
            NativeMemory.AlignedFree(packet);
        }

        [Benchmark]
        public int Rollback10()
        {
            ref VehicleNetClient client = ref harness.Clients[0];
            client.Sim.Restore(predicted, predictedLength);
            client.Applied = newest - 1;
            client.Step(in drive, newest);
            return client.LastResimTicks;
        }

        [Benchmark]
        public bool RestorePredicted() => harness.Clients[0].Sim.Restore(predicted, predictedLength);

        [Benchmark]
        public long PredictOneTick()
        {
            ref VehicleNetClient client = ref harness.Clients[0];
            client.Sim.Restore(predicted, predictedLength);
            client.Applied = client.Newest;
            client.Step(in drive, newest + 1);
            return client.Tick;
        }

        [Benchmark]
        public bool ReceiveDelta()
        {
            ref VehicleNetClient client = ref harness.Clients[0];
            client.Newest = newest;
            return client.Receive(delta, deltaLength);
        }

        [Benchmark]
        public int WriteInput() => harness.Clients[0].WriteInput(packet, 4096);

        [Benchmark]
        public int WriteInputWithShot()
        {
            var shot = new ShotCommand { Tick = newest - 6, Fraction = 0.25f, From = new V3(-5f, 0.75f, 0f), To = new V3(50f, 0.75f, 0f), Filter = Filter.Default };
            return harness.Clients[0].WriteInput(packet, 4096, in shot, true);
        }

        [Benchmark]
        public float RemotePose()
        {
            harness.Clients[0].RemotePose(7, out Pose p);
            return p.pos.z;
        }

        [Benchmark]
        public float PoseAt()
        {
            harness.Clients[0].PoseAt(7, newest - 3, 0.5f, out Pose p);
            return p.pos.z;
        }
    }

    [MemoryDiagnoser]
    public unsafe class NetPartsBench
    {
        NetLink link;
        TickRing ring;
        byte* data;
        long tick;
        WheelSpec[] wheels = new WheelSpec[4];
        float[] table = new float[VehiclePresets.RacingTableLength];

        [GlobalSetup]
        public void Setup()
        {
            link = NetLink.Create(new NetLinkSettings { Latency = 3, Jitter = 2, Loss = 0.1f, Seed = 7u, MaxPacket = 2048, MaxInFlight = 32 });
            ring = TickRing.Create(64, 2048);
            data = (byte*)NativeMemory.AlignedAlloc(2048, 64);
            for (int i = 0; i < 2048; i++) data[i] = (byte)i;
            for (int i = 0; i < 64; i++) ring.Put(i, data, 1024);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            link.Dispose();
            ring.Dispose();
            NativeMemory.AlignedFree(data);
        }

        [Benchmark]
        public int LinkSendReceive()
        {
            tick++;
            link.Send(tick, data, 1200);
            int n = 0;
            while (link.Receive(tick, data, 2048) >= 0) n++;
            return n;
        }

        [Benchmark]
        public int LinkInFlightAndClear()
        {
            int n = link.InFlight;
            link.Clear();
            return n;
        }

        [Benchmark]
        public uint LinkNext()
        {
            uint s = 12345u;
            uint x = 0;
            for (int i = 0; i < 16; i++) x ^= NetLink.Next(ref s);
            return x;
        }

        [Benchmark]
        public void LinkCreateDispose()
        {
            var l = NetLink.Create(NetLinkSettings.Lossless(2, 1500, 16));
            l.Dispose();
        }

        [Benchmark]
        public bool RingPutGet()
        {
            long t = 64 + (tick++ & 1023);
            ring.Put(t, data, 1024);
            byte* p = ring.Get(t, out int n);
            return p != null && n == 1024 && ring.Has(t) && ring.Row(t) >= 0;
        }

        [Benchmark]
        public long RingBeginCommitForgetNewest()
        {
            long t = 64 + (tick++ & 1023);
            byte* p = ring.Begin(t);
            p[0] = 1;
            ring.Commit(t, 64);
            ring.Forget(t);
            return ring.Newest(t, 8);
        }

        [Benchmark]
        public bool RingGrowStride()
        {
            var history = TickRing.Create(64, 2048);
            for (int i = 0; i < 64; i++) history.Put(i, data, 1024);
            bool grew = history.GrowStride(3072);
            history.Dispose();
            return grew;
        }

        [Benchmark]
        public void RingCreateClearDispose()
        {
            var r = TickRing.Create(32, 1000);
            r.Clear();
            r.Dispose();
        }

        [Benchmark]
        public float RacingPresets()
        {
            VehiclePresets.WriteRacingTable(table, 0);
            VehiclePresets.WriteRacingWheels(wheels, 0);
            VehicleSpec spec = VehiclePresets.RacingCar(0, 0);
            VehicleBody body = VehiclePresets.RacingCarBody(new V3(0f, 1f, 0f), Q.Identity);
            return spec.EngineMaxTorque + body.InverseMass + table[3] + wheels[2].Radius;
        }

        [Benchmark]
        public int Settings() => VehicleNetSettings.Default(65536).History + NetLinkSettings.Lossless(3, 1500, 8).MaxPacket;

        [Benchmark]
        public int CreateSimAddCarsDispose()
        {
            World world = World.Create(32);
            int box = world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
            VehicleSim sim = VehicleSim.Create(world, 4, 1f / 60f);
            Span<float> t = stackalloc float[VehiclePresets.CarTableLength];
            VehiclePresets.WriteCarTable(t, 0);
            int start = sim.AddTable(t);
            Span<WheelSpec> w = stackalloc WheelSpec[4];
            VehiclePresets.WriteCarWheels(w, 0, true, false);
            for (int v = 0; v < 4; v++) sim.AddCar(sim.World.AddDynamic(box, new Pose(Q.Identity, new V3(v * 5f, 1f, 0f)), 1500f, Filter.Default), VehiclePresets.Car(0, start), w);
            int n = sim.CarCount + sim.StateSize;
            sim.Dispose();
            return n;
        }

        [Benchmark]
        public long CreateServerAndClientDispose()
        {
            Span<int> map = stackalloc int[2];
            map[0] = 0;
            map[1] = 1;
            var server = VehicleNetServer.Create(NetScene.Build(2), NetBenchSetup.Settings(8), map);
            var client = VehicleNetClient.Create(NetScene.Build(2), NetBenchSetup.Settings(8), 0);
            long t = server.Tick + client.Tick;
            server.Dispose();
            client.Dispose();
            return t;
        }

        [Benchmark]
        public long SimStep()
        {
            var sim = NetScene.Build(4);
            for (int i = 0; i < 10; i++) sim.Step();
            long t = sim.World.Tick;
            sim.Dispose();
            return t;
        }
    }
}
