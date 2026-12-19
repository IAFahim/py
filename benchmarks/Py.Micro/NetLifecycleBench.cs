using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;
using Py.Vehicles;
using Py.Vehicles.Testing;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class EntityPacketBench
    {
        const int K = 8;

        [Params(64, 1024)]
        public int Count;

        QBody* baseline;
        QBody* current;
        QBody* table;
        QBody* sent;
        NetEntity* entities;
        NetEntity* baseEntities;
        NetEntity* tableEntities;
        NetEntity* sentEntities;
        int* extras;
        int* baseExtras;
        int* tableExtras;
        int* sentExtras;
        float* accum;
        ulong* keys;
        byte* packet;
        byte* join;
        EntitySender sender;
        EntityReceiver receiver;
        BodyQuant q;
        StateView near;
        NetSync sync;
        int capacity;
        int length;
        long baseTick;
        long tick;

        [GlobalSetup]
        public void Setup()
        {
            q = BodyQuant.Default(1f / 60f);
            near = StateView.Around(V3.Zero, 40f, 0);
            near.Self = 0;
            sync = new NetSync { Has = 3, Echo = 77, Hold = 1, Depth = 2 };
            baseline = Data.Alloc<QBody>(Count);
            current = Data.Alloc<QBody>(Count);
            table = Data.Alloc<QBody>(Count);
            sent = Data.Alloc<QBody>(Count);
            entities = Data.Alloc<NetEntity>(Count);
            baseEntities = Data.Alloc<NetEntity>(Count);
            tableEntities = Data.Alloc<NetEntity>(Count);
            sentEntities = Data.Alloc<NetEntity>(Count);
            extras = Data.Alloc<int>(Count * K);
            baseExtras = Data.Alloc<int>(Count * K);
            tableExtras = Data.Alloc<int>(Count * K);
            sentExtras = Data.Alloc<int>(Count * K);
            accum = Data.Alloc<float>(Count);
            keys = Data.Alloc<ulong>(Count);
            capacity = StatePacket.MaxEntityPacketBytes(Count, in q, K);
            packet = Data.Alloc<byte>(capacity);
            join = Data.Alloc<byte>(capacity);
            ulong s = 0x1234ul;
            baseTick = 100;
            tick = 106;
            float side = MathF.Sqrt(Count) * 6f;
            for (int i = 0; i < Count; i++)
            {
                var pos = new V3(Data.Next(ref s) * side, 1f, Data.Next(ref s) * side);
                var vel = Data.Vector(ref s, 10f);
                Q rot = Data.Rotation(ref s);
                baseline[i] = BodyStates.Quantise(new Pose(rot, pos), vel, default, in q, baseTick);
                current[i] = BodyStates.Quantise(new Pose(rot, pos + vel * 0.1f), vel, default, in q, tick);
                baseEntities[i] = new NetEntity { Prefab = i % 3, User = (uint)i, Generation = 1 };
                entities[i] = baseEntities[i];
                if (i % 16 == 5) entities[i].Generation = 2;
                if (i % 16 == 9) current[i] = default;
                for (int j = 0; j < K; j++)
                {
                    baseExtras[i * K + j] = (int)(Data.Next(ref s) * 1000f);
                    extras[i * K + j] = baseExtras[i * K + j] + (j < 3 ? (int)(Data.Next(ref s) * 20f) : 0);
                }
            }

            sender = EntitySender.Create(Count, 32, K);
            receiver = EntityReceiver.Create(Count, 32, K);
            sender.Write(Baseline, BaseEntities, BaseExtras, baseTick, in q, in near, in sync, join, capacity);
            receiver.Receive(join, sender.Write(Baseline, BaseEntities, BaseExtras, baseTick + 1, in q, in near, in sync, join, capacity), in q, baseTick, out _, out _);
            sender.Ack(baseTick + 1);
            length = StatePacket.EncodeEntities(Current, Entities, Extras, Baseline, BaseEntities, BaseExtras, tick, baseTick, K, in q, in near, in sync, Accum, Keys, new Span<QBody>(sent, Count), new Span<NetEntity>(sentEntities, Count), new Span<int>(sentExtras, Count * K), packet, capacity);
            int full = StatePacket.EncodeEntities(Current, Entities, Extras, default, default, default, tick, long.MinValue, K, in q, in near, in sync, Accum, Keys, new Span<QBody>(sent, Count), new Span<NetEntity>(sentEntities, Count), new Span<int>(sentExtras, Count * K), join, capacity);
            Console.WriteLine($"// {Count} bodies within 40 m: {length} B delta entity packet, {full} B join");
        }

        ReadOnlySpan<QBody> Current => new ReadOnlySpan<QBody>(current, Count);

        ReadOnlySpan<QBody> Baseline => new ReadOnlySpan<QBody>(baseline, Count);

        ReadOnlySpan<NetEntity> Entities => new ReadOnlySpan<NetEntity>(entities, Count);

        ReadOnlySpan<NetEntity> BaseEntities => new ReadOnlySpan<NetEntity>(baseEntities, Count);

        ReadOnlySpan<int> Extras => new ReadOnlySpan<int>(extras, Count * K);

        ReadOnlySpan<int> BaseExtras => new ReadOnlySpan<int>(baseExtras, Count * K);

        Span<float> Accum => new Span<float>(accum, Count);

        Span<ulong> Keys => new Span<ulong>(keys, Count);

        [GlobalCleanup]
        public void Cleanup()
        {
            sender.Dispose();
            receiver.Dispose();
            Data.Free(baseline);
            Data.Free(current);
            Data.Free(table);
            Data.Free(sent);
            Data.Free(entities);
            Data.Free(baseEntities);
            Data.Free(tableEntities);
            Data.Free(sentEntities);
            Data.Free(extras);
            Data.Free(baseExtras);
            Data.Free(tableExtras);
            Data.Free(sentExtras);
            Data.Free(accum);
            Data.Free(keys);
            Data.Free(packet);
            Data.Free(join);
        }

        [Benchmark]
        public int EncodeEntities() => StatePacket.EncodeEntities(Current, Entities, Extras, Baseline, BaseEntities, BaseExtras, tick, baseTick, K, in q, in near, in sync, Accum, Keys, new Span<QBody>(sent, Count), new Span<NetEntity>(sentEntities, Count), new Span<int>(sentExtras, Count * K), packet, capacity);

        [Benchmark]
        public int EncodeEntitiesJoin() => StatePacket.EncodeEntities(Current, Entities, Extras, default, default, default, tick, long.MinValue, K, in q, in near, in sync, Accum, Keys, new Span<QBody>(sent, Count), new Span<NetEntity>(sentEntities, Count), new Span<int>(sentExtras, Count * K), join, capacity);

        [Benchmark]
        public int DecodeEntities() => StatePacket.DecodeEntities(packet, length, tick, Baseline, BaseEntities, BaseExtras, K, in q, new Span<QBody>(table, Count), new Span<NetEntity>(tableEntities, Count), new Span<int>(tableExtras, Count * K), out _);

        [Benchmark]
        public int PrioritiseEntities() => StatePacket.PrioritiseEntities(Current, Baseline, in q, in near, Accum, Keys);

        [Benchmark]
        public long EntityHeader()
        {
            StatePacket.ReadEntityHeader(packet, length, tick, out long t, out long b, out NetSync s);
            return t + b + s.Depth + StatePacket.MaxEntityPacketBytes(Count, in q, K) + StatePacket.MaxEntityBits(in q, K);
        }

        [Benchmark]
        public int SenderWrite()
        {
            sender.Ack(baseTick + 1);
            int n = sender.Write(Current, Entities, Extras, tick, in q, in near, in sync, packet, capacity);
            return n + sender.View(tick).Length + sender.EntitiesAt(tick).Length + sender.ExtrasAt(tick).Length + (sender.Has(tick) ? 1 : 0);
        }

        [Benchmark]
        public int ReceiverReceive()
        {
            sender.Ack(baseTick + 1);
            int n = sender.Write(Current, Entities, Extras, tick, in q, in near, in sync, packet, capacity);
            receiver.Newest = baseTick + 1;
            int r = receiver.Receive(packet, n, in q, tick, out long t, out NetSync s);
            return r + receiver.Table(t).Length + receiver.EntitiesAt(t).Length + receiver.ExtrasAt(t).Length + s.Hold + (receiver.Has(t) ? 1 : 0);
        }

        [Benchmark]
        public int ChannelCreate()
        {
            var s = EntitySender.Create(Count, 32, K);
            var r = EntityReceiver.Create(Count, 32, K);
            s.Reset();
            r.Reset();
            int n = s.Count + r.Count;
            s.Dispose();
            r.Dispose();
            return n;
        }
    }

    [MemoryDiagnoser]
    public unsafe class NetClockBench
    {
        NetClock clock;
        NetEcho echo;
        NetSync sync;
        long server;

        [GlobalSetup]
        public void Setup()
        {
            clock = NetClock.Create(NetClockSettings.Default(8));
            echo = NetEcho.Create();
            server = 1000;
            for (int i = 0; i < 200; i++) Frame();
        }

        long Frame()
        {
            server++;
            echo.OnInput(clock.Stamp - 7, server);
            echo.OnConsume(server + 2, server);
            sync = echo.Report(server + 1);
            clock.OnState(server - 5, in sync);
            return clock.Advance(server + 6);
        }

        [Benchmark]
        public long OneFrame() => Frame();

        [Benchmark]
        public void OnState() => clock.OnState(server - 5, in sync);

        [Benchmark]
        public int Advance()
        {
            clock.Local--;
            return clock.Advance(clock.Target - 1);
        }

        [Benchmark]
        public long Properties() => clock.Target + clock.ServerNow + clock.WindowMin + clock.HalfRtt + clock.Margin + clock.Stamp;

        [Benchmark]
        public int Echo()
        {
            echo.OnInput(clock.Stamp, server);
            echo.OnConsume(server + 3, server);
            return echo.Report(server + 1).Depth;
        }

        [Benchmark]
        public int Create()
        {
            var c = NetClock.Create(NetClockSettings.Default(6));
            var e = NetEcho.Create();
            return c.Settings.Window + e.DepthMin;
        }
    }

    [MemoryDiagnoser]
    public unsafe class ProductionNetBench
    {
        const int Cars = 16;
        NetHarness harness = null!;
        byte* packet;
        byte* input;
        int* extras;
        VehicleInput* inputs;
        int inputLength;
        int capacity;
        VehicleInput drive;
        Pose spawn;

        [GlobalSetup]
        public void Setup()
        {
            var settings = VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 60f, 0);
            settings.Lead = 8;
            var link = NetLinkSettings.Lossless(4, 140 * 1024, 128);
            harness = new NetHarness(Cars, 4, link, link, settings, steps: true);
            for (int t = 0; t < 240; t++) harness.TickAdaptive();
            capacity = harness.Server.MaxSnapshotPacket;
            packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
            input = (byte*)NativeMemory.AlignedAlloc(1024, 64);
            extras = Data.Alloc<int>(Cars * VehicleNetState.ExtraCount);
            inputs = Data.Alloc<VehicleInput>(VehicleInputs.MaxCount);
            for (int i = 0; i < 8; i++) inputs[i] = VehicleInputs.Quantise(NetScene.Drive(0, i * 9, true));
            inputLength = harness.Clients[0].WriteInput(input, 1024);
            drive = NetScene.Drive(0, 300, true);
            spawn = new Pose(Q.Identity, new V3(40f, 1f, 30f));
            Console.WriteLine($"// production: {harness.Server.WriteSnapshot(0, packet, capacity)} B entity packet, {inputLength} B input packet");
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            harness.Dispose();
            NativeMemory.AlignedFree(packet);
            NativeMemory.AlignedFree(input);
            Data.Free(extras);
            Data.Free(inputs);
        }

        [Benchmark]
        public void HarnessTick() => harness.TickAdaptive();

        [Benchmark(OperationsPerInvoke = 4)]
        public int WriteEntitySnapshotPerClient()
        {
            int n = 0;
            for (int c = 0; c < 4; c++) n += harness.Server.WriteSnapshot(c, packet, capacity);
            return n;
        }

        [Benchmark]
        public bool ReceiveCompactInput() => harness.Server.Receive(0, input, inputLength);

        [Benchmark]
        public int WriteCompactInput() => harness.Clients[0].WriteInput(input, 1024);

        [Benchmark]
        public int ClientStepAdaptive()
        {
            ref VehicleNetClient client = ref harness.Clients[1];
            return client.Step(in drive);
        }

        [Benchmark]
        public bool SpawnDespawnCar()
        {
            bool a = harness.Server.DespawnCar(Cars - 1);
            bool b = harness.Server.SpawnCar(Cars - 1, in spawn, default, 7u);
            return a & b & harness.Server.Sim.IsActive(Cars - 1) & harness.Server.Sim.ActiveCount == Cars;
        }

        [Benchmark]
        public bool SimSpawnDespawn()
        {
            ref VehicleSim sim = ref harness.Server.Sim;
            bool a = sim.Despawn(Cars - 2);
            bool free = sim.World.IsFree(sim.BodyIds.Ptr[Cars - 2]);
            bool b = sim.Spawn(Cars - 2, in spawn, new V3(0f, 0f, 3f), default);
            return a & b & free;
        }

        [Benchmark]
        public bool WorldRevive()
        {
            ref VehicleSim sim = ref harness.Server.Sim;
            int id = sim.BodyIds.Ptr[Cars - 3];
            Body body = sim.World.Bodies[id];
            Motion motion = sim.World.MotionRef(id);
            sim.World.Remove(id);
            return sim.World.Revive(id, in body, in motion);
        }

        [Benchmark]
        public int QuantiseRemoteState() => VehicleNetState.Quantise(ref harness.Server.Sim, new Span<int>(extras, Cars * VehicleNetState.ExtraCount), false);

        [Benchmark]
        public int ApplyRemoteState()
        {
            ref VehicleNetClient client = ref harness.Clients[0];
            long t = client.Newest;
            return VehicleNetState.Apply(ref client.Sim, client.Entities.ExtrasAt(t), client.Entities.Table(t), t, client.Car);
        }

        [Benchmark]
        public int InputCodec()
        {
            int n = VehicleInputs.Write(packet, capacity, 99, 1000, 1010, new ReadOnlySpan<VehicleInput>(inputs, 8), default, false);
            return VehicleInputs.Read(packet, n, 1005, out _, new Span<VehicleInput>(inputs + 16, 16), out _) + VehicleInputs.MaxPacketBytes(8);
        }

        [Benchmark]
        public float InputQuantise()
        {
            VehicleInput q = VehicleInputs.Quantise(in drive);
            VehicleInputs.Pack(in q, out int s, out int t, out int b, out int h, out int f);
            return VehicleInputs.Unpack(s, t, b, h, f).Throttle + q.Steering;
        }

        [Benchmark]
        public int Settings()
        {
            var s = VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 60f, 0);
            return s.ExtraCount + s.Clock.Window;
        }
    }
}
