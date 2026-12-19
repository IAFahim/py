using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;
using Py.Vehicles;
using Py.Vehicles.Testing;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class BandwidthBench
    {
        [Params(64, 1024)]
        public int Count;

        World w;
        int* ids;
        QBody* baseline;
        QBody* current;
        QBody* table;
        QBody* sent;
        float* accum;
        ulong* keys;
        byte* packet;
        byte* relevant;
        byte* bits;
        StateSender sender;
        StateReceiver receiver;
        BodyQuant q;
        StateView everything;
        StateView near;
        int capacity;
        int length;
        int relevantLength;
        long baseTick;
        long tick;

        ReadOnlySpan<int> Ids => new ReadOnlySpan<int>(ids, Count);

        [GlobalSetup]
        public void Setup()
        {
            q = BodyQuant.Default(1f / 60f);
            everything = StateView.All(0);
            near = StateView.Around(V3.Zero, 12f, 1200);
            w = Scenes.Pile(Count, false);
            ids = Data.Alloc<int>(Count);
            for (int i = 0; i < Count; i++) ids[i] = i + 1;
            baseline = Data.Alloc<QBody>(Count);
            current = Data.Alloc<QBody>(Count);
            table = Data.Alloc<QBody>(Count);
            sent = Data.Alloc<QBody>(Count);
            accum = Data.Alloc<float>(Count);
            keys = Data.Alloc<ulong>(Count);
            capacity = StatePacket.MaxPacketBytes(Count, in q);
            packet = Data.Alloc<byte>(capacity);
            relevant = Data.Alloc<byte>(capacity);
            bits = Data.Alloc<byte>(4096);
            for (int i = 0; i < 20; i++) w.Step();
            BodyStates.QuantiseWorldBodies(ref w, Ids, in q, new Span<QBody>(baseline, Count));
            baseTick = w.Tick;
            for (int i = 0; i < 6; i++) w.Step();
            BodyStates.QuantiseWorldBodies(ref w, Ids, in q, new Span<QBody>(current, Count));
            tick = w.Tick;
            length = StatePacket.Encode(Current, Baseline, tick, baseTick, in q, in everything, Accum, Keys, Sent, packet, capacity);
            relevantLength = StatePacket.Encode(Current, Baseline, tick, baseTick, in q, in near, Accum, Keys, Sent, relevant, capacity);
            sender = StateSender.Create(Count, 32);
            receiver = StateReceiver.Create(Count, 32);
            sender.Put(baseTick, Baseline);
            sender.Ack(baseTick);
            receiver.Put(baseTick, Baseline);
            Console.WriteLine($"// {Count} bodies: {length} B all ({(double)length / Count:F2} B per body), {relevantLength} B within 12 m and 1200 B budget");
        }

        ReadOnlySpan<QBody> Current => new ReadOnlySpan<QBody>(current, Count);

        ReadOnlySpan<QBody> Baseline => new ReadOnlySpan<QBody>(baseline, Count);

        Span<float> Accum => new Span<float>(accum, Count);

        Span<ulong> Keys => new Span<ulong>(keys, Count);

        Span<QBody> Sent => new Span<QBody>(sent, Count);

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            sender.Dispose();
            receiver.Dispose();
            Data.Free(ids);
            Data.Free(baseline);
            Data.Free(current);
            Data.Free(table);
            Data.Free(sent);
            Data.Free(accum);
            Data.Free(keys);
            Data.Free(packet);
            Data.Free(relevant);
            Data.Free(bits);
        }

        [Benchmark]
        public int Encode() => StatePacket.Encode(Current, Baseline, tick, baseTick, in q, in everything, Accum, Keys, Sent, packet, capacity);

        [Benchmark]
        public int EncodeRelevant() => StatePacket.Encode(Current, Baseline, tick, baseTick, in q, in near, Accum, Keys, Sent, relevant, capacity);

        [Benchmark]
        public int Decode() => StatePacket.Decode(packet, length, tick, Baseline, in q, new Span<QBody>(table, Count));

        [Benchmark]
        public int Prioritise() => StatePacket.Prioritise(Current, in q, in near, Accum, Keys);

        [Benchmark]
        public int PrioritiseAll() => StatePacket.Prioritise(Current, in q, in everything, Accum, Keys);

        [Benchmark]
        public long Header()
        {
            StatePacket.ReadHeader(packet, length, tick, out long t, out long b);
            return t + b + StatePacket.Unwrap((uint)tick, tick) + StatePacket.MaxPacketBytes(Count, in q) + StatePacket.MaxBodyBits(in q);
        }

        [Benchmark]
        public int SenderWrite()
        {
            sender.Ack(baseTick);
            int n = sender.Write(Current, tick, in q, in near, relevant, capacity);
            return n + sender.View(tick).Length;
        }

        [Benchmark]
        public int ReceiverReceive()
        {
            receiver.Newest = baseTick;
            int n = receiver.Receive(packet, length, in q, tick, out long t);
            return n + receiver.Table(t).Length;
        }

        [Benchmark]
        public int ChannelPut()
        {
            sender.Put(baseTick, Baseline);
            receiver.Put(baseTick, Baseline);
            return sender.View(baseTick).Length;
        }

        [Benchmark]
        public int ChannelCreate()
        {
            var s = StateSender.Create(Count, 32);
            var r = StateReceiver.Create(Count, 32);
            s.Reset();
            r.Reset();
            int n = s.Count + r.Count;
            s.Dispose();
            r.Dispose();
            return n;
        }

        [Benchmark]
        public int QuantiseWorldBodies() => BodyStates.QuantiseWorldBodies(ref w, Ids, in q, new Span<QBody>(table, Count));

        [Benchmark]
        public long Capture()
        {
            BodyStates.Capture(in w, Ids, in q, new Span<QBody>(table, Count));
            return table[Count - 1].Tick;
        }

        [Benchmark]
        public int Apply() => BodyStates.Apply(ref w, Ids, Current, tick, in q);

        [Benchmark]
        public float QuantiseOne()
        {
            Pose pose = w.Bodies[ids[0]].Pose;
            QBody b = BodyStates.Quantise(in pose, new V3(1f, 2f, 3f), new V3(0.1f, 0.2f, 0.3f), in q, tick);
            BodyStates.Dequantise(in b, in q, out Pose back, out V3 l, out V3 a);
            int largest = BodyStates.QuantiseRotation(pose.rot, q.RotationBits, out int ra, out int rb, out int rc);
            Q r = BodyStates.DequantiseRotation(largest, ra, rb, rc, q.RotationBits);
            bool same = BodyStates.Same(in b, in current[0]);
            var settings = BodyQuant.Default(1f / 60f);
            return back.pos.x + l.x + a.x + r.w + (same ? 1f : 0f) + (settings.IsValid ? 1f : 0f) + BodyStates.Pow2(-10) + StateView.All(1).Budget + StateView.Around(V3.Zero, 1f, 1).Radius;
        }

        [Benchmark]
        public long BitStream()
        {
            var bw = BitWriter.Create(bits, 4096);
            for (int i = 0; i < 256; i++)
            {
                bw.Write((uint)i, 9);
                bw.WriteBit((i & 1) != 0);
                bw.WriteGamma((uint)i);
                bw.WriteSigned(i - 128);
            }

            BitMark mark = bw.Mark();
            bw.Write(1u, 3);
            bw.Rewind(in mark);
            int n = bw.Flush();
            long sum = bw.BitCount + bw.ByteCount + BitMath.Log2((ulong)n) + BitMath.BitsFor(n) + BitMath.GammaBits((uint)n) + BitMath.UnZigZag(BitMath.ZigZag(-n));
            var br = BitReader.Create(bits, n);
            for (int i = 0; i < 256; i++)
            {
                br.Read(9, out uint v);
                br.ReadBit(out bool b);
                br.ReadGamma(out uint g);
                br.ReadSigned(out int z);
                sum += v + g + z + (b ? 1 : 0);
            }

            return sum + br.BitsLeft;
        }
    }

    [MemoryDiagnoser]
    public unsafe class QuantisedNetServerBench
    {
        [Params(16, 64)]
        public int Cars;

        VehicleNetServer server;
        byte* packet;
        byte* input;
        int capacity;

        [GlobalSetup]
        public void Setup()
        {
            const int clients = 4;
            Span<int> map = stackalloc int[clients];
            for (int c = 0; c < clients; c++) map[c] = c;
            var settings = VehicleNetSettings.Relevant(128 * 1024, NetScene.Dt, 60f, 1200);
            server = VehicleNetServer.Create(NetScene.Build(Cars), settings, map);
            capacity = server.MaxSnapshotPacket;
            packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
            input = (byte*)NativeMemory.AlignedAlloc(1024, 64);
            for (int t = 0; t < 120; t++)
            {
                for (int c = 0; c < clients; c++) server.Receive(c, input, NetBenchSetup.InputPacket(input, server.Tick, c));
                server.Step();
            }

            for (int c = 0; c < clients; c++)
            {
                server.Acked.Ptr[c] = long.MinValue;
                server.WriteSnapshot(c, packet, capacity);
                server.Acked.Ptr[c] = server.Tick;
                server.Senders.Ptr[c].Ack(server.Tick);
            }

            for (int t = 0; t < 6; t++) server.Step();
            Console.WriteLine($"// {Cars} cars: {server.WriteSnapshot(0, packet, capacity)} B quantised state packet");
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            server.Dispose();
            NativeMemory.AlignedFree(packet);
            NativeMemory.AlignedFree(input);
        }

        [Benchmark]
        public int WriteState() => server.SendTick(server.Tick) ? server.WriteSnapshot(1, packet, capacity) : -1;

        [Benchmark]
        public int ServerTick()
        {
            for (int c = 0; c < 4; c++) server.Receive(c, input, NetBenchSetup.InputPacket(input, server.Tick, c));
            server.Step();
            int n = 0;
            for (int c = 0; c < 4; c++) n += server.WriteSnapshot(c, packet, capacity);
            return n;
        }

        [Benchmark]
        public int Settings() => VehicleNetSettings.Relevant(1024, NetScene.Dt, 60f, 1200).View.Budget + server.MaxSnapshotPacket;
    }
}
