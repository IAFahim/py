using System;

namespace Py.Vehicles
{
    public unsafe struct VehicleNetServer : IDisposable
    {
        public VehicleSim Sim;
        public VehicleNetSettings Settings;
        public TickRing Snapshots;
        public PoseHistory Lag;
        public Buf<int> ClientCars;
        public Buf<long> Acked;
        public Buf<VehicleInput> InputRing;
        public Buf<long> InputTicks;
        public Buf<long> NewestTick;
        public Buf<VehicleInput> NewestInput;
        public Buf<VehicleInput> LastUsed;
        public Buf<ShotResult> Shots;
        public long LateInputs;
        public long SnapshotsSent;
        public long DeltaBytes;
        public long FullBytes;
        public Buf<QBody> Authority;
        public Buf<StateSender> Senders;
        public long StatePackets;
        public long StateBytes;
        public long JoinPackets;

        public static VehicleNetServer Create(VehicleSim sim, in VehicleNetSettings settings, ReadOnlySpan<int> clientCars)
        {
            var s = default(VehicleNetServer);
            s.Sim = sim;
            s.Settings = settings;
            s.Settings.History = settings.History < 2 ? 2 : settings.History;
            int h = s.Settings.History;
            int clients = clientCars.Length;
            s.Snapshots = TickRing.Create(h, settings.MaxStateBytes);
            s.Lag = PoseHistory.Create(s.Settings.MaxRewind + 2 > h ? s.Settings.MaxRewind + 2 : h, sim.CarCount);
            for (int v = 0; v < sim.CarCount; v++) s.Lag.Track(sim.BodyIds.Ptr[v]);
            s.ClientCars = new Buf<int>(clients);
            s.Acked = new Buf<long>(clients);
            s.NewestTick = new Buf<long>(clients);
            s.NewestInput = new Buf<VehicleInput>(clients);
            s.LastUsed = new Buf<VehicleInput>(clients);
            s.InputRing = new Buf<VehicleInput>(clients * h);
            s.InputRing.Resize(clients * h);
            s.InputTicks = new Buf<long>(clients * h);
            s.InputTicks.Resize(clients * h);
            for (int i = 0; i < clients * h; i++) s.InputTicks.Ptr[i] = long.MinValue;
            for (int c = 0; c < clients; c++)
            {
                s.ClientCars.Add(clientCars[c]);
                s.Acked.Add(long.MinValue);
                s.NewestTick.Add(long.MinValue);
                s.NewestInput.Add(default);
                s.LastUsed.Add(default);
            }

            s.Shots = new Buf<ShotResult>(clients * 4 + 4);
            if (s.Settings.Quantised)
            {
                int cars = sim.CarCount;
                s.Authority = new Buf<QBody>(cars > 0 ? cars : 1);
                s.Authority.Resize(cars);
                s.Senders = new Buf<StateSender>(clients > 0 ? clients : 1);
                for (int c = 0; c < clients; c++) s.Senders.Add(StateSender.Create(cars, h));
                s.Quantise();
            }

            s.Record();
            return s;
        }

        public readonly long Tick => Sim.World.Tick;

        public readonly int ClientCount => ClientCars.Length;

        public readonly bool SendTick(long tick) => Settings.SendInterval <= 1 || tick % Settings.SendInterval == 0;

        int Quantise() => BodyStates.QuantiseWorldBodies(ref Sim.World, new ReadOnlySpan<int>(Sim.BodyIds.Ptr, Sim.CarCount), in Settings.Quant, new Span<QBody>(Authority.Ptr, Authority.Length));

        bool Record()
        {
            long t = Sim.World.Tick;
            int n = Sim.Capture(Snapshots.Begin(t), Snapshots.Stride);
            if (n < 0) return false;
            Snapshots.Commit(t, n);
            Lag.Record(in Sim.World);
            return true;
        }

        public bool Receive(int client, byte* packet, int length)
        {
            if ((uint)client >= (uint)ClientCars.Length || length < sizeof(InputPacketHeader)) return false;
            var h = (InputPacketHeader*)packet;
            if (h->Magic != InputPacketHeader.Value || h->Count < 0 || h->Count > Settings.History || length != sizeof(InputPacketHeader) + h->Count * sizeof(VehicleInput)) return false;
            long now = Tick;
            if (h->Ack <= now && h->Ack > Acked.Ptr[client])
            {
                Acked.Ptr[client] = h->Ack;
                if (Settings.Quantised) Senders.Ptr[client].Ack(h->Ack);
            }
            var inputs = (VehicleInput*)(packet + sizeof(InputPacketHeader));
            int h2 = Settings.History;
            for (int i = 0; i < h->Count; i++)
            {
                long tick = h->FirstTick + i;
                if (tick <= now - h2 || tick > now + h2) continue;
                int row = client * h2 + Row(tick, h2);
                InputRing.Ptr[row] = inputs[i];
                InputTicks.Ptr[row] = tick;
                if (tick > NewestTick.Ptr[client])
                {
                    NewestTick.Ptr[client] = tick;
                    NewestInput.Ptr[client] = inputs[i];
                }
            }

            if (h->HasShot != 0) Shoot(client, in h->Shot);
            return true;
        }

        static int Row(long tick, int capacity)
        {
            long r = tick % capacity;
            return (int)(r < 0 ? r + capacity : r);
        }

        public bool Shoot(int client, in ShotCommand shot)
        {
            var result = new ShotResult { Client = client, ServerTick = Tick, Shot = shot, Hit = new RayHit { Fraction = 1f, Position = shot.To, Body = -1 } };
            long now = Tick;
            bool ok = shot.Tick <= now && now - shot.Tick <= Settings.MaxRewind && shot.Fraction >= 0f && shot.Fraction < 1f && Lag.CanQuery(shot.Tick, shot.Fraction);
            if (ok)
            {
                int ignore = (uint)client < (uint)ClientCars.Length ? Sim.BodyIds.Ptr[ClientCars.Ptr[client]] : -1;
                var input = new RayInput(shot.From, shot.To, shot.Filter, ignore);
                Lag.CastRay(in Sim.World, shot.Tick, shot.Fraction, in input, out result.Hit);
                if (result.Hit.Fraction >= 1f) result.Hit.Body = -1;
                result.Accepted = 1;
            }

            Shots.Add(result);
            return ok && result.Hit.Body >= 0;
        }

        public VehicleInput InputFor(int client, long tick)
        {
            int h = Settings.History;
            int row = client * h + Row(tick, h);
            if (InputTicks.Ptr[row] == tick) return InputRing.Ptr[row];
            LateInputs++;
            long newest = NewestTick.Ptr[client];
            if (newest != long.MinValue && newest < tick) return NewestInput.Ptr[client];
            return LastUsed.Ptr[client];
        }

        public bool Step()
        {
            long t = Tick;
            for (int c = 0; c < ClientCars.Length; c++)
            {
                VehicleInput input = InputFor(c, t);
                LastUsed.Ptr[c] = input;
                Sim.Inputs.Ptr[ClientCars.Ptr[c]] = input;
            }

            Sim.Step();
            if (Settings.Quantised && SendTick(Tick)) Quantise();
            return Record();
        }

        public readonly int MaxSnapshotPacket
        {
            get
            {
                int full = sizeof(SnapshotPacketHeader) + SnapshotDelta.MaxEncodedSize(Snapshots.Stride);
                int state = Settings.Quantised ? StatePacket.MaxPacketBytes(Sim.CarCount, in Settings.Quant) : 0;
                return full > state ? full : state;
            }
        }

        public int WriteSnapshot(int client, byte* dst, int capacity)
        {
            long t = Tick;
            byte* current = Snapshots.Get(t, out int length);
            if (current == null || (uint)client >= (uint)ClientCars.Length) return -1;
            if (Settings.Quantised)
            {
                if (!SendTick(t)) return -1;
                if (Acked.Ptr[client] != long.MinValue) return WriteState(client, t, length, dst, capacity);
            }

            if (capacity < sizeof(SnapshotPacketHeader) + SnapshotDelta.MaxEncodedSize(length)) return -1;
            long b = Acked.Ptr[client];
            int baseLength = 0;
            byte* baseline = null;
            if (b != long.MinValue && b < t && t - b < Settings.History) baseline = Snapshots.Get(b, out baseLength);
            if (baseline == null)
            {
                b = long.MinValue;
                baseLength = 0;
            }

            int n = SnapshotDelta.Encode(baseline, baseLength, current, length, dst + sizeof(SnapshotPacketHeader));
            if (n < 0) return -1;
            var h = (SnapshotPacketHeader*)dst;
            h->Magic = SnapshotPacketHeader.Value;
            h->Length = n;
            h->Tick = t;
            h->Baseline = b;
            SnapshotsSent++;
            DeltaBytes += sizeof(SnapshotPacketHeader) + n;
            FullBytes += length;
            if (Settings.Quantised)
            {
                Senders.Ptr[client].Put(t, new ReadOnlySpan<QBody>(Authority.Ptr, Authority.Length));
                JoinPackets++;
            }

            return sizeof(SnapshotPacketHeader) + n;
        }

        int WriteState(int client, long t, int length, byte* dst, int capacity)
        {
            StateView view = Settings.View;
            view.Self = ClientCars.Ptr[client];
            int n = Senders.Ptr[client].Write(new ReadOnlySpan<QBody>(Authority.Ptr, Authority.Length), t, in Settings.Quant, in view, dst, capacity);
            if (n < 0) return -1;
            SnapshotsSent++;
            StatePackets++;
            StateBytes += n;
            DeltaBytes += n;
            FullBytes += length;
            return n;
        }

        public void Dispose()
        {
            Sim.Dispose();
            Snapshots.Dispose();
            Lag.Dispose();
            ClientCars.Dispose();
            Acked.Dispose();
            InputRing.Dispose();
            InputTicks.Dispose();
            NewestTick.Dispose();
            NewestInput.Dispose();
            LastUsed.Dispose();
            Shots.Dispose();
            Authority.Dispose();
            for (int c = 0; c < Senders.Length; c++) Senders.Ptr[c].Dispose();
            Senders.Dispose();
        }
    }
}
