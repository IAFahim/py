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
        public Buf<NetEntity> Entities;
        public Buf<int> Extras;
        public Buf<EntitySender> EntitySenders;
        public Buf<NetEcho> Echoes;
        public Buf<int> InputDepth;
        public long EntityPackets;
        public long EntityBytes;
        public long JoinBytes;
        public long InputBytes;
        public long Spawns;
        public long Despawns;

        public static VehicleNetServer Create(VehicleSim sim, in VehicleNetSettings settings, ReadOnlySpan<int> clientCars)
        {
            var s = default(VehicleNetServer);
            s.Sim = sim;
            s.Settings = settings;
            s.Settings.History = settings.History < 2 ? 2 : settings.History;
            if (s.Settings.Lifecycle) s.Settings.Quantised = true;
            int h = s.Settings.History;
            int clients = clientCars.Length;
            if (!s.Settings.Lifecycle) s.Snapshots = TickRing.Create(h, settings.MaxStateBytes);
            s.Lag = PoseHistory.Create(s.Settings.MaxRewind + 2 > h ? s.Settings.MaxRewind + 2 : h, sim.CarCount, true);
            for (int v = 0; v < sim.CarCount; v++)
            {
                int body = sim.BodyIds.Ptr[v];
                s.Lag.Track(body);
                s.Lag.SetGeneration(body, sim.IsActive(v) ? 1 : 0);
            }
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
                if (s.Settings.Lifecycle)
                {
                    int k = s.Settings.ExtraCount;
                    s.Entities = new Buf<NetEntity>(cars > 0 ? cars : 1);
                    for (int v = 0; v < cars; v++) s.Entities.Add(new NetEntity { User = (uint)v, Generation = sim.IsActive(v) ? 1 : 0 });
                    s.Extras = new Buf<int>(cars * k > 0 ? cars * k : 1);
                    s.Extras.Resize(cars * k);
                    s.EntitySenders = new Buf<EntitySender>(clients > 0 ? clients : 1);
                    for (int c = 0; c < clients; c++) s.EntitySenders.Add(EntitySender.Create(cars, h, k));
                }

                else
                {
                    s.Senders = new Buf<StateSender>(clients > 0 ? clients : 1);
                    for (int c = 0; c < clients; c++) s.Senders.Add(StateSender.Create(cars, h));
                }

                s.Quantise();
            }

            s.Echoes = new Buf<NetEcho>(clients > 0 ? clients : 1);
            s.InputDepth = new Buf<int>(clients > 0 ? clients : 1);
            for (int c = 0; c < clients; c++)
            {
                s.Echoes.Add(NetEcho.Create());
                s.InputDepth.Add(0);
            }

            s.Record();
            return s;
        }

        public readonly long Tick => Sim.World.Tick;

        public readonly int ClientCount => ClientCars.Length;

        public readonly bool SendTick(long tick) => Settings.SendInterval <= 1 || tick % Settings.SendInterval == 0;

        int Quantise()
        {
            int n = BodyStates.QuantiseWorldBodies(ref Sim.World, new ReadOnlySpan<int>(Sim.BodyIds.Ptr, Sim.CarCount), in Settings.Quant, new Span<QBody>(Authority.Ptr, Authority.Length));
            if (Settings.ExtraCount > 0) VehicleNetState.Quantise(ref Sim, new Span<int>(Extras.Ptr, Extras.Length), true);
            return n;
        }

        public bool SpawnCar(int car, in Pose pose, V3 linear, uint user)
        {
            if (!Sim.Spawn(car, in pose, linear, default)) return false;
            Spawns++;
            if (Settings.Lifecycle)
            {
                ref NetEntity e = ref Entities.Ptr[car];
                e.Generation++;
                e.User = user;
            }
            Lag.SetGeneration(Sim.BodyIds.Ptr[car], Settings.Lifecycle ? Entities.Ptr[car].Generation : (int)Spawns + 1);

            return true;
        }

        public bool DespawnCar(int car)
        {
            if (!Sim.Despawn(car)) return false;
            Despawns++;
            if (Settings.Lifecycle)
            {
                for (int client = 0; client < ClientCars.Length; client++)
                {
                    if (ClientCars.Ptr[client] != car) continue;
                    new Span<long>(InputTicks.Ptr + client * Settings.History, Settings.History).Fill(long.MinValue);
                    NewestTick.Ptr[client] = long.MinValue;
                    NewestInput.Ptr[client] = default;
                    LastUsed.Ptr[client] = default;
                    Echoes.Ptr[client] = NetEcho.Create();
                    InputDepth.Ptr[client] = 0;
                }
            }
            return true;
        }

        bool Record()
        {
            long t = Sim.World.Tick;
            if (Settings.Lifecycle)
            {
                Lag.Record(in Sim.World);
                return true;
            }

            int n = Sim.Capture(Snapshots.Begin(t), Snapshots.Stride);
            if (n < 0) return false;
            Snapshots.Commit(t, n);
            Lag.Record(in Sim.World);
            return true;
        }

        public bool Receive(int client, byte* packet, int length)
        {
            if (Settings.CompactInputs && (uint)client < (uint)ClientCars.Length && length > 0 && packet[0] == VehicleInputs.Tag) return ReceiveCompact(client, packet, length);
            if ((uint)client >= (uint)ClientCars.Length || length < sizeof(InputPacketHeader)) return false;
            var h = (InputPacketHeader*)packet;
            if (h->Magic != InputPacketHeader.Value || h->Count < 0 || h->Count > Settings.History || length != sizeof(InputPacketHeader) + h->Count * sizeof(VehicleInput)) return false;
            if (!AcceptInputs(client, h->Ack)) return false;
            StoreInputs(client, h->FirstTick, (VehicleInput*)(packet + sizeof(InputPacketHeader)), h->Count);
            if (h->HasShot != 0) Shoot(client, in h->Shot);
            return true;
        }

        bool ReceiveCompact(int client, byte* packet, int length)
        {
            VehicleInput* inputs = stackalloc VehicleInput[VehicleInputs.MaxCount];
            long now = Tick;
            if (VehicleInputs.Read(packet, length, now, out VehicleInputHeader h, new Span<VehicleInput>(inputs, VehicleInputs.MaxCount), out ShotCommand shot) < 0) return false;
            if (!AcceptInputs(client, h.Ack)) return false;
            InputBytes += length;
            Echoes.Ptr[client].OnInput(h.Stamp, now + 1);
            StoreInputs(client, h.Last - h.Count + 1, inputs, h.Count);
            if (h.HasShot != 0) Shoot(client, in shot);
            return true;
        }

        bool AcceptInputs(int client, long ack)
        {
            if (Settings.Lifecycle)
            {
                int car = ClientCars.Ptr[client];
                if (!Sim.IsActive(car)) return false;
                int generation = Entities.Ptr[car].Generation;
                if (generation > 1)
                {
                    ref var sender = ref EntitySenders.Ptr[client];
                    var entities = sender.EntitiesAt(ack);
                    if (entities.IsEmpty || entities[car].Generation != generation || sender.View(ack)[car].Valid == 0) return false;
                }
            }
            if (ack <= Tick && ack > Acked.Ptr[client])
            {
                Acked.Ptr[client] = ack;
                if (Settings.Lifecycle) EntitySenders.Ptr[client].Ack(ack);
                else if (Settings.Quantised) Senders.Ptr[client].Ack(ack);
            }
            return true;
        }

        void StoreInputs(int client, long first, VehicleInput* inputs, int count)
        {
            long now = Tick;
            int h = Settings.History;
            for (int i = 0; i < count; i++)
            {
                long tick = first + i;
                if (tick <= now - h || tick >= now + h) continue;
                int row = client * h + Row(tick, h);
                if (InputTicks.Ptr[row] > tick) continue;
                InputRing.Ptr[row] = inputs[i];
                InputTicks.Ptr[row] = tick;
                if (tick > NewestTick.Ptr[client])
                {
                    NewestTick.Ptr[client] = tick;
                    NewestInput.Ptr[client] = inputs[i];
                }
            }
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
                if (Lag.CastRay(in Sim.World, shot.Tick, shot.Fraction, in input, out var hit) && hit.Fraction < 1f &&
                    (uint)hit.Body < (uint)Sim.World.Bodies.Length && Sim.World.Bodies.Ptr[hit.Body].IsAlive &&
                    Lag.TryGetCurrentGeneration(shot.Tick, hit.Body, out result.TargetGeneration))
                    result.Hit = hit;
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
                if (Settings.Lifecycle && !Sim.IsActive(ClientCars.Ptr[c])) continue;
                if (Settings.CompactInputs)
                {
                    long newest = NewestTick.Ptr[c];
                    Echoes.Ptr[c].OnConsume(newest, t);
                    InputDepth.Ptr[c] = newest == long.MinValue ? int.MinValue : (int)(newest - t);
                }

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
                if (Settings.Lifecycle)
                {
                    int max = StatePacket.MaxEntityPacketBytes(Sim.CarCount, in Settings.Quant, Settings.ExtraCount);
                    int budget = Settings.View.Budget;
                    return budget > 0 && budget < max ? budget : max;
                }

                int full = sizeof(SnapshotPacketHeader) + SnapshotDelta.MaxEncodedSize(Snapshots.Stride);
                int state = Settings.Quantised ? StatePacket.MaxPacketBytes(Sim.CarCount, in Settings.Quant) : 0;
                return full > state ? full : state;
            }
        }

        public int WriteSnapshot(int client, byte* dst, int capacity)
        {
            long t = Tick;
            if (Settings.Lifecycle) return (uint)client < (uint)ClientCars.Length && SendTick(t) ? WriteEntity(client, t, dst, capacity) : -1;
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

        int WriteEntity(int client, long t, byte* dst, int capacity)
        {
            StateView view = Settings.View;
            view.Self = ClientCars.Ptr[client];
            NetSync sync = Settings.CompactInputs ? Echoes.Ptr[client].Report(t) : default;
            ref EntitySender sender = ref EntitySenders.Ptr[client];
            bool join = sender.Acked == long.MinValue || !sender.Has(sender.Acked) || t - sender.Acked >= sender.History;
            int k = Settings.ExtraCount;
            int n = sender.Write(new ReadOnlySpan<QBody>(Authority.Ptr, Authority.Length), new ReadOnlySpan<NetEntity>(Entities.Ptr, Entities.Length), new ReadOnlySpan<int>(Extras.Ptr, Sim.CarCount * k), t, in Settings.Quant, in view, in sync, dst, capacity);
            if (n < 0) return -1;
            SnapshotsSent++;
            EntityPackets++;
            EntityBytes += n;
            DeltaBytes += n;
            FullBytes += Sim.StateSize;
            if (join)
            {
                JoinPackets++;
                JoinBytes += n;
            }

            return n;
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
            Entities.Dispose();
            Extras.Dispose();
            for (int c = 0; c < EntitySenders.Length; c++) EntitySenders.Ptr[c].Dispose();
            EntitySenders.Dispose();
            Echoes.Dispose();
            InputDepth.Dispose();
        }
    }
}
