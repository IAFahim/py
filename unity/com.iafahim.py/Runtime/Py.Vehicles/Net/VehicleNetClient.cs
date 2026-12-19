using System;

namespace Py.Vehicles
{
    public unsafe struct VehicleNetClient : IDisposable
    {
        public VehicleSim Sim;
        public VehicleNetSettings Settings;
        public int Car;
        public TickRing Received;
        public TickRing Poses;
        public Buf<VehicleInput> InputRing;
        public Buf<long> InputTicks;
        public long Newest;
        public long Applied;
        public long RenderTick;
        public float RenderFraction;
        public PoseOffset Offset;
        public Pose Rendered;
        public Pose Corrected;
        public long CorrectedTick;
        public int LastResimTicks;
        public float LastError;
        public long Corrections;
        public long ResimTicks;
        public long Rejected;
        public long BytesReceived;
        public StateReceiver States;
        public TickRing Predicted;
        public Buf<QBody> Scratch;

        public static VehicleNetClient Create(VehicleSim sim, in VehicleNetSettings settings, int car)
        {
            var c = default(VehicleNetClient);
            c.Sim = sim;
            c.Settings = settings;
            c.Settings.History = settings.History < 2 ? 2 : settings.History;
            c.Car = car;
            int h = c.Settings.History;
            c.Received = TickRing.Create(h, settings.MaxStateBytes);
            c.Poses = TickRing.Create(h, sim.CarCount * sizeof(Pose));
            c.InputRing = new Buf<VehicleInput>(h);
            c.InputRing.Resize(h);
            c.InputTicks = new Buf<long>(h);
            c.InputTicks.Resize(h);
            for (int i = 0; i < h; i++) c.InputTicks.Ptr[i] = long.MinValue;
            c.Newest = long.MinValue;
            c.Applied = long.MinValue;
            c.RenderTick = long.MinValue;
            c.CorrectedTick = long.MinValue;
            c.Rendered = sim.CarPose(car);
            if (c.Settings.Quantised)
            {
                c.States = StateReceiver.Create(sim.CarCount, h);
                c.Predicted = TickRing.Create(h, sim.StateSize);
                c.Scratch = new Buf<QBody>(sim.CarCount > 0 ? sim.CarCount : 1);
                c.Scratch.Resize(sim.CarCount);
            }

            return c;
        }

        public readonly long Tick => Sim.World.Tick;

        public readonly bool Synced => Applied != long.MinValue;

        static int Row(long tick, int capacity)
        {
            long r = tick % capacity;
            return (int)(r < 0 ? r + capacity : r);
        }

        public bool Receive(byte* packet, int length)
        {
            BytesReceived += length;
            if (Settings.Quantised && length > 0 && packet[0] == StatePacket.Tag) return ReceiveState(packet, length);
            if (length < sizeof(SnapshotPacketHeader)) return Reject();
            var h = (SnapshotPacketHeader*)packet;
            if (h->Magic != SnapshotPacketHeader.Value || h->Length != length - sizeof(SnapshotPacketHeader) || h->Tick == long.MinValue) return Reject();
            if (Newest != long.MinValue && h->Tick <= Newest) return Reject();
            int baseLength = 0;
            byte* baseline = null;
            if (h->Baseline != long.MinValue)
            {
                if (h->Baseline >= h->Tick || Received.Row(h->Baseline) == Received.Row(h->Tick)) return Reject();
                baseline = Received.Get(h->Baseline, out baseLength);
                if (baseline == null) return Reject();
            }

            byte* dst = Received.Begin(h->Tick);
            int n = SnapshotDelta.Decode(baseline, baseLength, packet + sizeof(SnapshotPacketHeader), h->Length, dst, Received.Stride);
            if (n < 0 || !VehicleSim.Read(dst, n, out var state) || state.Tick != h->Tick)
            {
                return Reject();
            }

            Received.Commit(h->Tick, n);
            Newest = h->Tick;
            return true;
        }

        bool ReceiveState(byte* packet, int length)
        {
            if (!Synced || States.Receive(packet, length, in Settings.Quant, Tick, out long t) < 0) return Reject();
            if (Newest != long.MinValue && t <= Newest) return Reject();
            Newest = t;
            return true;
        }

        readonly bool SendTick(long tick) => Settings.SendInterval <= 1 || tick % Settings.SendInterval == 0;

        void Advance()
        {
            Sim.Step();
            if (!Settings.Quantised) return;
            long t = Tick;
            if (SendTick(t)) BodyStates.QuantiseWorldBodies(ref Sim.World, new ReadOnlySpan<int>(Sim.BodyIds.Ptr, Sim.CarCount), in Settings.Quant, default);
            StorePredicted(t);
        }

        void StorePredicted(long tick)
        {
            int n = Sim.Capture(Predicted.Begin(tick), Predicted.Stride);
            if (n >= 0) Predicted.Commit(tick, n);
        }

        ReadOnlySpan<int> Ids => new ReadOnlySpan<int>(Sim.BodyIds.Ptr, Sim.CarCount);

        bool RestoreState(long tick)
        {
            byte* src = Predicted.Get(tick, out int length);
            ReadOnlySpan<QBody> table = States.Table(tick);
            if (src == null || table.Length == 0 || !Sim.Restore(src, length)) return false;
            BodyStates.Apply(ref Sim.World, Ids, table, tick, in Settings.Quant);
            return true;
        }

        void Join(long tick)
        {
            if (!Settings.Quantised) return;
            var table = new Span<QBody>(Scratch.Ptr, Scratch.Length);
            BodyStates.Capture(in Sim.World, Ids, in Settings.Quant, table);
            States.Put(tick, table);
            StorePredicted(tick);
        }

        bool Reject()
        {
            Rejected++;
            return false;
        }

        void StorePoses(long tick)
        {
            var dst = (Pose*)Poses.Begin(tick);
            for (int v = 0; v < Sim.CarCount; v++) dst[v] = Sim.CarPose(v);
            Poses.Commit(tick, Sim.CarCount * sizeof(Pose));
        }

        public void Step(in VehicleInput input, long serverTick)
        {
            long target = serverTick + Settings.Lead;
            LastResimTicks = 0;
            if (Newest != long.MinValue && Newest != Applied)
            {
                Rollback(target);
            }

            if (!Synced)
            {
                return;
            }

            while (Tick < target)
            {
                long t = Tick;
                int row = Row(t, InputRing.Length);
                InputRing.Ptr[row] = input;
                InputTicks.Ptr[row] = t;
                Sim.Inputs.Ptr[Car] = input;
                Advance();
                fixed (PoseOffset* o = &Offset) PoseInterp.Decay(o, 1, Settings.SmoothingRate);
            }

            Rendered = PoseInterp.Apply(Sim.CarPose(Car), Offset);
            AdvanceRender();
        }

        void Rollback(long target)
        {
            bool wasSynced = Synced;
            long predicted = Tick;
            Pose before = Sim.CarPose(Car);
            Pose shown = Rendered;
            long from = Applied == long.MinValue ? Newest - Settings.History + 1 : Applied + 1;
            if (from < Newest - Settings.History + 1) from = Newest - Settings.History + 1;
            for (long t = from; t < Newest; t++)
            {
                if (Poses.Has(t)) continue;
                byte* old = Received.Get(t, out int oldLength);
                if (old != null)
                {
                    if (Sim.Restore(old, oldLength)) StorePoses(t);
                }
                else if (Settings.Quantised && RestoreState(t))
                {
                    StorePoses(t);
                }
            }

            byte* src = Received.Get(Newest, out int length);
            bool full = src != null;
            bool ok = full ? Sim.Restore(src, length) : Settings.Quantised && RestoreState(Newest);
            if (!ok)
            {
                Rejected++;
                Applied = Newest;
                return;
            }

            if (full) Join(Newest);
            else if (Settings.Quantised) StorePredicted(Newest);
            Applied = Newest;
            StorePoses(Newest);
            if (!wasSynced || predicted <= Newest)
            {
                Offset = default;
                Rendered = Sim.CarPose(Car);
                return;
            }

            long until = predicted < target ? predicted : target;
            int h = InputRing.Length;
            while (Tick < until)
            {
                long t = Tick;
                int row = Row(t, h);
                if (InputTicks.Ptr[row] == t) Sim.Inputs.Ptr[Car] = InputRing.Ptr[row];
                Advance();
                LastResimTicks++;
            }

            ResimTicks += LastResimTicks;
            Corrections++;
            Pose corrected = Sim.CarPose(Car);
            Corrected = corrected;
            CorrectedTick = Tick;
            LastError = M.Length(corrected.pos - before.pos);
            if (Tick == predicted && !Same(in corrected, in before))
            {
                Offset = PoseInterp.Correct(in shown, in corrected);
            }
        }

        static bool Same(in Pose a, in Pose b) =>
            a.pos.x == b.pos.x && a.pos.y == b.pos.y && a.pos.z == b.pos.z && a.rot.x == b.rot.x && a.rot.y == b.rot.y && a.rot.z == b.rot.z && a.rot.w == b.rot.w;

        void AdvanceRender()
        {
            if (Newest == long.MinValue) return;
            long goal = Newest - Settings.InterpolationDelay;
            if (RenderTick == long.MinValue)
            {
                RenderTick = goal;
                RenderFraction = 0f;
                return;
            }

            float lag = (float)(goal - RenderTick) - RenderFraction;
            float limit = Settings.InterpolationDelay > 2 ? Settings.InterpolationDelay : 2;
            if (lag > limit || lag < -limit)
            {
                RenderTick = goal;
                RenderFraction = 0f;
                return;
            }

            float scale = lag > 1f ? 1.125f : lag < -1f ? 0.875f : 1f;
            RenderFraction += scale;
            while (RenderFraction >= 1f)
            {
                RenderFraction -= 1f;
                RenderTick++;
            }
        }

        public readonly bool RemotePose(int car, out Pose pose) => PoseAt(car, RenderTick, RenderFraction, out pose);

        public readonly bool PoseAt(int car, long tick, float fraction, out Pose pose)
        {
            pose = default;
            if ((uint)car >= (uint)Sim.CarCount || tick == long.MinValue) return false;
            int window = Settings.History;
            long a = long.MinValue;
            for (int i = 0; i < window; i++)
            {
                if (Poses.Has(tick - i))
                {
                    a = tick - i;
                    break;
                }
            }

            long b = long.MinValue;
            if (!(fraction == 0f && a == tick))
            {
                for (int i = 1; i <= window; i++)
                {
                    if (Poses.Has(tick + i))
                    {
                        b = tick + i;
                        break;
                    }
                }
            }

            if (a == long.MinValue && b == long.MinValue) return false;
            if (b == long.MinValue)
            {
                pose = ((Pose*)Poses.Get(a, out _))[car];
                return true;
            }

            if (a == long.MinValue)
            {
                pose = ((Pose*)Poses.Get(b, out _))[car];
                return true;
            }

            float t = ((float)(tick - a) + fraction) / (float)(b - a);
            pose = PoseInterp.Lerp(((Pose*)Poses.Get(a, out _))[car], ((Pose*)Poses.Get(b, out _))[car], t);
            return true;
        }

        public readonly int MaxInputPacket => sizeof(InputPacketHeader) + Settings.Redundancy * sizeof(VehicleInput);

        public readonly int WriteInput(byte* dst, int capacity) => WriteInput(dst, capacity, default, false);

        public readonly int WriteInput(byte* dst, int capacity, in ShotCommand shot, bool hasShot)
        {
            int redundancy = Settings.Redundancy < 1 ? 1 : Settings.Redundancy > InputRing.Length ? InputRing.Length : Settings.Redundancy;
            long last = Tick - 1;
            long first = last - redundancy + 1;
            int count = 0;
            int h = InputRing.Length;
            while (first <= last && InputTicks.Ptr[Row(first, h)] != first) first++;
            for (long t = first; t <= last; t++)
            {
                if (InputTicks.Ptr[Row(t, h)] != t) break;
                count++;
            }

            int length = sizeof(InputPacketHeader) + count * sizeof(VehicleInput);
            if (length > capacity) return -1;
            var header = (InputPacketHeader*)dst;
            *header = default;
            header->Magic = InputPacketHeader.Value;
            header->Count = count;
            header->Ack = Newest;
            header->FirstTick = first;
            header->HasShot = hasShot ? 1 : 0;
            if (hasShot) header->Shot = shot;
            var inputs = (VehicleInput*)(dst + sizeof(InputPacketHeader));
            for (int i = 0; i < count; i++) inputs[i] = InputRing.Ptr[Row(first + i, h)];
            return length;
        }

        public void Dispose()
        {
            Sim.Dispose();
            Received.Dispose();
            Poses.Dispose();
            InputRing.Dispose();
            InputTicks.Dispose();
            States.Dispose();
            Predicted.Dispose();
            Scratch.Dispose();
        }
    }
}
