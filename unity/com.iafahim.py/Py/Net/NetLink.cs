using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public struct NetLinkSettings
    {
        public int Latency;
        public int Jitter;
        public float Loss;
        public uint Seed;
        public int MaxPacket;
        public int MaxInFlight;

        public static NetLinkSettings Lossless(int latency, int maxPacket, int maxInFlight) => new NetLinkSettings
        {
            Latency = latency,
            Seed = 0x9E3779B9u,
            MaxPacket = maxPacket,
            MaxInFlight = maxInFlight,
        };
    }

    public unsafe struct NetLink : IDisposable
    {
        public NetLinkSettings Settings;
        public AlignedBuf<byte> Data;
        public Buf<long> Due;
        public Buf<long> Order;
        public Buf<int> Lengths;
        public uint State;
        int recycled;
        public long Sequence;
        public long Sent;
        public long Lost;
        public long Delivered;
        public long Dropped;
        public long BytesSent;
        public long BytesDelivered;
        Buf<int> schedule;

        readonly int* FreeHeap => schedule.Ptr + Due.Length - 1;

        public static NetLink Create(in NetLinkSettings settings)
        {
            var link = default(NetLink);
            link.Settings = settings;
            link.Settings.Latency = settings.Latency < 0 ? 0 : settings.Latency;
            link.Settings.Jitter = settings.Jitter < 0 ? 0 : settings.Jitter;
            long stride = (settings.MaxPacket + 63L) & ~63L;
            link.Settings.MaxInFlight = settings.MaxInFlight < 1 ? 1 : settings.MaxInFlight;
            int slots = link.Settings.MaxInFlight;
            if (settings.MaxPacket < 0 || stride * slots > int.MaxValue || slots > 1 << 27)
                throw new ArgumentOutOfRangeException(nameof(settings));
            link.Settings.MaxPacket = (int)stride;
            bool ready = false;
            try
            {
                link.Data = AlignedBuf<byte>.Exact(slots * link.Settings.MaxPacket);
                link.Data.Resize(slots * link.Settings.MaxPacket);
                link.Due = new Buf<long>(slots);
                link.Due.Resize(slots);
                link.Order = new Buf<long>(slots);
                link.Order.Resize(slots);
                link.Lengths = new Buf<int>(slots);
                link.Lengths.Resize(slots);
                link.schedule = new Buf<int>(slots);
                link.Clear();
                ready = true;
                return link;
            }
            finally
            {
                if (!ready) link.Dispose();
            }
        }

        public readonly bool IsCreated => Due.IsCreated;

        public void Clear()
        {
            for (int i = 0; i < Due.Length; i++) Due.Ptr[i] = long.MaxValue;
            schedule.Clear();
            recycled = 0;
            State = Settings.Seed == 0 ? 0x9E3779B9u : Settings.Seed;
            Sequence = 0;
            Sent = Lost = Delivered = Dropped = BytesSent = BytesDelivered = 0;
        }

        public readonly int InFlight => schedule.Length;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static uint Next(ref uint state)
        {
            uint x = state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            state = x;
            return x;
        }

        public bool Send(long tick, byte* data, int length)
        {
            Sent++;
            BytesSent += length;
            uint roll = Next(ref State);
            uint wobble = Next(ref State);
            if (length < 0 || length > Settings.MaxPacket || (Settings.Loss > 0f && (roll >> 8) * (1f / 16777216f) < Settings.Loss))
            {
                Lost++;
                return false;
            }

            if (schedule.Length == Due.Length)
            {
                Dropped++;
                return false;
            }

            int slot = recycled == 0 ? schedule.Length : Pop(FreeHeap, --recycled, -1, null, null);
            long delay = Settings.Latency + (Settings.Jitter > 0 ? (long)(wobble % (uint)(Settings.Jitter + 1)) : 0);
            Due.Ptr[slot] = tick > long.MaxValue - delay ? long.MaxValue : tick + delay;
            Order.Ptr[slot] = Sequence++;
            Lengths.Ptr[slot] = length;
            Push(schedule.Ptr, schedule.Length++, slot, 1, Due.Ptr, Order.Ptr);
            if (length > 0) Buffer.MemoryCopy(data, Data.Ptr + (long)slot * Settings.MaxPacket, Settings.MaxPacket, length);
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Before(int a, int b, long* due, long* order)
            => due == null ? a < b : due[a] < due[b] || (due[a] == due[b] && order[a] < order[b]);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Push(int* heap, int index, int slot, int stride, long* due, long* order)
        {
            while (index > 0)
            {
                int parent = (index - 1) >> 1;
                int other = heap[parent * stride];
                if (!Before(slot, other, due, order)) break;
                heap[index * stride] = other;
                index = parent;
            }
            heap[index * stride] = slot;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Pop(int* heap, int count, int stride, long* due, long* order)
        {
            int root = heap[0];
            if (count > 0)
            {
                int last = heap[count * stride];
                int index = 0;
                while (index < (count >> 1))
                {
                    int child = 2 * index + 1;
                    if (child + 1 < count && Before(heap[(child + 1) * stride], heap[child * stride], due, order)) child++;
                    if (!Before(heap[child * stride], last, due, order)) break;
                    heap[index * stride] = heap[child * stride];
                    index = child;
                }
                heap[index * stride] = last;
            }

            return root;
        }

        public int Receive(long tick, byte* dst, int capacity)
        {
            while (schedule.Length > 0)
            {
                int best = schedule.Ptr[0];
                if (Due.Ptr[best] > tick) return -1;
                Pop(schedule.Ptr, --schedule.Length, 1, Due.Ptr, Order.Ptr);
                if (schedule.Length == 0) recycled = 0;
                else if (best != schedule.Length + recycled) Push(FreeHeap, recycled++, best, -1, null, null);
                Due.Ptr[best] = long.MaxValue;
                int length = Lengths.Ptr[best];
                if (length > capacity)
                {
                    Dropped++;
                    continue;
                }

                if (length > 0) Buffer.MemoryCopy(Data.Ptr + (long)best * Settings.MaxPacket, dst, capacity, length);
                Delivered++;
                BytesDelivered += length;
                return length;
            }
            return -1;
        }

        public void Dispose()
        {
            Data.Dispose();
            Due.Dispose();
            Order.Dispose();
            Lengths.Dispose();
            schedule.Dispose();
        }
    }
}
