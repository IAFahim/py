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
        public long Sequence;
        public long Sent;
        public long Lost;
        public long Delivered;
        public long Dropped;
        public long BytesSent;
        public long BytesDelivered;

        public static NetLink Create(in NetLinkSettings settings)
        {
            var link = default(NetLink);
            link.Settings = settings;
            link.Settings.Latency = settings.Latency < 0 ? 0 : settings.Latency;
            link.Settings.Jitter = settings.Jitter < 0 ? 0 : settings.Jitter;
            link.Settings.MaxPacket = (settings.MaxPacket + 63) & ~63;
            link.Settings.MaxInFlight = settings.MaxInFlight < 1 ? 1 : settings.MaxInFlight;
            int slots = link.Settings.MaxInFlight;
            link.Data = new AlignedBuf<byte>(slots * link.Settings.MaxPacket);
            link.Data.Resize(slots * link.Settings.MaxPacket);
            link.Due = new Buf<long>(slots);
            link.Due.Resize(slots);
            link.Order = new Buf<long>(slots);
            link.Order.Resize(slots);
            link.Lengths = new Buf<int>(slots);
            link.Lengths.Resize(slots);
            link.Clear();
            return link;
        }

        public readonly bool IsCreated => Due.IsCreated;

        public void Clear()
        {
            for (int i = 0; i < Due.Length; i++) Due.Ptr[i] = long.MaxValue;
            State = Settings.Seed == 0 ? 0x9E3779B9u : Settings.Seed;
            Sequence = 0;
            Sent = Lost = Delivered = Dropped = BytesSent = BytesDelivered = 0;
        }

        public readonly int InFlight
        {
            get
            {
                int n = 0;
                for (int i = 0; i < Due.Length; i++) n += Due.Ptr[i] != long.MaxValue ? 1 : 0;
                return n;
            }
        }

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

            int slot = -1;
            for (int i = 0; i < Due.Length; i++)
            {
                if (Due.Ptr[i] == long.MaxValue)
                {
                    slot = i;
                    break;
                }
            }

            if (slot < 0)
            {
                Dropped++;
                return false;
            }

            long delay = Settings.Latency + (Settings.Jitter > 0 ? (long)(wobble % (uint)(Settings.Jitter + 1)) : 0);
            Due.Ptr[slot] = tick + delay;
            Order.Ptr[slot] = Sequence++;
            Lengths.Ptr[slot] = length;
            if (length > 0) Buffer.MemoryCopy(data, Data.Ptr + (long)slot * Settings.MaxPacket, Settings.MaxPacket, length);
            return true;
        }

        public int Receive(long tick, byte* dst, int capacity)
        {
            while (true)
            {
                int best = -1;
                for (int i = 0; i < Due.Length; i++)
                {
                    long due = Due.Ptr[i];
                    if (due > tick) continue;
                    if (best < 0 || due < Due.Ptr[best] || (due == Due.Ptr[best] && Order.Ptr[i] < Order.Ptr[best])) best = i;
                }

                if (best < 0) return -1;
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
        }

        public void Dispose()
        {
            Data.Dispose();
            Due.Dispose();
            Order.Dispose();
            Lengths.Dispose();
        }
    }
}
