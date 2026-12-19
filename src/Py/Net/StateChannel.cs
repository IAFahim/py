using System;

namespace Py
{
    public unsafe struct StateSender : IDisposable
    {
        public Buf<QBody> Views;
        public Buf<long> Ticks;
        public Buf<float> Accum;
        public Buf<ulong> Keys;
        public int Count;
        public int History;
        public long Acked;

        public static StateSender Create(int count, int history)
        {
            var s = default(StateSender);
            s.Count = count < 0 ? 0 : count;
            s.History = history < 2 ? 2 : history;
            int rows = s.Count * s.History;
            s.Views = new Buf<QBody>(rows > 0 ? rows : 1);
            s.Views.Resize(rows);
            s.Ticks = new Buf<long>(s.History);
            s.Ticks.Resize(s.History);
            s.Accum = new Buf<float>(s.Count > 0 ? s.Count : 1);
            s.Accum.Resize(s.Count);
            s.Keys = new Buf<ulong>(s.Count > 0 ? s.Count : 1);
            s.Keys.Resize(s.Count);
            s.Reset();
            return s;
        }

        public void Reset()
        {
            for (int i = 0; i < Ticks.Length; i++) Ticks.Ptr[i] = long.MinValue;
            for (int i = 0; i < Accum.Length; i++) Accum.Ptr[i] = 0f;
            Acked = long.MinValue;
        }

        int Row(long tick)
        {
            long r = tick % History;
            return (int)(r < 0 ? r + History : r);
        }

        public void Ack(long tick)
        {
            if (tick > Acked) Acked = tick;
        }

        public readonly ReadOnlySpan<QBody> View(long tick)
        {
            if (tick == long.MinValue) return default;
            long r = tick % History;
            int row = (int)(r < 0 ? r + History : r);
            return Ticks.Ptr[row] == tick ? new ReadOnlySpan<QBody>(Views.Ptr + (long)row * Count, Count) : default;
        }

        public bool Put(long tick, ReadOnlySpan<QBody> table)
        {
            if (tick == long.MinValue || table.Length != Count) return false;
            int row = Row(tick);
            table.CopyTo(new Span<QBody>(Views.Ptr + (long)row * Count, Count));
            Ticks.Ptr[row] = tick;
            return true;
        }

        public int Write(ReadOnlySpan<QBody> current, long tick, in BodyQuant q, in StateView view, byte* dst, int capacity)
        {
            if (current.Length != Count || tick == long.MinValue) return -1;
            long b = Acked;
            ReadOnlySpan<QBody> baseline = default;
            if (b != long.MinValue && b < tick && tick - b < History) baseline = View(b);
            if (baseline.Length == 0) b = long.MinValue;
            int row = Row(tick);
            Ticks.Ptr[row] = long.MinValue;
            var sent = new Span<QBody>(Views.Ptr + (long)row * Count, Count);
            int n = StatePacket.Encode(current, baseline, tick, b, in q, in view, new Span<float>(Accum.Ptr, Count), new Span<ulong>(Keys.Ptr, Count), sent, dst, capacity);
            if (n >= 0) Ticks.Ptr[row] = tick;
            return n;
        }

        public void Dispose()
        {
            Views.Dispose();
            Ticks.Dispose();
            Accum.Dispose();
            Keys.Dispose();
        }
    }

    public unsafe struct StateReceiver : IDisposable
    {
        public Buf<QBody> Tables;
        public Buf<long> Ticks;
        public int Count;
        public int History;
        public long Newest;
        public long Rejected;

        public static StateReceiver Create(int count, int history)
        {
            var s = default(StateReceiver);
            s.Count = count < 0 ? 0 : count;
            s.History = history < 2 ? 2 : history;
            int rows = s.Count * s.History;
            s.Tables = new Buf<QBody>(rows > 0 ? rows : 1);
            s.Tables.Resize(rows);
            s.Ticks = new Buf<long>(s.History);
            s.Ticks.Resize(s.History);
            s.Reset();
            return s;
        }

        public void Reset()
        {
            for (int i = 0; i < Ticks.Length; i++) Ticks.Ptr[i] = long.MinValue;
            Newest = long.MinValue;
        }

        int Row(long tick)
        {
            long r = tick % History;
            return (int)(r < 0 ? r + History : r);
        }

        public readonly ReadOnlySpan<QBody> Table(long tick)
        {
            if (tick == long.MinValue) return default;
            long r = tick % History;
            int row = (int)(r < 0 ? r + History : r);
            return Ticks.Ptr[row] == tick ? new ReadOnlySpan<QBody>(Tables.Ptr + (long)row * Count, Count) : default;
        }

        public bool Put(long tick, ReadOnlySpan<QBody> table)
        {
            if (tick == long.MinValue || table.Length != Count) return false;
            int row = Row(tick);
            table.CopyTo(new Span<QBody>(Tables.Ptr + (long)row * Count, Count));
            Ticks.Ptr[row] = tick;
            if (tick > Newest) Newest = tick;
            return true;
        }

        public int Receive(byte* src, int length, in BodyQuant q, long hint, out long tick)
        {
            long reference = Newest != long.MinValue ? Newest : hint;
            if (!StatePacket.ReadHeader(src, length, reference, out tick, out long baselineTick)) return Reject();
            if (Newest != long.MinValue && tick <= Newest) return Reject();
            ReadOnlySpan<QBody> baseline = default;
            if (baselineTick != long.MinValue)
            {
                if (tick - baselineTick >= History) return Reject();
                baseline = Table(baselineTick);
                if (baseline.Length == 0) return Reject();
            }

            int row = Row(tick);
            Ticks.Ptr[row] = long.MinValue;
            int n = StatePacket.Decode(src, length, reference, baseline, in q, new Span<QBody>(Tables.Ptr + (long)row * Count, Count));
            if (n < 0) return Reject();
            Ticks.Ptr[row] = tick;
            Newest = tick;
            return n;
        }

        int Reject()
        {
            Rejected++;
            return -1;
        }

        public void Dispose()
        {
            Tables.Dispose();
            Ticks.Dispose();
        }
    }
}
