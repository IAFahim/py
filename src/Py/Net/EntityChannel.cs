using System;

namespace Py
{
    public unsafe struct EntitySender : IDisposable
    {
        public Buf<QBody> Views;
        public Buf<NetEntity> Entities;
        public Buf<int> Extras;
        public Buf<long> Ticks;
        public Buf<float> Accum;
        public Buf<ulong> Keys;
        public int Count;
        public int History;
        public int ExtraCount;
        public long Acked;

        public static EntitySender Create(int count, int history, int extraCount)
        {
            var s = default(EntitySender);
            s.Count = count < 0 ? 0 : count;
            s.History = history < 2 ? 2 : history;
            s.ExtraCount = extraCount < 0 ? 0 : extraCount;
            int rows = s.Count * s.History;
            s.Views = new Buf<QBody>(rows > 0 ? rows : 1);
            s.Views.Resize(rows);
            s.Entities = new Buf<NetEntity>(rows > 0 ? rows : 1);
            s.Entities.Resize(rows);
            int extras = rows * s.ExtraCount;
            s.Extras = new Buf<int>(extras > 0 ? extras : 1);
            s.Extras.Resize(extras);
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

        readonly int Row(long tick)
        {
            long r = tick % History;
            return (int)(r < 0 ? r + History : r);
        }

        public void Ack(long tick)
        {
            if (tick > Acked) Acked = tick;
        }

        public readonly bool Has(long tick) => tick != long.MinValue && Ticks.Ptr[Row(tick)] == tick;

        public readonly ReadOnlySpan<QBody> View(long tick) => Has(tick) ? new ReadOnlySpan<QBody>(Views.Ptr + (long)Row(tick) * Count, Count) : default;

        public readonly ReadOnlySpan<NetEntity> EntitiesAt(long tick) => Has(tick) ? new ReadOnlySpan<NetEntity>(Entities.Ptr + (long)Row(tick) * Count, Count) : default;

        public readonly ReadOnlySpan<int> ExtrasAt(long tick) => Has(tick) ? new ReadOnlySpan<int>(Extras.Ptr + (long)Row(tick) * Count * ExtraCount, Count * ExtraCount) : default;

        public int Write(ReadOnlySpan<QBody> current, ReadOnlySpan<NetEntity> entities, ReadOnlySpan<int> extras, long tick, in BodyQuant q, in StateView view, in NetSync sync, byte* dst, int capacity)
        {
            if (current.Length != Count || entities.Length < Count || extras.Length < Count * ExtraCount || tick == long.MinValue) return -1;
            long b = Acked;
            bool hasBase = b != long.MinValue && b < tick && tick - b < History && Has(b);
            if (!hasBase) b = long.MinValue;
            int row = Row(tick);
            int brow = hasBase ? Row(b) : row;
            Ticks.Ptr[row] = long.MinValue;
            int k = ExtraCount;
            int n = StatePacket.EncodeEntities(
                current,
                entities,
                extras,
                hasBase ? new ReadOnlySpan<QBody>(Views.Ptr + (long)brow * Count, Count) : default,
                hasBase ? new ReadOnlySpan<NetEntity>(Entities.Ptr + (long)brow * Count, Count) : default,
                hasBase ? new ReadOnlySpan<int>(Extras.Ptr + (long)brow * Count * k, Count * k) : default,
                tick,
                b,
                k,
                in q,
                in view,
                in sync,
                new Span<float>(Accum.Ptr, Count),
                new Span<ulong>(Keys.Ptr, Count),
                new Span<QBody>(Views.Ptr + (long)row * Count, Count),
                new Span<NetEntity>(Entities.Ptr + (long)row * Count, Count),
                new Span<int>(Extras.Ptr + (long)row * Count * k, Count * k),
                dst,
                capacity);
            if (n >= 0) Ticks.Ptr[row] = tick;
            return n;
        }

        public void Dispose()
        {
            Views.Dispose();
            Entities.Dispose();
            Extras.Dispose();
            Ticks.Dispose();
            Accum.Dispose();
            Keys.Dispose();
        }
    }

    public unsafe struct EntityReceiver : IDisposable
    {
        public Buf<QBody> Tables;
        public Buf<NetEntity> Entities;
        public Buf<int> Extras;
        public Buf<long> Ticks;
        public int Count;
        public int History;
        public int ExtraCount;
        public long Newest;
        public long Rejected;

        public static EntityReceiver Create(int count, int history, int extraCount)
        {
            var s = default(EntityReceiver);
            s.Count = count < 0 ? 0 : count;
            s.History = history < 2 ? 2 : history;
            s.ExtraCount = extraCount < 0 ? 0 : extraCount;
            int rows = s.Count * s.History;
            s.Tables = new Buf<QBody>(rows > 0 ? rows : 1);
            s.Tables.Resize(rows);
            s.Entities = new Buf<NetEntity>(rows > 0 ? rows : 1);
            s.Entities.Resize(rows);
            int extras = rows * s.ExtraCount;
            s.Extras = new Buf<int>(extras > 0 ? extras : 1);
            s.Extras.Resize(extras);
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

        readonly int Row(long tick)
        {
            long r = tick % History;
            return (int)(r < 0 ? r + History : r);
        }

        public readonly bool Has(long tick) => tick != long.MinValue && Ticks.Ptr[Row(tick)] == tick;

        public readonly ReadOnlySpan<QBody> Table(long tick) => Has(tick) ? new ReadOnlySpan<QBody>(Tables.Ptr + (long)Row(tick) * Count, Count) : default;

        public readonly ReadOnlySpan<NetEntity> EntitiesAt(long tick) => Has(tick) ? new ReadOnlySpan<NetEntity>(Entities.Ptr + (long)Row(tick) * Count, Count) : default;

        public readonly ReadOnlySpan<int> ExtrasAt(long tick) => Has(tick) ? new ReadOnlySpan<int>(Extras.Ptr + (long)Row(tick) * Count * ExtraCount, Count * ExtraCount) : default;

        public int Receive(byte* src, int length, in BodyQuant q, long hint, out long tick, out NetSync sync)
        {
            long reference = Newest != long.MinValue ? Newest : hint;
            if (!StatePacket.ReadEntityHeader(src, length, reference, out tick, out long baselineTick, out sync)) return Reject();
            if (Newest != long.MinValue && tick <= Newest) return Reject();
            int k = ExtraCount;
            int brow = 0;
            bool hasBase = baselineTick != long.MinValue;
            if (hasBase)
            {
                if (tick - baselineTick >= History || !Has(baselineTick)) return Reject();
                brow = Row(baselineTick);
            }

            int row = Row(tick);
            Ticks.Ptr[row] = long.MinValue;
            int n = StatePacket.DecodeEntities(
                src,
                length,
                reference,
                hasBase ? new ReadOnlySpan<QBody>(Tables.Ptr + (long)brow * Count, Count) : default,
                hasBase ? new ReadOnlySpan<NetEntity>(Entities.Ptr + (long)brow * Count, Count) : default,
                hasBase ? new ReadOnlySpan<int>(Extras.Ptr + (long)brow * Count * k, Count * k) : default,
                k,
                in q,
                new Span<QBody>(Tables.Ptr + (long)row * Count, Count),
                new Span<NetEntity>(Entities.Ptr + (long)row * Count, Count),
                new Span<int>(Extras.Ptr + (long)row * Count * k, Count * k),
                out sync);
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
            Entities.Dispose();
            Extras.Dispose();
            Ticks.Dispose();
        }
    }
}
