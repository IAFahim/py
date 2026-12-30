using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe struct TickRing : IDisposable
    {
        public AlignedBuf<byte> Data;
        public Buf<long> Ticks;
        public Buf<int> Lengths;
        public int Capacity;
        public int Stride;

        public static TickRing Create(int capacity, int stride)
        {
            var ring = default(TickRing);
            ring.Capacity = capacity < 1 ? 1 : capacity;
            long size = ((stride < 1 ? 1L : stride) + 63L) & ~63L;
            if (size * ring.Capacity > int.MaxValue) throw new ArgumentOutOfRangeException(nameof(stride));
            ring.Stride = (int)size;
            bool ready = false;
            try
            {
                ring.Data = AlignedBuf<byte>.Exact(ring.Capacity * ring.Stride);
                ring.Data.Resize(ring.Capacity * ring.Stride);
                ring.Ticks = new Buf<long>(ring.Capacity);
                ring.Ticks.Resize(ring.Capacity);
                ring.Lengths = new Buf<int>(ring.Capacity);
                ring.Lengths.Resize(ring.Capacity);
                ring.Clear();
                ready = true;
                return ring;
            }
            finally
            {
                if (!ready) ring.Dispose();
            }
        }

        public readonly bool IsCreated => Ticks.IsCreated;

        public bool GrowStride(int minimum)
        {
            if (!IsCreated || minimum < 1) return false;
            if (minimum <= Stride) return true;
            long size = (minimum + 63L) & ~63L;
            if (size * Capacity > int.MaxValue) return false;
            int bytes = (int)(size * Capacity);
            var data = AlignedBuf<byte>.Exact(bytes);
            data.Resize(bytes);
            for (int i = 0; i < Capacity; i++)
            {
                if (Ticks.Ptr[i] == long.MinValue) continue;
                int length = Lengths.Ptr[i];
                if ((uint)length > (uint)Stride)
                {
                    data.Dispose();
                    return false;
                }
                if (length > 0) Buffer.MemoryCopy(Data.Ptr + (long)i * Stride, data.Ptr + i * size, size, length);
            }
            Data.Dispose();
            Data = data;
            Stride = (int)size;
            return true;
        }

        public void Clear()
        {
            for (int i = 0; i < Ticks.Length; i++)
            {
                Ticks.Ptr[i] = long.MinValue;
                Lengths.Ptr[i] = 0;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly int Row(long tick)
        {
            long r = tick % Capacity;
            return (int)(r < 0 ? r + Capacity : r);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Has(long tick) => IsCreated && tick != long.MinValue && Ticks.Ptr[Row(tick)] == tick;

        public readonly byte* Get(long tick, out int length)
        {
            length = 0;
            if (!IsCreated || tick == long.MinValue) return null;
            int row = Row(tick);
            if (Ticks.Ptr[row] != tick) return null;
            length = Lengths.Ptr[row];
            return Data.Ptr + (long)row * Stride;
        }

        public byte* Begin(long tick)
        {
            int row = Row(tick);
            Ticks.Ptr[row] = long.MinValue;
            Lengths.Ptr[row] = 0;
            return Data.Ptr + (long)row * Stride;
        }

        public bool Commit(long tick, int length)
        {
            if (length < 0 || length > Stride || tick == long.MinValue) return false;
            int row = Row(tick);
            Ticks.Ptr[row] = tick;
            Lengths.Ptr[row] = length;
            return true;
        }

        public bool Put(long tick, byte* source, int length)
        {
            if (length < 0 || length > Stride || tick == long.MinValue) return false;
            byte* dst = Begin(tick);
            if (length > 0) Buffer.MemoryCopy(source, dst, Stride, length);
            return Commit(tick, length);
        }

        public void Forget(long tick)
        {
            int row = Row(tick);
            if (Ticks.Ptr[row] == tick) Ticks.Ptr[row] = long.MinValue;
        }

        public readonly long Newest(long atMost, int window)
        {
            int count = window < Capacity ? window : Capacity;
            if (count <= 0) return long.MinValue;
            if (atMost < long.MinValue + count) count = (int)(atMost - long.MinValue);
            for (int i = 0; i < count; i++)
            {
                long t = atMost - i;
                if (Has(t)) return t;
            }

            return long.MinValue;
        }

        public void Dispose()
        {
            Data.Dispose();
            Ticks.Dispose();
            Lengths.Dispose();
        }
    }
}
