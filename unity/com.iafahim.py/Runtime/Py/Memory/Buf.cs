using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py
{
    public unsafe struct Buf<T> : IDisposable where T : unmanaged
    {
        public T* Ptr;
        public int Length;
        public int Capacity;

        public Buf(int capacity)
        {
            Ptr = null;
            Length = 0;
            Capacity = 0;
            if (capacity > 0) Reserve(capacity);
        }

        public static Buf<T> Exact(int capacity)
        {
            var buffer = default(Buf<T>);
            if (capacity > 0) buffer.Grow(capacity);
            return buffer;
        }

        public readonly bool IsCreated => Ptr != null;

        public readonly ref T this[int i]
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => ref Ptr[i];
        }

        public readonly Span<T> AsSpan() => new Span<T>(Ptr, Length);

        public void Reserve(int capacity)
        {
            if (capacity <= Capacity) return;
            int next = Capacity == 0 ? 16 : Capacity;
            while (next < capacity) next = next <= int.MaxValue / 2 ? next * 2 : capacity;
            Grow(next);
        }

        void Grow(int next)
        {
            long bytes = (long)next * sizeof(T);
            var p = (T*)PyMemory.Realloc(Ptr, (long)Capacity * sizeof(T), bytes, 16);
            new Span<T>(p + Capacity, next - Capacity).Clear();
            Ptr = p;
            Capacity = next;
        }

        public void Resize(int length)
        {
            if (length > Capacity) Reserve(length);
            if (length > Length) new Span<T>(Ptr + Length, length - Length).Clear();
            Length = length;
        }

        public void AddRange(T* items, int count)
        {
            if (count <= 0) return;
            if (Length + count > Capacity) Reserve(Length + count);
            Buffer.MemoryCopy(items, Ptr + Length, (long)(Capacity - Length) * sizeof(T), (long)count * sizeof(T));
            Length += count;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public int Add(in T value)
        {
            if (Length == Capacity) Reserve(Length + 1);
            Ptr[Length] = value;
            return Length++;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Clear() => Length = 0;

        public void RemoveAtSwapBack(int i)
        {
            Length--;
            if (i != Length) Ptr[i] = Ptr[Length];
        }

        public void CopyFrom(in Buf<T> other)
        {
            Resize(other.Length);
            if (other.Length > 0)
                Buffer.MemoryCopy(other.Ptr, Ptr, (long)Capacity * sizeof(T), (long)other.Length * sizeof(T));
        }

        public void Dispose()
        {
            PyMemory.Free(Ptr);
            Ptr = null;
            Length = 0;
            Capacity = 0;
        }
    }
}
