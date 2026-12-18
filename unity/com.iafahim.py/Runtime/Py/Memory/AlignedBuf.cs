using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py
{
    public unsafe struct AlignedBuf<T> : IDisposable where T : unmanaged
    {
        public const int Alignment = 64;
        public T* Ptr;
        public int Length;
        public int Capacity;
        IntPtr raw;

        public AlignedBuf(int capacity)
        {
            Ptr = null;
            Length = 0;
            Capacity = 0;
            raw = IntPtr.Zero;
            if (capacity > 0) Reserve(capacity);
        }

        public readonly ref T this[int i]
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => ref Ptr[i];
        }

        public void Reserve(int capacity)
        {
            if (capacity <= Capacity) return;
            int next = Capacity == 0 ? 16 : Capacity;
            while (next < capacity) next *= 2;
            long bytes = (long)next * sizeof(T);
            var fresh = (IntPtr)PyMemory.Alloc(bytes + Alignment, Alignment);
            var p = (T*)(((long)fresh + Alignment - 1) & ~(long)(Alignment - 1));
            if (Length > 0) Buffer.MemoryCopy(Ptr, p, bytes, (long)Length * sizeof(T));
            new Span<byte>((byte*)p + (long)Length * sizeof(T), (int)(bytes - (long)Length * sizeof(T))).Clear();
            if (raw != IntPtr.Zero) PyMemory.Free((void*)raw);
            raw = fresh;
            Ptr = p;
            Capacity = next;
        }

        public void Resize(int length)
        {
            if (length > Capacity) Reserve(length);
            Length = length;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Clear() => Length = 0;

        public void Dispose()
        {
            if (raw != IntPtr.Zero) PyMemory.Free((void*)raw);
            raw = IntPtr.Zero;
            Ptr = null;
            Length = 0;
            Capacity = 0;
        }
    }
}
