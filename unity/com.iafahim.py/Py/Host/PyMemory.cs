using System;
using System.Threading;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;

namespace Py
{
    public static unsafe class PyMemory
    {
        struct LiveKey
        {
        }

        static readonly SharedStatic<long> Blocks = SharedStatic<long>.GetOrCreate<LiveKey>();

        public static long Live => Interlocked.Read(ref Blocks.Data);

        public static void* Alloc(long bytes, int alignment)
        {
            void* p = UnsafeUtility.MallocTracked(bytes, alignment > 16 ? alignment : 16, Allocator.Persistent, 0);
            Interlocked.Increment(ref Blocks.Data);
            return p;
        }

        public static void* Realloc(void* p, long oldBytes, long bytes, int alignment)
        {
            void* q = Alloc(bytes, alignment);
            if (p == null) return q;
            Buffer.MemoryCopy(p, q, bytes, oldBytes < bytes ? oldBytes : bytes);
            Free(p);
            return q;
        }

        public static void Free(void* p)
        {
            if (p == null) return;
            UnsafeUtility.FreeTracked(p, Allocator.Persistent);
            Interlocked.Decrement(ref Blocks.Data);
        }
    }
}
