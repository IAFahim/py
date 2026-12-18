using System;
using System.Runtime.InteropServices;
using System.Threading;
using Unity.Scripting.LifecycleManagement;

namespace Py
{
    [NoAutoStaticsCleanup]
    public static unsafe class PyMemory
    {
        const int Header = 16;

        static delegate* unmanaged[Cdecl]<nuint, nuint, void*> allocate;
        static delegate* unmanaged[Cdecl]<void*, void> release;
        static long live;

        public static long Live => Interlocked.Read(ref live);

        public static bool Custom => allocate != null;

        public static bool SetAllocator(delegate* unmanaged[Cdecl]<nuint, nuint, void*> alloc, delegate* unmanaged[Cdecl]<void*, void> free)
        {
            if ((alloc == null) != (free == null)) return false;
            allocate = alloc;
            release = free;
            return true;
        }

        public static void ResetAllocator()
        {
            allocate = null;
            release = null;
        }

        static int Pad(int alignment) => alignment > Header ? alignment : Header;

        public static void* Alloc(long bytes, int alignment)
        {
            var a = allocate;
            var f = release;
            int pad = Pad(alignment);
            byte* raw = a == null ? (byte*)Marshal.AllocHGlobal(new IntPtr(bytes + pad)) : (byte*)a((nuint)(bytes + pad), (nuint)pad);
            if (raw == null) throw new OutOfMemoryException();
            byte* p = raw + pad;
            ((long*)p)[-2] = pad;
            ((void**)p)[-1] = f;
            Interlocked.Increment(ref live);
            return p;
        }

        public static void* Realloc(void* p, long oldBytes, long bytes, int alignment)
        {
            if (p == null) return Alloc(bytes, alignment);
            long pad = ((long*)p)[-2];
            if (allocate == null && ((void**)p)[-1] == null)
            {
                byte* raw = (byte*)Marshal.ReAllocHGlobal((IntPtr)((byte*)p - pad), new IntPtr(bytes + pad));
                return raw + pad;
            }
            void* q = Alloc(bytes, alignment);
            Buffer.MemoryCopy(p, q, bytes, oldBytes < bytes ? oldBytes : bytes);
            Free(p);
            return q;
        }

        public static void Free(void* p)
        {
            if (p == null) return;
            byte* raw = (byte*)p - ((long*)p)[-2];
            var f = (delegate* unmanaged[Cdecl]<void*, void>)((void**)p)[-1];
            if (f == null) Marshal.FreeHGlobal((IntPtr)raw);
            else f(raw);
            Interlocked.Decrement(ref live);
        }
    }
}
