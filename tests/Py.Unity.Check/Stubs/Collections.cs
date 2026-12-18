using System;
using System.Runtime.InteropServices;

namespace Unity.Collections
{
    public enum Allocator
    {
        Invalid,
        None,
        Temp,
        TempJob,
        Persistent
    }

    [AttributeUsage(AttributeTargets.Field | AttributeTargets.Parameter)]
    public sealed class ReadOnlyAttribute : Attribute
    {
    }

    public unsafe struct NativeArray<T> : IDisposable where T : unmanaged
    {
        T* buffer;
        int length;

        public NativeArray(int length, Allocator allocator)
        {
            buffer = (T*)Marshal.AllocHGlobal(length * sizeof(T));
            new Span<T>(buffer, length).Clear();
            this.length = length;
        }

        public NativeArray(T[] items, Allocator allocator) : this(items.Length, allocator)
        {
            for (int i = 0; i < items.Length; i++) buffer[i] = items[i];
        }

        NativeArray(T* view, int length)
        {
            buffer = view;
            this.length = length;
        }

        public readonly int Length => length;
        public readonly bool IsCreated => buffer != null;

        public T this[int index]
        {
            readonly get => buffer[index];
            set => buffer[index] = value;
        }

        public readonly NativeArray<T> GetSubArray(int start, int count) => new NativeArray<T>(buffer + start, count);

        public void Dispose()
        {
            if (buffer != null) Marshal.FreeHGlobal((IntPtr)buffer);
            buffer = null;
            length = 0;
        }
    }
}

namespace Unity.Collections
{
    public unsafe struct NativeList<T> : IDisposable where T : unmanaged
    {
        T* buffer;
        int length;
        int capacity;

        public NativeList(int initialCapacity, Allocator allocator)
        {
            capacity = initialCapacity < 1 ? 1 : initialCapacity;
            buffer = (T*)Marshal.AllocHGlobal(capacity * sizeof(T));
            length = 0;
        }

        public readonly int Length => length;
        public readonly int Capacity => capacity;
        public readonly bool IsCreated => buffer != null;

        public T this[int index]
        {
            readonly get => buffer[index];
            set => buffer[index] = value;
        }

        public void Add(in T value)
        {
            if (length == capacity)
            {
                capacity *= 2;
                buffer = (T*)Marshal.ReAllocHGlobal((IntPtr)buffer, (IntPtr)(capacity * sizeof(T)));
            }
            buffer[length++] = value;
        }

        public void Clear() => length = 0;

        public void Dispose()
        {
            if (buffer != null) Marshal.FreeHGlobal((IntPtr)buffer);
            buffer = null;
            length = 0;
            capacity = 0;
        }
    }
}

namespace Unity.Collections.LowLevel.Unsafe
{
    [AttributeUsage(AttributeTargets.Field)]
    public sealed class NativeDisableUnsafePtrRestrictionAttribute : Attribute
    {
    }

    public static unsafe class UnsafeUtility
    {
        public static ref T As<U, T>(ref U from) where U : unmanaged where T : unmanaged
        {
            fixed (U* p = &from) return ref *(T*)p;
        }

        public static void* Malloc(long size, int alignment, Allocator allocator) => (void*)Marshal.AllocHGlobal((IntPtr)size);

        public static void Free(void* memory, Allocator allocator) => Marshal.FreeHGlobal((IntPtr)memory);
    }
}

namespace Unity.Burst
{
    [AttributeUsage(AttributeTargets.Struct | AttributeTargets.Class | AttributeTargets.Method)]
    public sealed class BurstCompileAttribute : Attribute
    {
    }
}

namespace Unity.Burst.Intrinsics
{
    public struct v128
    {
        public ulong ULong0;
        public ulong ULong1;
    }
}

namespace Unity.Jobs
{
    public struct JobHandle
    {
        public void Complete()
        {
        }
    }

    public interface IJob
    {
        void Execute();
    }

    public static class IJobExtensions
    {
        public static JobHandle Schedule<T>(this T jobData, JobHandle dependsOn = default) where T : struct, IJob
        {
            jobData.Execute();
            return dependsOn;
        }
    }
}
