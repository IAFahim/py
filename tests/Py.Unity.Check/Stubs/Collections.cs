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
    public static class NativeSortExtension
    {
        public static unsafe void Sort<T>(T* values, int length) where T : unmanaged, IComparable<T>
        {
            for (int i = 1; i < length; i++)
            {
                var value = values[i];
                int at = i;
                while (at > 0 && value.CompareTo(values[at - 1]) < 0)
                {
                    values[at] = values[at - 1];
                    at--;
                }
                values[at] = value;
            }
        }

        public static unsafe void Sort<T>(this NativeList<T> list) where T : unmanaged, IComparable<T> =>
            Sort(list.buffer, list.Length);
    }

    public unsafe struct NativeList<T> : IDisposable where T : unmanaged
    {
        internal T* buffer;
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

        public NativeList(Allocator allocator) : this(1, allocator)
        {
        }

        public readonly NativeArray<T> AsArray() => new NativeArray<T>(length, Allocator.Temp);

        public void AddRange(NativeArray<T> items)
        {
            for (int i = 0; i < items.Length; i++) Add(items[i]);
        }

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

        public static void* MallocTracked(long size, int alignment, Allocator allocator, int callstacksToSkip)
        {
            byte* raw = (byte*)Marshal.AllocHGlobal((IntPtr)(size + alignment + 8));
            byte* p = (byte*)(((long)raw + 8 + alignment - 1) / alignment * alignment);
            ((byte**)p)[-1] = raw;
            return p;
        }

        public static void FreeTracked(void* memory, Allocator allocator) => Marshal.FreeHGlobal((IntPtr)((byte**)memory)[-1]);
    }
}

namespace Unity.Burst
{
    [AttributeUsage(AttributeTargets.Struct | AttributeTargets.Class | AttributeTargets.Method)]
    public sealed class BurstCompileAttribute : Attribute
    {
        public bool CompileSynchronously { get; set; }

        public BurstCompileAttribute()
        {
        }

        public BurstCompileAttribute(FloatPrecision floatPrecision, FloatMode floatMode)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Method)]
    public sealed class BurstDiscardAttribute : Attribute
    {
    }

    public enum FloatMode
    {
        Default,
        Strict
    }

    public enum FloatPrecision
    {
        Standard,
        High
    }

    public readonly unsafe struct SharedStatic<T> where T : unmanaged
    {
        static class Slot<TContext>
        {
            public static readonly IntPtr Memory = Make();

            static IntPtr Make()
            {
                var p = Marshal.AllocHGlobal(sizeof(T));
                *(T*)p = default;
                return p;
            }
        }

        readonly T* data;

        SharedStatic(T* data) => this.data = data;

        public ref T Data => ref *data;

        public static SharedStatic<T> GetOrCreate<TContext>(uint alignment = 0) => new SharedStatic<T>((T*)Slot<TContext>.Memory);
    }
}

namespace Unity.Burst.Intrinsics
{
    public static class Common
    {
        public static void Pause() => System.Threading.Thread.SpinWait(1);
    }

    public struct v128
    {
        public ulong ULong0;
        public ulong ULong1;
    }
}

namespace Unity.Jobs
{
    public unsafe struct JobHandle
    {
        static readonly System.Collections.Concurrent.ConcurrentDictionary<long, System.Threading.Tasks.Task> Running = new System.Collections.Concurrent.ConcurrentDictionary<long, System.Threading.Tasks.Task>();
        static long last;

        long work;

        internal static JobHandle Start(System.Threading.Tasks.Task task)
        {
            long id = System.Threading.Interlocked.Increment(ref last);
            Running[id] = task;
            return new JobHandle { work = id };
        }

        public static void ScheduleBatchedJobs()
        {
        }

        public static JobHandle CombineDependencies(JobHandle first, JobHandle second, JobHandle third)
        {
            first.Complete();
            second.Complete();
            third.Complete();
            return default;
        }

        public void Complete()
        {
            if (work == 0 || !Running.TryGetValue(work, out var task)) return;
            task.Wait();
            Running.TryRemove(work, out _);
            work = 0;
        }
    }

    public interface IJobParallelFor
    {
        void Execute(int index);
    }

    public static class IJobParallelForExtensions
    {
        public static JobHandle Schedule<T>(this T jobData, int arrayLength, int innerloopBatchCount, JobHandle dependsOn = default) where T : struct, IJobParallelFor
        {
            dependsOn.Complete();
            return JobHandle.Start(System.Threading.Tasks.Task.Run(() => System.Threading.Tasks.Parallel.For(0, arrayLength, jobData.Execute)));
        }
    }

    public interface IJob
    {
        void Execute();
    }

    public static class IJobExtensions
    {
        public static void Run<T>(this T jobData) where T : struct, IJob => jobData.Execute();

        public static JobHandle Schedule<T>(this T jobData, JobHandle dependsOn = default) where T : struct, IJob
        {
            dependsOn.Complete();
            jobData.Execute();
            return default;
        }
    }
}

namespace Unity.Jobs.LowLevel.Unsafe
{
    public static class JobsUtility
    {
        public static bool IsExecutingJob => false;

        public static int ThreadIndex => 0;

        public static int JobWorkerCount => Environment.ProcessorCount - 1;
    }
}
