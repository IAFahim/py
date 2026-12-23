using System;
using System.Runtime.InteropServices;
using System.Threading;

namespace Py
{
    static unsafe class StepPool
    {
        static readonly object Gate = new object();
        static readonly object Sleep = new object();
        static Thread[] threads = new Thread[0];
        static SemaphoreSlim[] signals = new SemaphoreSlim[0];
        static StepShared* current;

        public static void Begin(StepShared* s, int workers)
        {
            Monitor.Enter(Gate);
            try
            {
                if (threads.Length < workers - 1) Grow(workers - 1);
            }
            catch
            {
                Monitor.Exit(Gate);
                throw;
            }
            StepTeam.Open(s);
            s->Team.Away = workers - 1;
            current = s;
            for (int t = 0; t < workers - 1; t++) signals[t].Release();
        }

        public static void End(StepShared* s)
        {
            StepTeam.Close(s);
            for (int t = 0; t < s->Workers - 1; t++)
                if (signals[t].Wait(0)) Interlocked.Decrement(ref s->Team.Away);
            for (int spins = 0; Volatile.Read(ref s->Team.Away) != 0; spins++) Pause(spins);
            current = null;
            Monitor.Exit(Gate);
        }

        public static void Run(StepShared* s, int id)
        {
            try
            {
                StepShared.Run(s, s->Phase, id);
            }
            catch (Exception e)
            {
                long kept = (long)GCHandle.ToIntPtr(GCHandle.Alloc(e));
                if (Interlocked.CompareExchange(ref s->Host[0], kept, 0L) != 0L) GCHandle.FromIntPtr((IntPtr)kept).Free();
                throw;
            }
        }

        public static void Fail(StepShared* s) => throw new InvalidOperationException("py: a worker failed during the step", Take(s));

        public static void Forget(StepShared* s)
        {
            if (Volatile.Read(ref s->Host[0]) != 0L) Take(s);
        }

        static Exception? Take(StepShared* s)
        {
            long kept = Interlocked.Exchange(ref s->Host[0], 0L);
            if (kept == 0L) return null;
            var handle = GCHandle.FromIntPtr((IntPtr)kept);
            var e = (Exception?)handle.Target;
            handle.Free();
            return e;
        }

        public static void Wake()
        {
            lock (Sleep) Monitor.PulseAll(Sleep);
        }

        public static void Pause(int spins)
        {
            if (spins < 64) Thread.SpinWait(16);
            else Thread.Yield();
        }

        public static bool Wait(StepShared* s, int spins)
        {
            if (spins < 160)
            {
                Pause(spins);
                return true;
            }
            Interlocked.Increment(ref s->Team.Sleepers);
            lock (Sleep)
            {
                while (StepTeam.Idle(s)) Monitor.Wait(Sleep);
            }
            Interlocked.Decrement(ref s->Team.Sleepers);
            return true;
        }

        static void Grow(int count)
        {
            var t = new Thread[count];
            var sg = new SemaphoreSlim[count];
            for (int i = 0; i < threads.Length; i++)
            {
                t[i] = threads[i];
                sg[i] = signals[i];
            }
            for (int i = threads.Length; i < count; i++)
            {
                sg[i] = new SemaphoreSlim(0);
                int id = i + 1;
                var signal = sg[i];
                t[i] = new Thread(() => Loop(signal, id)) { IsBackground = true, Name = "py step " + id };
            }
            int old = threads.Length;
            threads = t;
            signals = sg;
            for (int i = old; i < count; i++) t[i].Start();
        }

        static void Loop(SemaphoreSlim signal, int id)
        {
            while (true)
            {
                signal.Wait();
                var s = current;
                try
                {
                    StepTeam.Follow(s, id);
                }
                catch
                {
                }
                Interlocked.Decrement(ref s->Team.Away);
            }
        }
    }
}
