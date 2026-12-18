using System;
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
        static Exception? failure;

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
            failure = null;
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

        public static void Fail() => throw new InvalidOperationException("py: a worker failed during the step", failure);

        public static void Wake()
        {
            lock (Sleep) Monitor.PulseAll(Sleep);
        }

        public static void Pause(int spins)
        {
            if (spins < 64) Thread.SpinWait(16);
            else Thread.Yield();
        }

        public static void Wait(StepShared* s, int spins)
        {
            if (spins < 160)
            {
                Pause(spins);
                return;
            }
            Interlocked.Increment(ref s->Team.Sleepers);
            lock (Sleep)
            {
                while (StepTeam.Idle(s)) Monitor.Wait(Sleep);
            }
            Interlocked.Decrement(ref s->Team.Sleepers);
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
                catch (Exception e)
                {
                    Interlocked.CompareExchange(ref failure, e, null);
                }
                Interlocked.Decrement(ref s->Team.Away);
            }
        }
    }
}
