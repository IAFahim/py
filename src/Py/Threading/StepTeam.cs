using System.Runtime.InteropServices;
using System.Threading;

namespace Py
{
    [StructLayout(LayoutKind.Explicit, Size = 192)]
    public struct StepTeam
    {
        const long Taken = -1L;

        [FieldOffset(0)] internal long Claims;
        [FieldOffset(64)] internal int Finished;
        [FieldOffset(128)] internal int Closed;
        [FieldOffset(132)] internal int Arrived;
        [FieldOffset(136)] internal int Sleepers;
        [FieldOffset(140)] internal int Away;
        [FieldOffset(144)] internal int Failed;

        internal static unsafe void Init(StepShared* s)
        {
            s->Team.Claims = Taken;
            s->Team.Closed = 1;
        }

        internal static unsafe void Open(StepShared* s)
        {
            StepPool.Forget(s);
            Interlocked.Exchange(ref s->Team.Claims, Taken);
            s->Team.Finished = 0;
            s->Team.Arrived = 0;
            s->Team.Sleepers = 0;
            s->Team.Away = 0;
            s->Team.Failed = 0;
            Interlocked.Exchange(ref s->Team.Closed, 0);
        }

        internal static unsafe void Close(StepShared* s)
        {
            Interlocked.Exchange(ref s->Team.Claims, Taken);
            Interlocked.Exchange(ref s->Team.Closed, 1);
            if (Volatile.Read(ref s->Team.Sleepers) > 0) StepPool.Wake();
        }

        internal static unsafe bool Idle(StepShared* s) =>
            Volatile.Read(ref s->Team.Claims) == Taken && Volatile.Read(ref s->Team.Closed) == 0;

        internal static unsafe void Phase(StepShared* s, int phase)
        {
            int workers = s->Workers;
            s->Phase = phase;
            if (workers == 1)
            {
                StepShared.Run(s, phase, 0);
                return;
            }
            s->Team.Finished = 0;
            Interlocked.Exchange(ref s->Team.Claims, workers == World.MaxWorkers ? 0L : Taken << workers);
            if (Volatile.Read(ref s->Team.Sleepers) > 0) StepPool.Wake();
            int others = workers;
            for (int id = Claim(s, 0); id >= 0; id = Claim(s, 0))
            {
                StepShared.Run(s, phase, id);
                others--;
            }
            for (int spins = 0; Volatile.Read(ref s->Team.Finished) != others; spins++) StepPool.Pause(spins);
            Interlocked.MemoryBarrier();
            if (Volatile.Read(ref s->Team.Failed) != 0) StepPool.Fail(s);
        }

        internal static unsafe void Follow(StepShared* s, int want)
        {
            want &= World.MaxWorkers - 1;
            int spins = 0;
            while (Volatile.Read(ref s->Team.Closed) == 0)
            {
                int id = Claim(s, want);
                if (id < 0)
                {
                    if (!StepPool.Wait(s, spins++)) return;
                    continue;
                }
                bool ran = false;
                try
                {
                    StepPool.Run(s, id);
                    ran = true;
                }
                finally
                {
                    if (!ran) Volatile.Write(ref s->Team.Failed, 1);
                    Interlocked.Increment(ref s->Team.Finished);
                }
                spins = 0;
            }
        }

        internal static unsafe int Help(StepShared* s)
        {
            if (Volatile.Read(ref s->Team.Closed) != 0) return -1;
            int id = Claim(s, 0);
            if (id < 0) return Volatile.Read(ref s->Team.Closed) != 0 ? -1 : 0;
            bool ran = false;
            try
            {
                StepPool.Run(s, id);
                ran = true;
            }
            finally
            {
                if (!ran) Volatile.Write(ref s->Team.Failed, 1);
                Interlocked.Increment(ref s->Team.Finished);
            }
            return 1;
        }

        static unsafe int Claim(StepShared* s, int want)
        {
            long taken = Volatile.Read(ref s->Team.Claims);
            while (taken != Taken)
            {
                int id = (taken >> want & 1L) == 0L ? want : M.TrailingZeros(~(ulong)taken);
                long seen = Interlocked.CompareExchange(ref s->Team.Claims, taken | 1L << id, taken);
                if (seen == taken) return id;
                taken = seen;
            }
            return -1;
        }
    }
}
