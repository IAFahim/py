using System;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;

namespace Py
{
    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    unsafe struct StepHelpJob : IJobParallelFor
    {
        [NativeDisableUnsafePtrRestriction] public StepShared* Shared;

        public void Execute(int index) => StepTeam.Follow(Shared, index + 1);
    }

    static unsafe class StepPool
    {
        static JobHandle* Handle(StepShared* s) => (JobHandle*)s->Host;

        public static void Begin(StepShared* s, int workers)
        {
            StepTeam.Open(s);
            *Handle(s) = default;
            if (JobsUtility.IsExecutingJob) return;
            *Handle(s) = new StepHelpJob { Shared = s }.Schedule(workers - 1, 1);
            JobHandle.ScheduleBatchedJobs();
        }

        public static void End(StepShared* s)
        {
            StepTeam.Close(s);
            Handle(s)->Complete();
        }

        public static void Run(StepShared* s, int id) => StepShared.Run(s, s->Phase, id);

        public static void Forget(StepShared* s)
        {
        }

        public static void Fail(StepShared* s) => throw new InvalidOperationException("py: a worker failed during the step");

        public static void Wake()
        {
        }

        public static void Pause(int spins) => Common.Pause();

        public static bool Wait(StepShared* s, int spins)
        {
            int budget = StepHelpers.IdleSpins;
            if (budget >= 0 && spins >= budget) return false;
            Common.Pause();
            return true;
        }
    }

    public static class StepHelpers
    {
        public const int DefaultIdleSpins = 16384;

        struct IdleKey
        {
        }

        static readonly SharedStatic<int> Idle = SharedStatic<int>.GetOrCreate<IdleKey>();

        public static int IdleSpins
        {
            get
            {
                int stored = Idle.Data;
                return stored == 0 ? DefaultIdleSpins : stored < 0 ? -1 : stored - 1;
            }
            set => Idle.Data = value < 0 ? int.MinValue : value == int.MaxValue ? value : value + 1;
        }
    }
}
