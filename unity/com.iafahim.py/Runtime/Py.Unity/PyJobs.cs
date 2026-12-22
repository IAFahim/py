using Unity.Burst;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;

namespace Py.Unity
{
    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyStepJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;

        public void Execute() => World->Step();
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyOpenJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        public int Workers;
        public int Most;

        public void Execute() => Py.World.Open(World, Workers > 0 ? Workers : World->WorkersFor(Most));
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyJoinJob : IJobParallelFor
    {
        [NativeDisableUnsafePtrRestriction] public World* World;

        public void Execute(int index) => Py.World.Join(World);
    }

    public static unsafe class PyJobs
    {
        public static int Workers
        {
            get
            {
                int workers = JobsUtility.JobWorkerCount + 1;
                return workers > World.MaxWorkers ? World.MaxWorkers : workers;
            }
        }

        public static int Team(int workers) => Team(workers, JobsUtility.JobWorkerCount);

        public static int Team(int workers, int jobWorkers)
        {
            if (workers > 0) return workers > World.MaxWorkers ? World.MaxWorkers : workers;
            int spare = workers == 0 ? 1 : workers == int.MinValue ? int.MaxValue : -workers;
            int team = spare >= jobWorkers ? 1 : jobWorkers - spare;
            return team > World.MaxWorkers ? World.MaxWorkers : team;
        }

        public static JobHandle ScheduleStep(World* world, int workers = 0, JobHandle dependsOn = default)
        {
            int most = Team(workers);
            if (most < 2) return new PyStepJob { World = world }.Schedule(dependsOn);
            dependsOn = new PyOpenJob { World = world, Workers = workers > 0 ? most : 0, Most = most }.Schedule(dependsOn);
            return new PyJoinJob { World = world }.Schedule(most, 1, dependsOn);
        }
    }
}
