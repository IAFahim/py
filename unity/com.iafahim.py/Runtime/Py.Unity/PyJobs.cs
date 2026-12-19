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

        public static JobHandle ScheduleStep(World* world, int workers = 0, JobHandle dependsOn = default)
        {
            if (workers > World.MaxWorkers) workers = World.MaxWorkers;
            int most = workers > 0 ? workers : Workers;
            if (most < 2) return new PyStepJob { World = world }.Schedule(dependsOn);
            dependsOn = new PyOpenJob { World = world, Workers = workers, Most = most }.Schedule(dependsOn);
            return new PyJoinJob { World = world }.Schedule(most, 1, dependsOn);
        }
    }
}
