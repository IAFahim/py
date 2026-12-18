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

        public void Execute() => Py.World.Open(World, Workers);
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

        public static JobHandle ScheduleStep(World* world, int workers, JobHandle dependsOn = default)
        {
            if (workers < 2) return new PyStepJob { World = world }.Schedule(dependsOn);
            dependsOn = new PyOpenJob { World = world, Workers = workers }.Schedule(dependsOn);
            return new PyJoinJob { World = world }.Schedule(workers, 1, dependsOn);
        }
    }
}
