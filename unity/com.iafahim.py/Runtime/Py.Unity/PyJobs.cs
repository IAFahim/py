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

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyRaycastJob : IJobParallelFor
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public RayCastInput* Inputs;
        [NativeDisableUnsafePtrRestriction] public RayCastHit* Hits;
        public int Count;
        public int Batch;

        public void Execute(int index)
        {
            int start = index * Batch;
            int end = Count - start > Batch ? start + Batch : Count;
            World->CastRays(Inputs, Hits, start, end - start);
        }
    }

    public static unsafe class PyJobs
    {
        public const int RayBatch = 64;

        public static JobHandle ScheduleRaycasts(World* world, RayCastInput* inputs, RayCastHit* hits, int count, int batch = RayBatch, JobHandle dependsOn = default)
        {
            if (count <= 0) return dependsOn;
            if (batch < 1) batch = RayBatch;
            batch = (int)(((long)batch + World.RayBlock - 1) / World.RayBlock * World.RayBlock);
            int jobs = (int)(((long)count + batch - 1) / batch);
            return new PyRaycastJob { World = world, Inputs = inputs, Hits = hits, Count = count, Batch = batch }.Schedule(jobs, 1, dependsOn);
        }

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
