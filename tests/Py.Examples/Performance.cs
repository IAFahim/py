using Py;

namespace Py.Examples;

public static class Performance
{
    public static (ulong Digest, int Awake) Tuned(int ticks, int workers)
    {
        var world = DeterministicLoop.Build();
        try
        {
            world.Solver.PersistentContacts = true;
            world.Solver.SleepVelocity = 0.05f;
            world.Solver.SleepTime = 0.5f;
            for (int t = 0; t < ticks; t++) world.Step(world.WorkersFor(workers));
            return (world.Digest(), world.AwakeCount);
        }
        finally
        {
            world.Dispose();
        }
    }

    public static World Raft(int count)
    {
        var world = World.Create(count + 8);
        int box = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        for (int i = 0; i < count; i++)
        {
            var at = new V3((i % 16) * 1.5f, 0.3f + (i % 3) * 0.1f, (i / 16) * 1.5f);
            world.AddDynamic(box, new Pose(Q.Identity, at), 400f + (i % 5) * 50f, Filter.Default);
        }

        world.UpdateBroadphase();
        return world;
    }

    public static VolumeSet Lake()
    {
        var volumes = VolumeSet.Create();
        volumes.Water.Add(new WaterVolume { Region = new Aabb(new V3(-100f), new V3(100f, 2f, 100f)), Up = V3.Up, Density = 1000f, LinearDrag = 2f, AngularDrag = 2f, Filter = Filter.Default });
        return volumes;
    }

    public static void ApplyOnFourThreads(in VolumeSet volumes, ref World world)
    {
        VolumeJob job = volumes.Job(world);
        int n = world.Bodies.Length;
        Parallel.For(0, 4, k => VolumeKernels.ApplyRange(job, k * n / 4, (k + 1) * n / 4));
    }

    public static bool RangesMatchOneCall(int count, int ticks)
    {
        var a = Raft(count);
        var b = Raft(count);
        var volumes = Lake();
        try
        {
            for (int t = 0; t < ticks; t++)
            {
                volumes.Apply(ref a);
                ApplyOnFourThreads(volumes, ref b);
                a.Step();
                b.Step();
                if (a.Digest() != b.Digest()) return false;
            }

            return true;
        }
        finally
        {
            volumes.Dispose();
            a.Dispose();
            b.Dispose();
        }
    }
}
