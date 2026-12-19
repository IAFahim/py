using Py;

namespace Py.Examples;

public readonly record struct ShoveInput(int Body, V3 Shove)
{
    public static ShoveInput None => new ShoveInput(-1, V3.Zero);
}

public static unsafe class DeterministicLoop
{
    public const float Dt = 1f / 60f;

    public static World Build()
    {
        var world = World.Create(256);
        world.FixedDelta = Dt;
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, Filter.Default);
        int crate = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        for (int i = 0; i < 32; i++)
        {
            var at = new V3((i % 4) * 1.1f, 0.5f + (i / 4) * 1.05f, 0f);
            world.AddDynamic(crate, new Pose(Q.Identity, at), 1f, Filter.Default);
        }

        return world;
    }

    public static ShoveInput Script(long tick) =>
        tick % 30 == 0 ? new ShoveInput(1 + (int)(tick / 30 % 32), new V3(0f, 4f, 2f)) : ShoveInput.None;

    public static void Apply(ref World world, in ShoveInput input)
    {
        if (input.Body >= 0) world.AddPush(new Push { Body = input.Body, VelocityChange = input.Shove });
    }

    public static ulong Run(int ticks, int workers)
    {
        var world = Build();
        try
        {
            for (int i = 0; i < ticks; i++)
            {
                Apply(ref world, Script(world.Tick));
                world.Step(workers);
            }

            return world.Digest();
        }
        finally
        {
            world.Dispose();
        }
    }

    public static bool ReplayMatches(int ticks)
    {
        var world = Build();
        byte* saved = null;
        try
        {
            for (int i = 0; i < ticks / 2; i++)
            {
                Apply(ref world, Script(world.Tick));
                world.Step();
            }

            saved = (byte*)System.Runtime.InteropServices.NativeMemory.Alloc((nuint)world.SnapshotSize);
            world.Capture(saved);
            var digests = new ulong[ticks - ticks / 2];
            for (int i = 0; i < digests.Length; i++)
            {
                Apply(ref world, Script(world.Tick));
                world.Step();
                digests[i] = world.Digest();
            }

            world.Restore(saved);
            for (int i = 0; i < digests.Length; i++)
            {
                Apply(ref world, Script(world.Tick));
                world.Step();
                if (world.Digest() != digests[i]) return false;
            }

            return true;
        }
        finally
        {
            System.Runtime.InteropServices.NativeMemory.Free(saved);
            world.Dispose();
        }
    }

    public static long FirstDesync(ulong[] mine, ulong[] theirs, int every)
    {
        for (int t = 0; t < mine.Length; t += every)
            if (mine[t] != theirs[t]) return t;
        return -1;
    }
}

public static unsafe class Rollback
{
    public const int Stride = 256 * 1024;

    public static ulong Run(int ticks, int delay, out int rollbacks)
    {
        var world = DeterministicLoop.Build();
        var ring = TickRing.Create(64, Stride);
        var used = new ShoveInput[ticks];
        rollbacks = 0;
        try
        {
            for (long now = 0; now < ticks; now++)
            {
                long late = now - delay;
                if (late >= 0)
                {
                    var real = DeterministicLoop.Script(late);
                    bool wrong = late < now && real != used[late];
                    used[late] = real;
                    if (wrong)
                    {
                        Resimulate(ref world, ref ring, used, late, now);
                        rollbacks++;
                    }
                }

                if (late != now) used[now] = ShoveInput.None;
                Advance(ref world, ref ring, used[now]);
            }

            return world.Digest();
        }
        finally
        {
            ring.Dispose();
            world.Dispose();
        }
    }

    static void Advance(ref World world, ref TickRing ring, in ShoveInput input)
    {
        if (world.SnapshotSize > ring.Stride) throw new InvalidOperationException("snapshot is larger than the ring stride");
        world.Capture(ring.Begin(world.Tick));
        ring.Commit(world.Tick, world.SnapshotSize);
        DeterministicLoop.Apply(ref world, input);
        world.Step();
    }

    static void Resimulate(ref World world, ref TickRing ring, ShoveInput[] used, long from, long now)
    {
        world.Restore(ring.Get(from, out _));
        for (long t = from; t < now; t++) Advance(ref world, ref ring, used[t]);
    }
}
