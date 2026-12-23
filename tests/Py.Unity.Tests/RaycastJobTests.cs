using System.Runtime.InteropServices;
using Py.Unity;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class RaycastJobTests
{
    static World Pile(bool dynamics)
    {
        var w = World.Create(512);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        w.AddStatic(w.Shapes.AddBox(V3.Zero, new V3(20f, 1f, 20f), Q.Identity), new Pose(Q.Identity, new V3(0f, -1f, 0f)), Filter.Default);
        if (dynamics)
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
            for (int i = 0; i < 300; i++)
                w.AddDynamic(i % 3 == 0 ? ball : box, new Pose(Q.Identity, new V3(i % 10 - 5f, 0.5f + i / 100, i / 10 % 10 - 5f)), 1f, Filter.Default);
            for (int t = 0; t < 30; t++) w.Step();
        }
        w.UpdateBroadphase();
        return w;
    }

    static void Rays(RayCastInput* rays, int count, int seed)
    {
        var rng = new System.Random(seed);
        for (int i = 0; i < count; i++)
        {
            var origin = new V3((float)rng.NextDouble() * 16f - 8f, (float)rng.NextDouble() * 6f + 0.2f, (float)rng.NextDouble() * 16f - 8f);
            var direction = new V3((float)rng.NextDouble() - 0.5f, -(float)rng.NextDouble() - 0.1f, (float)rng.NextDouble() - 0.5f);
            float length = MathF.Sqrt(M.Dot(direction, direction));
            rays[i] = new RayCastInput
            {
                Origin = origin,
                Direction = direction * (1f / length),
                MaxDistance = 0.5f + (float)rng.NextDouble() * 12f,
                Filter = Filter.Default,
                IgnoreBody = rng.Next(4) == 0 ? rng.Next(300) : -1
            };
        }
    }

    static void Same(RayCastHit* expected, RayCastHit* actual, int count)
    {
        for (int i = 0; i < count; i++)
        {
            ref var a = ref expected[i];
            ref var b = ref actual[i];
            Assert.Equal(a.Body, b.Body);
            Assert.Equal(a.SubKey, b.SubKey);
            Assert.Equal(a.Material, b.Material);
            Assert.Equal(Bits(a.Distance), Bits(b.Distance));
            Assert.Equal((Bits(a.Point.x), Bits(a.Point.y), Bits(a.Point.z)), (Bits(b.Point.x), Bits(b.Point.y), Bits(b.Point.z)));
            Assert.Equal((Bits(a.Normal.x), Bits(a.Normal.y), Bits(a.Normal.z)), (Bits(b.Normal.x), Bits(b.Normal.y), Bits(b.Normal.z)));
            Assert.Equal((Bits(a.PointVelocity.x), Bits(a.PointVelocity.y), Bits(a.PointVelocity.z)), (Bits(b.PointVelocity.x), Bits(b.PointVelocity.y), Bits(b.PointVelocity.z)));
        }
    }

    static int Bits(float f) => System.BitConverter.SingleToInt32Bits(f);

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(7)]
    public void ScheduledRaycastsKeepTheBlockOrderOverManyMeshes(int batch)
    {
        const int count = 64;
        var w = World.Create(64);
        var quad = new[] { new V3(-10f, 0f, -10f), new V3(10f, 0f, -10f), new V3(10f, 0f, 10f), new V3(-10f, 0f, 10f) };
        var tris = new[] { 0, 2, 1, 0, 3, 2 };
        int mesh = w.Shapes.AddMesh(quad, tris);
        for (int i = 0; i < 8; i++) w.AddStatic(mesh, Pose.Identity, Filter.Default);
        w.AddKinematic(mesh, Pose.Identity, Filter.Default);
        w.UpdateBroadphase();
        var rays = (RayCastInput*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastInput));
        var expected = (RayCastHit*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastHit));
        var actual = (RayCastHit*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastHit));
        try
        {
            var rng = new System.Random(5);
            for (int i = 0; i < count; i++)
                rays[i] = new RayCastInput
                {
                    Origin = new V3((float)rng.NextDouble() * 16f - 8f, 3f, (float)rng.NextDouble() * 16f - 8f),
                    Direction = new V3(0f, -1f, 0f),
                    MaxDistance = 7f,
                    Filter = Filter.Default,
                    IgnoreBody = -1
                };
            w.CastRays(rays, expected, 0, count);
            PyJobs.ScheduleRaycasts(&w, rays, actual, count, batch).Complete();
            Same(expected, actual, count);
        }
        finally
        {
            NativeMemory.Free(rays);
            NativeMemory.Free(expected);
            NativeMemory.Free(actual);
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(true, 64)]
    [InlineData(true, 7)]
    [InlineData(true, 1)]
    [InlineData(true, 0)]
    [InlineData(false, 64)]
    [InlineData(false, 4)]
    public void ScheduledRaycastsMatchOneCall(bool dynamics, int batch)
    {
        const int count = 1001;
        var w = Pile(dynamics);
        var rays = (RayCastInput*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastInput));
        var expected = (RayCastHit*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastHit));
        var actual = (RayCastHit*)NativeMemory.AllocZeroed(count, (nuint)sizeof(RayCastHit));
        try
        {
            Rays(rays, count, 17 + batch);
            w.CastRays(rays, expected, 0, count);
            PyJobs.ScheduleRaycasts(&w, rays, actual, count, batch).Complete();
            Same(expected, actual, count);
            int hits = 0;
            for (int i = 0; i < count; i++) hits += expected[i].Body >= 0 ? 1 : 0;
            Assert.InRange(hits, count / 4, count);
        }
        finally
        {
            NativeMemory.Free(rays);
            NativeMemory.Free(expected);
            NativeMemory.Free(actual);
            w.Dispose();
        }
    }
}
