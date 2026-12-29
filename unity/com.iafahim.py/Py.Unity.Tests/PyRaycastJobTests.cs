using System;
using NUnit.Framework;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;

namespace Py.Unity
{
    public unsafe class PyRaycastJobTests
    {
        const int Count = 777;

        static int Bits(float f) => *(int*)&f;

        static bool Same(in V3 a, in V3 b) => Bits(a.x) == Bits(b.x) && Bits(a.y) == Bits(b.y) && Bits(a.z) == Bits(b.z);

        static bool Same(in RayCastHit a, in RayCastHit b) =>
            a.Body == b.Body && a.SubKey == b.SubKey && a.Material == b.Material && Bits(a.Distance) == Bits(b.Distance) &&
            Same(a.Point, b.Point) && Same(a.Normal, b.Normal) && Same(a.PointVelocity, b.PointVelocity);

        [Test]
        public void ScheduledRaycastsMatchOneCallBitForBit()
        {
            var w = World.Create(256);
            long bytes = (long)Count * sizeof(RayCastHit);
            var rays = (RayCastInput*)UnsafeUtility.Malloc((long)Count * sizeof(RayCastInput), 16, Allocator.Persistent);
            var expected = (RayCastHit*)UnsafeUtility.Malloc(bytes, 16, Allocator.Persistent);
            var actual = (RayCastHit*)UnsafeUtility.Malloc(bytes, 16, Allocator.Persistent);
            try
            {
                int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
                w.AddStatic(w.Shapes.AddBox(V3.Zero, new V3(20f, 1f, 20f), Q.Identity), new Pose(Q.Identity, new V3(0f, -1f, 0f)), Filter.Default);
                for (int i = 0; i < 120; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(i % 10 - 5f, 0.5f + i / 40, i / 10 % 4 - 2f)), 1f, Filter.Default);
                for (int t = 0; t < 20; t++) w.Step();
                w.UpdateBroadphase();
                var rng = new Random(3);
                for (int i = 0; i < Count; i++)
                {
                    var direction = new V3((float)rng.NextDouble() - 0.5f, -1f, (float)rng.NextDouble() - 0.5f);
                    rays[i] = new RayCastInput
                    {
                        Origin = new V3((float)rng.NextDouble() * 12f - 6f, 4f, (float)rng.NextDouble() * 6f - 3f),
                        Direction = direction * (1f / MathF.Sqrt(M.Dot(direction, direction))),
                        MaxDistance = 2f + (float)rng.NextDouble() * 6f,
                        Filter = Filter.Default,
                        IgnoreBody = -1
                    };
                }
                w.CastRays(rays, expected, 0, Count);
                foreach (int batch in new[] { PyJobs.RayBatch, 5, 1 })
                {
                    PyJobs.ScheduleRaycasts(&w, rays, actual, Count, batch).Complete();
                    for (int i = 0; i < Count; i++) Assert.IsTrue(Same(expected[i], actual[i]), "batch " + batch + " ray " + i);
                }
            }
            finally
            {
                UnsafeUtility.Free(rays, Allocator.Persistent);
                UnsafeUtility.Free(expected, Allocator.Persistent);
                UnsafeUtility.Free(actual, Allocator.Persistent);
                w.Dispose();
            }
        }
    }
}
