using System;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;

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

    public unsafe class LayeredOwnerAliasTests
    {
        public enum Edit
        {
            DirectWithLayeringOff,
            DirectWithLayeringOn,
            SetterWithLayeringOff,
            DenseRetained,
            IndexedDirectWithLayeringOff
        }

        [TestCase(1, false, Edit.DirectWithLayeringOff)]
        [TestCase(4, false, Edit.DirectWithLayeringOff)]
        [TestCase(16, false, Edit.DirectWithLayeringOff)]
        [TestCase(1, true, Edit.DirectWithLayeringOff)]
        [TestCase(4, true, Edit.DirectWithLayeringOff)]
        [TestCase(16, true, Edit.DirectWithLayeringOff)]
        [TestCase(4, true, Edit.DirectWithLayeringOn)]
        [TestCase(4, true, Edit.SetterWithLayeringOff)]
        [TestCase(4, true, Edit.DenseRetained)]
        [TestCase(16, true, Edit.IndexedDirectWithLayeringOff)]
        public void CopySeesLiveFilterAfterOwnerRefit(int count, bool heightfield, Edit edit)
        {
            int bodies = edit == Edit.DenseRetained ? 4096 : 40;
            int target = edit == Edit.DenseRetained ? bodies - 1 : 5;
            var queryFilter = new Filter(4, 4);
            var world = World.Create(bodies + 1);
            try
            {
                world.DynamicTree.Layered = true;
                int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
                for (int i = 0; i < bodies; i++)
                    world.AddDynamic(sphere, new Pose(Q.Identity, new V3(i * 2f, 0f, 1f)), 1f, new Filter(2, 2));
                int floorShape = heightfield
                    ? world.Shapes.AddHeightfield(new float[9], 3, 3, new V3(target, 1f, 1f))
                    : world.Shapes.AddBox(V3.Zero, new V3(9000f, 0.25f, 4f), Q.Identity);
                int floor = world.AddStatic(floorShape, new Pose(Q.Identity, new V3(0f, -2f, 0f)), queryFilter);
                if (edit == Edit.IndexedDirectWithLayeringOff)
                    for (int i = 0; i < 36; i++)
                        world.AddStatic(sphere, new Pose(Q.Identity, new V3(7f + i % 6, -3f, i / 6 - 3f)), new Filter(8, 8));
                if (edit == Edit.DenseRetained)
                    for (int i = 0; i < bodies; i++) world.BodyRef(i);
                ref var retained = ref world.Bodies[target];
                if (edit == Edit.DenseRetained) retained = ref world.BodyRef(target);
                world.UpdateBroadphase();
                if (edit == Edit.IndexedDirectWithLayeringOff) Check(world.StaticTree.GridCells > 0, "STATIC_GRID_REQUIRED");
                var reader = world;

                var rays = stackalloc RayCastInput[count + 2];
                var expected = stackalloc RayCastHit[count + 2];
                var actual = stackalloc RayCastHit[count + 2];
                for (int i = 1; i <= count; i++)
                    rays[i] = new RayCastInput { Origin = new V3(target * 2f, 5f, 1f), Direction = V3.Down,
                        MaxDistance = 10f, Filter = queryFilter, IgnoreBody = -1 };
                actual[0].Body = -95;
                actual[count + 1].Body = -96;
                Read(ref reader, rays, actual, count);
                for (int i = 1; i <= count; i++) Check(actual[i].Body == floor, "INITIAL_FLOOR");

                world.DynamicTree.Layered = edit == Edit.DirectWithLayeringOn;
                if (edit == Edit.SetterWithLayeringOff)
                    Check(world.TrySetCollider(target, sphere, world.Bodies[target].Material, queryFilter), "SETTER_REFUSED");
                else if (edit != Edit.DenseRetained)
                    world.Bodies[target].Filter = world.Bodies[target].BaseFilter = queryFilter;
                world.UpdateBroadphase();
                if (edit == Edit.DenseRetained) retained.Filter = retained.BaseFilter = queryFilter;

                Check(world.Bodies.Ptr == reader.Bodies.Ptr && world.Bounds.Ptr == reader.Bounds.Ptr &&
                    world.DynamicTree.Wide.Ptr == reader.DynamicTree.Wide.Ptr && world.StaticTree.Wide.Ptr == reader.StaticTree.Wide.Ptr &&
                    world.DynamicTree.Builds == reader.DynamicTree.Builds && world.StaticTree.Builds == reader.StaticTree.Builds,
                    "REFIT_MOVED_LAYOUT");
                var plain = reader;
                plain.DynamicTree.Layered = false;
                Read(ref plain, rays, expected, count);
                Read(ref reader, rays, actual, count);
                Check(actual[0].Body == -95 && actual[count + 1].Body == -96, "OFFSET_SENTINELS");
                for (int i = 1; i <= count; i++)
                {
                    Check(expected[i].Body == target, "PLAIN_CONTROL");
                    Check(actual[i].Body == target, $"STALE_LAYER_HIT expected={target} observed={actual[i].Body}");
                    Check(Same(expected[i], actual[i]), "HIT_FIELDS");
                }
            }
            finally { world.Dispose(); }
        }

        static uint Bits(float value) => *(uint*)&value;

        static bool Same(in V3 a, in V3 b) => Bits(a.x) == Bits(b.x) && Bits(a.y) == Bits(b.y) && Bits(a.z) == Bits(b.z);

        static bool Same(in RayCastHit a, in RayCastHit b) =>
            a.Body == b.Body && a.SubKey == b.SubKey && a.Material == b.Material && Bits(a.Distance) == Bits(b.Distance) &&
            Same(a.Point, b.Point) && Same(a.Normal, b.Normal) && Same(a.PointVelocity, b.PointVelocity);

        static void Check(bool passed, string detail) => Assert.IsTrue(passed, detail);

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct AliasJob : IJob
        {
            public PyRaycastJob Rays;
            [NativeDisableUnsafePtrRestriction] public int* RanManaged;

            [BurstDiscard]
            static void MarkManaged(int* marker) => *marker = 1;

            public void Execute()
            {
                MarkManaged(RanManaged);
                Rays.Execute(0);
            }
        }

        static void Read(ref World world, RayCastInput* rays, RayCastHit* hits, int count)
        {
            int managed = 0;
            fixed (World* pointer = &world)
            {
                new AliasJob
                {
                    Rays = new PyRaycastJob { World = pointer, Inputs = rays + 1, Hits = hits + 1, Count = count, Batch = count },
                    RanManaged = &managed
                }.Schedule().Complete();
            }
            Check(managed == 0, "BURST_REQUIRED");
        }
    }
}
