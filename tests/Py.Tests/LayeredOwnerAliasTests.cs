using Py;
using Xunit;

namespace Py.Tests
{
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

        [Theory]
        [InlineData(1, false, Edit.DirectWithLayeringOff)]
        [InlineData(4, false, Edit.DirectWithLayeringOff)]
        [InlineData(16, false, Edit.DirectWithLayeringOff)]
        [InlineData(1, true, Edit.DirectWithLayeringOff)]
        [InlineData(4, true, Edit.DirectWithLayeringOff)]
        [InlineData(16, true, Edit.DirectWithLayeringOff)]
        [InlineData(4, true, Edit.DirectWithLayeringOn)]
        [InlineData(4, true, Edit.SetterWithLayeringOff)]
        [InlineData(4, true, Edit.DenseRetained)]
        [InlineData(16, true, Edit.IndexedDirectWithLayeringOff)]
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

        static void Check(bool passed, string detail) => Assert.True(passed, detail);

        static void Read(ref World world, RayCastInput* rays, RayCastHit* hits, int count)
            => world.CastRays(rays, hits, 1, count);
    }
}
