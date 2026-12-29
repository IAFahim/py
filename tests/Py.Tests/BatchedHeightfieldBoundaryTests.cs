using Py;
using Xunit;

namespace Py.Tests;

public unsafe class BatchedHeightfieldBoundaryTests
{
    [Theory]
    [InlineData(3f, 0.75f, true)]
    [InlineData(0.75f, 1.5f, true)]
    [InlineData(3f, 1.5f, true)]
    [InlineData(0f, 0.75f, true)]
    [InlineData(0.75f, 0f, true)]
    [InlineData(0.75f, 0.75f, true)]
    [InlineData(2.875f, 0.75f, true)]
    [InlineData(0.75f, 1.375f, true)]
    [InlineData(3.125f, 0.75f, false)]
    [InlineData(0.75f, 1.625f, false)]
    public void ClosedOuterEdgeMatchesSingleRayAndMeshInBatches(float x, float z, bool expected)
    {
        var rays = stackalloc RayCastInput[5];
        var hits = stackalloc RayCastHit[5];
        foreach (var pose in new[] { Pose.Identity, new Pose(new Q(0f, 1f, 0f, 0f), new V3(8f, 2f, -3f)) })
        {
            var world = World.Create(4);
            try
            {
                ushort surface = world.AddMaterial(Material.Default);
                int field = world.Shapes.AddHeightfield(new float[12], 3, 4, new V3(1.5f, 1f, 0.5f),
                    new ushort[] { surface, surface, surface, surface, surface, surface });
                int mesh = world.Shapes.AddMesh(
                    new[] { V3.Zero, new V3(3f, 0f, 0f), new V3(0f, 0f, 1.5f), new V3(3f, 0f, 1.5f) },
                    new[] { 0, 2, 3, 0, 3, 1 }, new ushort[] { surface, surface });
                int terrain = world.AddStatic(field, pose, new Filter(1, 4));
                int reference = world.AddStatic(mesh, pose, new Filter(2, 4));
                world.UpdateBroadphase();
                var fieldFilter = new Filter(4, 1);
                var meshFilter = new Filter(4, 2);

                rays[0] = Vertical(pose, x, z, fieldFilter);
                rays[1] = Vertical(pose, 0.75f, 0.75f, fieldFilter);
                rays[2] = new RayCastInput
                {
                    Origin = pose.Apply(new V3(0.625f, 2f, 0.75f)),
                    Direction = pose.Rotate(new V3(0.0625f, -1f, 0f)),
                    MaxDistance = 4f, IgnoreBody = -1, Filter = fieldFilter
                };
                rays[3] = Vertical(pose, 3.125f, 0.75f, fieldFilter);
                rays[4] = rays[0];
                world.CastRays(rays, hits, 0, 5);

                // The independent mesh admits the closed edge even on stock.
                // Assert the batched result before the scalar oracle: this detects
                // the existing SIMD omission even if scalar has already been fixed.
                Check(world, rays[0], hits[0], meshFilter, terrain, reference, surface, expected);
                Check(world, rays[1], hits[1], meshFilter, terrain, reference, surface, true);
                Check(world, rays[2], hits[2], meshFilter, terrain, reference, surface, true);
                Check(world, rays[3], hits[3], meshFilter, terrain, reference, surface, false);
                Check(world, rays[4], hits[4], meshFilter, terrain, reference, surface, expected);

                // Also exercise the partial-list/subrange entry point.
                world.CastRays(rays, hits, 4, 1);
                Check(world, rays[4], hits[4], meshFilter, terrain, reference, surface, expected);
            }
            finally { world.Dispose(); }
        }
    }

    [Theory]
    [InlineData(0.3f, 0.7f, 3, 3)]
    [InlineData(0.1f, 1.1f, 3, 3)]
    [InlineData(0.7f, 0.3f, 7, 3)]
    [InlineData(0.3f, 0.7f, 7, 11)]
    public void NonBinaryOuterEdgesKeepSingleAndBatchedRaysOnTheClosedCell(float sx, float sz, int cellsX, int cellsZ)
    {
        var rays = stackalloc RayCastInput[9];
        var hits = stackalloc RayCastHit[9];
        float upperX = cellsX * sx;
        float upperZ = cellsZ * sz;
        // Zero translation preserves the exact adjacent float even after a half turn.
        foreach (var pose in new[] { Pose.Identity, new Pose(new Q(0f, 1f, 0f, 0f), V3.Zero) })
        {
            var world = World.Create(4);
            try
            {
                int field = world.Shapes.AddHeightfield(new float[(cellsX + 1) * (cellsZ + 1)],
                    cellsX + 1, cellsZ + 1, new V3(sx, 1f, sz));
                int terrain = world.AddStatic(field, pose, Filter.Default);
                world.UpdateBroadphase();

                for (int edge = 0; edge < 3; edge++)
                {
                    int column = edge == 1 ? 0 : cellsX - 1;
                    int row = edge == 0 ? 0 : cellsZ - 1;
                    var a = new V3(column * sx, 0f, row * sz);
                    var b = new V3(a.x, 0f, (row + 1) * sz);
                    var c = new V3((column + 1) * sx, 0f, b.z);
                    var d = new V3(c.x, 0f, a.z);
                    for (int side = 0; side < 3; side++)
                    {
                        float x = edge == 1 ? sx * 0.5f : Neighbor(upperX, side);
                        float z = edge == 0 ? sz * 0.5f : Neighbor(upperZ, side);
                        var start = new V3(x, 2f, z);
                        var delta = V3.Down * 4f;
                        bool triangle = Narrow.RayTriangle(start, delta, a, b, c, 1f, out _, out _) ||
                            Narrow.RayTriangle(start, delta, a, c, d, 1f, out _, out _);
                        // Explicit final-cell vertices are independent of either
                        // Scalar CellSpan or the duplicate Vector128 Span.
                        Assert.Equal(side != 2, triangle);
                        rays[edge * 3 + side] = Vertical(pose, x, z, Filter.Default);
                    }
                }

                world.CastRays(rays, hits, 0, 9);
                for (int i = 0; i < 9; i++)
                {
                    bool expected = i % 3 != 2;
                    var input = rays[i];
                    var end = input.Origin + input.Direction * input.MaxDistance;
                    Assert.Equal(expected ? terrain : -1, hits[i].Body);
                    Assert.Equal(expected, world.CastRay(new RayInput(input.Origin, end, input.Filter), out var single));
                    if (!expected) continue;
                    Assert.Equal(terrain, single.Body);
                    Assert.Equal(single.SubKey, hits[i].SubKey);
                    Assert.Equal(single.Fraction * input.MaxDistance, hits[i].Distance);
                    Assert.Equal(single.Position, hits[i].Point);
                    Assert.Equal(single.Normal, hits[i].Normal);
                }
            }
            finally { world.Dispose(); }
        }
    }

    static float Neighbor(float edge, int side) => side == 0 ? MathF.BitDecrement(edge) : side == 2 ? MathF.BitIncrement(edge) : edge;

    static RayCastInput Vertical(in Pose pose, float x, float z, Filter filter) => new RayCastInput
    {
        Origin = pose.Apply(new V3(x, 2f, z)), Direction = V3.Down, MaxDistance = 4f,
        IgnoreBody = -1, Filter = filter
    };

    static void Check(in World world, in RayCastInput input, in RayCastHit batched, Filter meshFilter,
        int terrain, int reference, ushort surface, bool expected)
    {
        var end = input.Origin + input.Direction * input.MaxDistance;
        Assert.Equal(expected, world.CastRay(new RayInput(input.Origin, end, meshFilter), out var mesh));
        Assert.Equal(expected ? terrain : -1, batched.Body);
        Assert.Equal(expected, world.CastRay(new RayInput(input.Origin, end, input.Filter), out var single));
        if (!expected) return;
        Assert.Equal(reference, mesh.Body);
        Assert.Equal(terrain, single.Body);
        Assert.Equal(surface, mesh.Material);
        Assert.Equal(surface, batched.Material);
        Assert.Equal(single.Material, batched.Material);
        Assert.Equal(single.SubKey, batched.SubKey);
        Assert.Equal(2f, batched.Distance);
        Assert.Equal(single.Fraction * input.MaxDistance, batched.Distance);
        Assert.Equal(mesh.Position, batched.Point);
        Assert.Equal(single.Position, batched.Point);
        Assert.InRange(M.Length(mesh.Normal - batched.Normal), 0f, 1e-6f);
        Assert.Equal(single.Normal, batched.Normal);
    }
}
