using Xunit;

namespace Py.Character.Tests;

[Collection("Writer memory")]
public class DynamicGridLifecycleTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(17)]
    public unsafe void DisposedGridCannotReportCurrentForItsStillLiveWorld(int count)
    {
        long initial = PyMemory.Live;
        var world = World.Create(32);
        var grid = default(DynamicGrid);
        var neighbor = default(DynamicGrid);
        try
        {
            int shape = world.Shapes.AddSphere(default, 0.5f);
            for (int i = 0; i < count; i++)
                world.AddDynamic(shape, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, Filter.Default);
            world.UpdateBroadphase();
            Assert.False(grid.IsCurrent(world));
            grid.Dispose();
            Assert.False(grid.IsCurrent(world));
            grid = DynamicGrid.Create(16);
            neighbor = DynamicGrid.Create(16);
            Assert.False(grid.IsCurrent(world));
            Assert.False(neighbor.IsCurrent(world));
            grid.Build(world);
            neighbor.Build(world);
            Assert.True(grid.IsCurrent(world));
            Assert.True(neighbor.IsCurrent(world));
            long before = PyMemory.Live;

            grid.Dispose();
            bool stillCurrent = grid.IsCurrent(world);
            int retiredStamp = grid.Stamp;
            bool sourceCleared = grid.Source == null;
            Assert.True(neighbor.IsCurrent(world));
            Assert.Equal(before - 6, PyMemory.Live);
            grid.Dispose();
            bool currentAfterRepeat = grid.IsCurrent(world);
            Assert.True(neighbor.IsCurrent(world));
            Assert.Equal(before - 6, PyMemory.Live);

            grid = DynamicGrid.Create(16);
            Assert.False(grid.IsCurrent(world));
            grid.Build(world);
            Assert.True(grid.IsCurrent(world));
            world.UpdateBroadphase();
            Assert.False(grid.IsCurrent(world));
            Assert.False(neighbor.IsCurrent(world));
            grid.Build(world);
            Assert.True(grid.IsCurrent(world));
            Assert.False(neighbor.IsCurrent(world));
            Assert.False(stillCurrent);
            Assert.False(currentAfterRepeat);
            Assert.Equal(0, retiredStamp);
            Assert.True(sourceCleared);
        }
        finally
        {
            grid.Dispose();
            neighbor.Dispose();
            world.Dispose();
            Assert.Equal(initial, PyMemory.Live);
        }
    }
}
