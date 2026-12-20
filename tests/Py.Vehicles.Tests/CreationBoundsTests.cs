using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

[CollectionDefinition(nameof(CreationBoundsTests), DisableParallelization = true)]
[Collection(nameof(CreationBoundsTests))]
public class CreationBoundsTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void OversizedHistoryLeavesNoNativeBuffersAndCallerStillOwnsSim(bool lifecycle)
    {
        long before = PyMemory.Live;
        var sim = NetScene.Build(1);
        try
        {
            var settings = VehicleNetSettings.Production(32 * 1024 * 1024, NetScene.Dt, 50, 500);
            settings.Lifecycle = lifecycle;
            Assert.Throws<ArgumentOutOfRangeException>(() => VehicleNetClient.Create(sim, settings, 0));
            Assert.True(sim.IsActive(0));
        }
        finally { sim.Dispose(); }
        Assert.Equal(before, PyMemory.Live);
    }
}
