using Xunit;

namespace Py.Examples;

public class TourTests
{
    [Fact]
    public void EveryStopOfTheQuickTourPasses()
    {
        var output = new StringWriter();
        var report = Py.Tour.Tour.Run(output, quick: true);
        Assert.True(report.Failed == 0, output.ToString());
        Assert.Equal(10, report.Stops.Count);
        Assert.True(report.Passed >= 36, output.ToString());
    }
}
