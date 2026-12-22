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
        Assert.Equal(12, report.Stops.Count);
        Assert.True(report.Passed >= 46, output.ToString());
    }
}
