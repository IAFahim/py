using Py.Golden;
using Xunit;

namespace Py.Tests;

public class GoldenTests
{
    public static TheoryData<string, int> Runs()
    {
        var d = new TheoryData<string, int>();
        foreach (var name in Scenarios.Names)
        {
            d.Add(name, 1);
            d.Add(name, 4);
        }
        return d;
    }

    [Theory]
    [MemberData(nameof(Runs))]
    public void ScenarioMatchesCommittedDigests(string name, int workers)
    {
        var expected = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Golden", name + ".txt")).Replace("\r", "").Split('\n', StringSplitOptions.RemoveEmptyEntries);
        var actual = Scenarios.Format(name, Scenarios.Run(name, expected.Length, workers)).Split('\n', StringSplitOptions.RemoveEmptyEntries);
        Assert.Equal(Scenarios.DefaultTicks(name), expected.Length);
        for (int t = 0; t < expected.Length; t++) Assert.Equal(expected[t], actual[t]);
    }
}
