using System.Reflection;
using Py;
using Xunit;

namespace Py.Tests;

public class HeightfieldLargeCellSpanTests
{
    delegate bool ReadCellSpan(float lo, float hi, float cell, int cells, out int first, out int last);

    [Theory]
    [InlineData(16_777_220, 1f, 0, 0, true, 16_777_218, 16_777_219)]
    [InlineData(16_777_220, 1f, -1, 0, true, 16_777_217, 16_777_219)]
    [InlineData(16_777_224, 0.7f, -1, -1, true, 16_777_222, 16_777_222)]
    [InlineData(16_777_220, 0.3f, 0, 0, true, 16_777_218, 16_777_219)]
    [InlineData(16_777_220, 0.3f, 1, 1, false, 0, -1)]
    [InlineData(16_777_224, 0.7f, -1, 0, true, 16_777_222, 16_777_223)]
    [InlineData(16_777_220, 1f, -1, -1, true, 16_777_217, 16_777_218)]
    [InlineData(16_777_220, 1f, 1, 1, false, 0, -1)]
    [InlineData(16_777_218, 0.3f, -1, 0, true, 16_777_215, 16_777_217)]
    [InlineData(16_777_222, 1f, -1, 0, true, 16_777_218, 16_777_221)]
    [InlineData(16_777_216, 1f, -1, 0, true, 16_777_215, 16_777_215)]
    [InlineData(16_777_224, 0.7f, 1, 1, false, 0, -1)]
    public void CellSpanUsesAnExactIntegerLastIndex(int cells, float cell, int loSide, int hiSide,
        bool expected, int expectedFirst, int expectedLast)
    {
        // The public builder accepts two rows and cells+1 columns within the
        // int-length sample limit. Exercise only its production index selector:
        // no field allocation, traversal, fabricated buffers or unsafe accesses.
        Assert.InRange((cells + 1L) * 2, 4L, int.MaxValue);
        float edge = cells * cell;
        float lo = Adjacent(edge, loSide);
        float hi = Adjacent(edge, hiSide);
        var read = ProductionSelector();

        // A rounded giant-grid vertex may be shared by several cell numbers.
        // Selecting just the clamped nominal last index is not sufficient.
        // Keep the conventional smaller-grid control at exactly 2^24 unchanged.
        if (cells > 16_777_216)
            Assert.Equal((expected, expectedFirst, expectedLast), LocalOracle(lo, hi, cell, cells, cells - 32, cells - 1));

        AssertSpan(read, lo, hi, cell, cells, expected, expectedFirst, expectedLast);
    }

    [Theory]
    [InlineData(16_777_220, 1f)]
    [InlineData(16_777_220, 0.3f)]
    [InlineData(16_777_224, 0.7f)]
    public void GiantCellSpansCoverActualRoundedVertexIntervals(int cells, float cell)
    {
        Assert.InRange((cells + 1L) * 2, 4L, int.MaxValue);
        var read = ProductionSelector();
        foreach (int anchor in new[] { 0, 1, 35, cells / 2, cells - 35, cells - 1, cells })
        {
            int begin = Math.Max(0, anchor - 32);
            int end = Math.Min(cells - 1, anchor + 32);
            float vertex = anchor * cell;
            for (int side = -1; side <= 1; side++)
            {
                float point = Adjacent(vertex, side);
                var expected = LocalOracle(point, point, cell, cells, begin, end);
                AssertSpan(read, point, point, cell, cells, expected.Found, expected.First, expected.Last);
            }

            float lo = MathF.BitDecrement(vertex);
            float hi = MathF.BitIncrement(vertex);
            var interval = LocalOracle(lo, hi, cell, cells, begin, end);
            AssertSpan(read, lo, hi, cell, cells, interval.Found, interval.First, interval.Last);
        }
    }

    static ReadCellSpan ProductionSelector()
    {
        var method = typeof(ShapeTraverse).GetMethod("CellSpan", BindingFlags.Static | BindingFlags.NonPublic);
        Assert.NotNull(method);
        return method!.CreateDelegate<ReadCellSpan>();
    }

    static void AssertSpan(ReadCellSpan read, float lo, float hi, float cell, int cells,
        bool expected, int expectedFirst, int expectedLast)
    {
        bool found = read(lo, hi, cell, cells, out int first, out int last);

        Assert.Equal(expected, found);
        if (found)
        {
            Assert.InRange(first, 0, cells - 1);
            Assert.InRange(last, first, cells - 1);
        }
        Assert.Equal(expectedFirst, first);
        Assert.Equal(expectedLast, last);
    }

    static (bool Found, int First, int Last) LocalOracle(float lo, float hi, float cell, int cells, int begin, int end)
    {
        if (hi < 0f || lo > cells * cell) return (false, 0, -1);
        // Monotonic coordinates let two strict neighbor controls certify that
        // no omitted cell intersects; enumerate only this bounded local window.
        Assert.True(begin == 0 || begin * cell < lo);
        Assert.True(end == cells - 1 || (end + 1) * cell > hi);
        int first = -1, last = -1;
        for (int i = begin; i <= end; i++)
        {
            if (i * cell > hi || (i + 1) * cell < lo) continue;
            if (first < 0) first = i;
            last = i;
        }
        return first < 0 ? (false, 0, -1) : (true, first, last);
    }

    static float Adjacent(float edge, int side) =>
        side < 0 ? MathF.BitDecrement(edge) : side > 0 ? MathF.BitIncrement(edge) : edge;
}
