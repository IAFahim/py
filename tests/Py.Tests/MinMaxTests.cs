using System;
using System.Collections.Generic;
using Py;
using Xunit;

namespace Py.Tests;

public class MinMaxTests
{
    static readonly float[] Specials =
    {
        0f, -0f, 1f, -1f, 0.5f, -2.5f, float.NaN, -float.NaN, float.PositiveInfinity, float.NegativeInfinity,
        float.Epsilon, -float.Epsilon, 1e-38f, -1e-38f, float.MaxValue, -float.MaxValue, 3.25f, 3.2500002f
    };

    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    [Fact]
    public void MinAndMaxGiveTheTernaryBitsForEveryPair()
    {
        var r = new FuzzRng(5);
        var values = new List<float>(Specials);
        for (int i = 0; i < 200; i++) values.Add(BitConverter.Int32BitsToSingle((int)(r.R(0f, 1f) * int.MaxValue) * (i % 2 == 0 ? 1 : -1)));
        foreach (float a in values)
            foreach (float b in values)
            {
                Assert.Equal(Bits(a < b ? a : b), Bits(M.Min(a, b)));
                Assert.Equal(Bits(a > b ? a : b), Bits(M.Max(a, b)));
                var v = M.Min(new V3(a, b, a), new V3(b, a, -b));
                Assert.Equal(Bits(a < b ? a : b), Bits(v.x));
                Assert.Equal(Bits(b < a ? b : a), Bits(v.y));
                Assert.Equal(Bits(a < -b ? a : -b), Bits(v.z));
                var u = M.Max(new V3(a, b, a), new V3(b, a, -b));
                Assert.Equal(Bits(a > b ? a : b), Bits(u.x));
                Assert.Equal(Bits(b > a ? b : a), Bits(u.y));
                Assert.Equal(Bits(a > -b ? a : -b), Bits(u.z));
            }
    }
}
