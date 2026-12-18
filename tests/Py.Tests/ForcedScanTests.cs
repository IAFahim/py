using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ForcedScanTests
{
    static bool Forced(float* f, int i, int n) =>
        ((BitConverter.SingleToUInt32Bits(f[i]) | BitConverter.SingleToUInt32Bits(f[n + i]) | BitConverter.SingleToUInt32Bits(f[2 * n + i]) | BitConverter.SingleToUInt32Bits(f[3 * n + i]) | BitConverter.SingleToUInt32Bits(f[4 * n + i]) | BitConverter.SingleToUInt32Bits(f[5 * n + i])) & 0x7fffffffu) != 0u;

    [Fact]
    public void NextForcedFindsEveryNonZeroInOrder()
    {
        var r = new FuzzRng(0xF07CEDul);
        float[] odd = { -0f, 0f, float.NaN, float.Epsilon, -float.Epsilon, 1f, -2f, float.PositiveInfinity };
        for (int n = 0; n < 70; n++)
        {
            var f = (float*)NativeMemory.AllocZeroed((nuint)(6 * n + 1), sizeof(float));
            try
            {
                for (int round = 0; round < 8; round++)
                {
                    for (int k = 0; k < 6 * n; k++) f[k] = r.I(5) == 0 ? odd[r.I(odd.Length)] : (r.I(2) == 0 ? -0f : 0f);
                    for (int start = 0; start <= n; start++)
                    {
                        int expect = start;
                        while (expect < n && !Forced(f, expect, n)) expect++;
                        Assert.Equal(expect, WorldKernels.NextForced(f, f + n, f + 2 * n, f + 3 * n, f + 4 * n, f + 5 * n, start, n));
                    }
                }
            }
            finally
            {
                NativeMemory.Free(f);
            }
        }
    }
}
