using Xunit;

namespace Py.Tests;

public unsafe class AlignedBufTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(17)]
    [InlineData(1536)]
    public void ExactCapacityRemainsAlignedAndCanGrow(int capacity)
    {
        var buffer = AlignedBuf<long>.Exact(capacity);
        try
        {
            Assert.Equal(capacity, buffer.Capacity);
            Assert.Equal(0, buffer.Length);
            Assert.Equal(0, (long)buffer.Ptr % AlignedBuf<long>.Alignment);
            buffer.Resize(capacity);
            for (int i = 0; i < capacity; i++)
            {
                Assert.Equal(0L, buffer[i]);
                buffer[i] = i + 1;
            }

            buffer.Resize(capacity + 1);
            Assert.Equal(0, (long)buffer.Ptr % AlignedBuf<long>.Alignment);
            Assert.True(buffer.Capacity >= capacity + 1);
            for (int i = 0; i < capacity; i++) Assert.Equal(i + 1L, buffer[i]);
            Assert.Equal(0L, buffer[capacity]);
        }
        finally
        {
            buffer.Dispose();
        }
    }
}
