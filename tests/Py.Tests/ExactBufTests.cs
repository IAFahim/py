using Xunit;

namespace Py.Tests;

public unsafe class ExactBufTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(8)]
    [InlineData(129)]
    public void ExactCapacityGrowsWithoutLosingItems(int capacity)
    {
        var buffer = Buf<long>.Exact(capacity);
        try
        {
            Assert.Equal(capacity, buffer.Capacity);
            Assert.Equal(0, buffer.Length);
            for (int i = 0; i < capacity; i++)
            {
                Assert.Equal(0, buffer.Ptr[i]);
                buffer.Add(i + 1);
            }
            buffer.Add(42);
            buffer.Reserve(capacity * 3 + 1);
            Assert.True(buffer.Capacity >= capacity * 3 + 1);
            Assert.Equal(capacity + 1, buffer.Length);
            for (int i = 0; i < capacity; i++) Assert.Equal(i + 1, buffer[i]);
            Assert.Equal(42, buffer[capacity]);
            for (int i = buffer.Length; i < buffer.Capacity; i++) Assert.Equal(0, buffer.Ptr[i]);
        }
        finally
        {
            buffer.Dispose();
        }
    }
}
