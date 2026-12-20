using Xunit;

namespace Py.Tests;

public unsafe class NetLinkTests
{
    [Theory]
    [InlineData(1, 0, 0)]
    [InlineData(7, 3, 0)]
    [InlineData(32, 5, 8)]
    [InlineData(96, 8, 16)]
    [InlineData(512, 23, 27)]
    [InlineData(4096, 2, 1)]
    public void DeliveryMatchesOrderedQueueAcrossBurstsAndResets(int slots, int latency, int jitter)
    {
        const float loss = 0.125f;
        var link = NetLink.Create(new NetLinkSettings
        {
            Latency = latency, Jitter = jitter, Loss = loss, Seed = 17, MaxPacket = 90, MaxInFlight = slots
        });
        try
        {
            Assert.Equal(slots * 128, link.Data.Capacity);
            var packets = new PriorityQueue<(int Slot, int Length, byte Id), (long Due, int Order)>();
            var occupied = new bool[slots];
            byte* packet = stackalloc byte[128];
            for (int pass = 0; pass < 2; pass++)
            {
                packets.Clear();
                Array.Clear(occupied);
                link.Clear();
                uint state = 17, actions = 12345;
                int sent = 0, lost = 0, dropped = 0, delivered = 0, sentBytes = 0, deliveredBytes = 0, seq = 0;
                for (int step = 0; step < 520; step++)
                {
                    long tick = step - 14 - NetLink.Next(ref actions) % 5;
                    int count = (int)(NetLink.Next(ref actions) % (step % 8 == 0 ? 40 : 5));
                    for (int n = 0; n < count; n++)
                    {
                        int length = (int)(NetLink.Next(ref actions) % 134) - 1;
                        byte id = (byte)sent++;
                        sentBytes += length;
                        uint roll = NetLink.Next(ref state);
                        uint wobble = NetLink.Next(ref state);
                        bool accepted = false;
                        if (length < 0 || length > 128 || (roll >> 8) * (1f / 16777216f) < loss)
                            lost++;
                        else if (packets.Count == slots)
                            dropped++;
                        else
                        {
                            int slot = Array.IndexOf(occupied, false);
                            occupied[slot] = true;
                            long due = tick + latency + wobble % (uint)(jitter + 1);
                            packets.Enqueue((slot, length, id), (due, seq++));
                            accepted = true;
                        }
                        new Span<byte>(packet, 128).Fill(id);
                        Assert.Equal(accepted, link.Send(tick, packet, length));
                    }

                    int capacity = step % 4 == 0 ? 64 : 128;
                    if (step % 7 != 0)
                    {
                        while (packets.TryPeek(out var next, out var priority) && priority.Due <= tick)
                        {
                            packets.Dequeue();
                            occupied[next.Slot] = false;
                            if (next.Length > capacity)
                            {
                                dropped++;
                                continue;
                            }
                            delivered++;
                            deliveredBytes += next.Length;
                            Assert.Equal(next.Length, link.Receive(tick, packet, capacity));
                            Assert.True(new ReadOnlySpan<byte>(packet, next.Length).IndexOfAnyExcept(next.Id) < 0);
                        }
                        Assert.Equal(-1, link.Receive(tick, packet, capacity));
                    }

                    Assert.Equal(packets.Count, link.InFlight);
                    Assert.Equal(state, link.State);
                    Assert.Equal(seq, link.Sequence);
                    Assert.Equal(sent, link.Sent);
                    Assert.Equal(sentBytes, link.BytesSent);
                    Assert.Equal(lost, link.Lost);
                    Assert.Equal(dropped, link.Dropped);
                    Assert.Equal(delivered, link.Delivered);
                    Assert.Equal(deliveredBytes, link.BytesDelivered);
                    foreach (var (item, order) in packets.UnorderedItems)
                    {
                        Assert.Equal(order.Due, link.Due[item.Slot]);
                        Assert.Equal(order.Order, link.Order[item.Slot]);
                        Assert.Equal(item.Length, link.Lengths[item.Slot]);
                    }
                }
            }
        }
        finally
        {
            link.Dispose();
        }
    }

    [Fact]
    public void FinalTickDeliversOnlyLivePacketsOnceInSendOrder()
    {
        var link = NetLink.Create(NetLinkSettings.Lossless(0, 4, 4096));
        try
        {
            int value;
            Assert.Equal(-1, link.Receive(long.MaxValue, (byte*)&value, 4));
            for (int i = 0; i < 4096; i++)
            {
                value = i;
                Assert.True(link.Send(long.MaxValue, (byte*)&value, 4));
            }
            Assert.Equal(-1, link.Receive(long.MaxValue - 1, (byte*)&value, 4));
            for (int i = 0; i < 4096; i++)
            {
                Assert.Equal(4, link.Receive(long.MaxValue, (byte*)&value, 4));
                Assert.Equal(i, value);
            }
            Assert.Equal(-1, link.Receive(long.MaxValue, (byte*)&value, 4));
            Assert.Equal(0, link.InFlight);
            Assert.Equal(4096L, link.Delivered);
        }
        finally
        {
            link.Dispose();
        }
    }

    [Theory]
    [InlineData(-1, 64)]
    [InlineData(int.MaxValue, 1)]
    [InlineData(65536, 65536)]
    [InlineData(0, int.MaxValue)]
    public void RejectsUnaddressableStorageBeforeAllocation(int bytes, int slots) =>
        Assert.Throws<ArgumentOutOfRangeException>(() => NetLink.Create(NetLinkSettings.Lossless(2, bytes, slots)));

    [Fact]
    public void DelayPastFinalTickSaturatesWithoutEarlyDelivery()
    {
        var link = NetLink.Create(NetLinkSettings.Lossless(4, 1, 2));
        try
        {
            byte value = 27;
            Assert.True(link.Send(long.MaxValue - 1, &value, 1));
            Assert.Equal(-1, link.Receive(long.MaxValue - 1, &value, 1));
            Assert.Equal(1, link.Receive(long.MaxValue, &value, 1));
            Assert.Equal(-1, link.Receive(long.MaxValue, &value, 1));
        }
        finally { link.Dispose(); }
    }

    [Fact]
    public void WarmSchedulingAllocatesNothing()
    {
        var link = NetLink.Create(new NetLinkSettings
        {
            MaxInFlight = 96, MaxPacket = 1200, Latency = 6, Jitter = 4, Loss = 0.125f
        });
        try
        {
            byte* packet = stackalloc byte[1200];
            for (int pass = 0; pass < 2; pass++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                link.Clear();
                for (int t = 0; t < 512; t++)
                {
                    for (int n = 0; n < 8; n++) link.Send(t, packet, 1200);
                    while (link.Receive(t, packet, 1200) >= 0) { }
                }
                long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
                if (pass != 0) Assert.Equal(0, allocated);
            }
        }
        finally
        {
            link.Dispose();
        }
    }
}
