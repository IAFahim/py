using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public unsafe class ChannelModeTests
{
    [Theory]
    [InlineData(true, true, 600)]
    [InlineData(true, false, 0)]
    [InlineData(false, true, 0)]
    [InlineData(false, false, 600)]
    public void EntityModeUsesOnlyItsOwnHistoryAndAcknowledgesBothInputFormats(bool compact, bool extras, int budget)
    {
        var settings = VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 50f, budget);
        settings.CompactInputs = compact;
        settings.RemoteState = extras;
        var s = VehicleNetServer.Create(NetScene.Build(8), settings, new[] { 0 });
        var c = VehicleNetClient.Create(NetScene.Build(8), settings, 0);
        try
        {
            Assert.False(s.Snapshots.IsCreated);
            Assert.False(s.Senders.IsCreated);
            Assert.False(c.Received.IsCreated);
            Assert.False(c.States.Tables.IsCreated);
            Assert.False(c.Scratch.IsCreated);
            Assert.True(c.Predicted.IsCreated);
            int bound = StatePacket.MaxEntityPacketBytes(8, in settings.Quant, settings.ExtraCount);
            Assert.Equal(budget == 0 ? bound : Math.Min(bound, budget), s.MaxSnapshotPacket);
            byte* state = stackalloc byte[s.MaxSnapshotPacket + 1];
            byte* input = stackalloc byte[c.MaxInputPacket];
            state[s.MaxSnapshotPacket] = 0x5A;
            for (int tick = 0; tick < settings.History + 3; tick++)
            {
                int n = s.WriteSnapshot(0, state, s.MaxSnapshotPacket);
                Assert.InRange(n, 1, s.MaxSnapshotPacket);
                Assert.Equal(0x5A, state[s.MaxSnapshotPacket]);
                Assert.True(c.Receive(state, n));
                c.Step(default, s.Tick);
                Assert.True(c.Synced);
                int bytes = c.WriteInput(input, c.MaxInputPacket);
                Assert.InRange(bytes, 1, c.MaxInputPacket);
                Assert.True(s.Receive(0, input, bytes));
                Assert.Equal(s.Tick, s.EntitySenders.Ptr[0].Acked);
                Assert.True(s.Step());
            }
            Assert.Equal(1, s.JoinPackets);
            Assert.Equal(0, c.CaptureFailures);
            Assert.Equal(0, c.Rejected);
            state[0] = StatePacket.Tag;
            Assert.False(c.Receive(state, 1));
            Assert.False(c.Receive(state, 0));
            Assert.Equal(2, c.Rejected);
        }
        finally
        {
            c.Dispose();
            s.Dispose();
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void ExistingJoinFormatsStillKeepSnapshotHistory(bool quantised)
    {
        var settings = quantised
            ? VehicleNetSettings.Relevant(16 * 1024, NetScene.Dt, 50f, 600)
            : VehicleNetSettings.Default(16 * 1024);
        var s = VehicleNetServer.Create(NetScene.Build(2), settings, new[] { 0 });
        var c = VehicleNetClient.Create(NetScene.Build(2), settings, 0);
        try
        {
            Assert.True(s.Snapshots.IsCreated);
            Assert.True(c.Received.IsCreated);
            Assert.Equal(quantised, s.Senders.IsCreated);
            Assert.Equal(quantised, c.States.Tables.IsCreated);
            byte* state = stackalloc byte[s.MaxSnapshotPacket];
            int n = s.WriteSnapshot(0, state, s.MaxSnapshotPacket);
            Assert.True(n > 0);
            Assert.True(c.Receive(state, n));
            c.Step(default, 0);
            Assert.True(c.Synced);
        }
        finally
        {
            c.Dispose();
            s.Dispose();
        }
    }
}
