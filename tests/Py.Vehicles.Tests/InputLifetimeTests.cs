using System;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public unsafe class InputLifetimeTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void ReorderedInputsCannotEvictPendingControls(bool compact)
    {
        var settings = VehicleNetSettings.Production(65536, NetScene.Dt, 100, 600);
        settings.History = 8;
        settings.CompactInputs = compact;
        var server = VehicleNetServer.Create(NetScene.Build(2), settings, new[] { 0 });
        try
        {
            for (int i = 0; i < 9; i++) Assert.True(server.Step());
            byte* state = stackalloc byte[server.MaxSnapshotPacket];
            Assert.True(server.WriteSnapshot(0, state, server.MaxSnapshotPacket) > 0);
            long now = server.Tick;
            Assert.True(Submit(ref server, now, now + 2, 1f));
            Assert.True(Submit(ref server, now, now - 6, 0f));
            Assert.Equal(1f, server.InputFor(0, now + 2).Throttle);
            Assert.True(Submit(ref server, now, now, 0.5f));
            Assert.True(Submit(ref server, now, now + 8, 0.25f));
            Assert.Equal(0.5f, server.InputFor(0, now).Throttle);
        }
        finally { server.Dispose(); }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RespawnDiscardsPendingHeldAndDelayedInputsForThatCarOnly(bool compact)
    {
        var settings = VehicleNetSettings.Production(65536, NetScene.Dt, 100, 600);
        settings.CompactInputs = compact;
        var server = VehicleNetServer.Create(NetScene.Build(2), settings, new[] { 0, 1 });
        try
        {
            byte* state = stackalloc byte[server.MaxSnapshotPacket];
            for (int c = 0; c < 2; c++)
            {
                Assert.True(server.WriteSnapshot(c, state, server.MaxSnapshotPacket) > 0);
                Assert.True(Submit(ref server, 0, 0, 1f, c));
                Assert.True(Submit(ref server, 0, 3, 0.5f, c));
            }
            Assert.True(server.Step());
            Assert.True(server.DespawnCar(0));
            Assert.False(Submit(ref server, 0, 2, 1f));
            Assert.True(server.SpawnCar(0, new Pose(Q.Identity, new V3(45, 1, 0)), default, 43));
            Assert.Equal(0f, server.InputFor(0, 1).Throttle);
            Assert.Equal(0f, server.InputFor(0, 3).Throttle);
            Assert.Equal(1f, server.InputFor(1, 1).Throttle);
            Assert.Equal(0.5f, server.InputFor(1, 3).Throttle);
            Assert.True(server.Step());
            Assert.True(server.WriteSnapshot(0, state, server.MaxSnapshotPacket) > 0);
            Assert.False(Submit(ref server, 0, 3, 1f));
            Assert.Equal(0f, server.InputFor(0, 3).Throttle);
            Assert.True(Submit(ref server, server.Tick, 3, 0.25f));
            Assert.Equal(0.25f, server.InputFor(0, 3).Throttle);
        }
        finally { server.Dispose(); }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void LocalReplacementSnapsAndSendsOnlyItsOwnControls(bool compact)
    {
        var settings = VehicleNetSettings.Production(65536, NetScene.Dt, 100, 600);
        settings.CompactInputs = compact;
        var server = VehicleNetServer.Create(NetScene.Build(2), settings, new[] { 0 });
        var client = VehicleNetClient.Create(NetScene.Build(2), settings, 0);
        try
        {
            byte* state = stackalloc byte[server.MaxSnapshotPacket];
            byte* input = stackalloc byte[client.MaxInputPacket];
            int n = server.WriteSnapshot(0, state, server.MaxSnapshotPacket);
            Assert.True(client.Receive(state, n));
            client.Step(new VehicleInput { Throttle = 1f }, server.Tick);
            Assert.True(server.Receive(0, input, client.WriteInput(input, client.MaxInputPacket)));
            Assert.True(server.DespawnCar(0));
            Assert.True(server.SpawnCar(0, new Pose(Q.Identity, new V3(45, 1, 0)), default, 43));
            Assert.True(server.Step());
            n = server.WriteSnapshot(0, state, server.MaxSnapshotPacket);
            Assert.True(client.Receive(state, n));
            client.Step(default, server.Tick);
            Assert.InRange(client.Rendered.pos.x, 44.9f, 45.1f);
            Assert.True(server.Receive(0, input, client.WriteInput(input, client.MaxInputPacket)));
            for (long tick = server.Tick; tick < client.Tick; tick++)
                Assert.Equal(0f, server.InputFor(0, tick).Throttle);
        }
        finally
        {
            client.Dispose();
            server.Dispose();
        }
    }

    static bool Submit(ref VehicleNetServer server, long ack, long tick, float throttle, int client = 0)
    {
        byte* packet = stackalloc byte[512];
        var input = new VehicleInput { Throttle = throttle };
        if (server.Settings.CompactInputs)
        {
            int n = VehicleInputs.Write(packet, 512, 1, ack, tick, stackalloc VehicleInput[] { input }, default, false);
            Assert.True(n > 0);
            return server.Receive(client, packet, n);
        }
        *(InputPacketHeader*)packet = new InputPacketHeader { Magic = InputPacketHeader.Value, Count = 1, Ack = ack, FirstTick = tick };
        *(VehicleInput*)(packet + sizeof(InputPacketHeader)) = input;
        return server.Receive(client, packet, sizeof(InputPacketHeader) + sizeof(VehicleInput));
    }
}
