using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public unsafe class ProxyPoseTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void NeverInterpolateAcrossAReusedCarSlot(bool sendDespawn)
    {
        var settings = VehicleNetSettings.Production(65536, NetScene.Dt, 100, 600);
        var server = VehicleNetServer.Create(NetScene.Build(2), settings, new[] { 0 });
        var client = VehicleNetClient.Create(NetScene.Build(2), settings, 0);
        try
        {
            byte* packet = stackalloc byte[server.MaxSnapshotPacket];
            Deliver(ref server, ref client, packet);
            Assert.True(client.PoseAt(1, 0, 0, out var old));
            Assert.True(server.DespawnCar(1));
            if (sendDespawn)
            {
                Assert.True(server.Step());
                Deliver(ref server, ref client, packet);
                Assert.False(client.PoseAt(1, 1, 0, out _));
            }
            Assert.True(server.SpawnCar(1, new Pose(Q.Identity, new V3(50, 0.75f, 0)), default, 17));
            Assert.True(server.Step());
            Deliver(ref server, ref client, packet);
            Assert.True(client.PoseAt(1, 0, 0.5f, out var halfway));
            Assert.Equal(old.pos.x, halfway.pos.x);
            if (sendDespawn) Assert.False(client.PoseAt(1, 1, 0.5f, out _));
            Assert.True(client.PoseAt(1, server.Tick, 0, out var replacement));
            Assert.InRange(replacement.pos.x, 49.99f, 50.01f);
            Assert.True(client.PoseAt(0, 0, 0.5f, out var local));
            Assert.InRange(local.pos.x, -0.01f, 0.01f);
        }
        finally
        {
            client.Dispose();
            server.Dispose();
        }
    }

    static void Deliver(ref VehicleNetServer server, ref VehicleNetClient client, byte* packet)
    {
        int n = server.WriteSnapshot(0, packet, server.MaxSnapshotPacket);
        Assert.True(n > 0);
        Assert.True(client.Receive(packet, n));
        client.Step(default, server.Tick);
    }
}
