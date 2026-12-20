using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public unsafe class LagGenerationTests
{
    static VehicleNetServer Server(bool lifecycle)
    {
        const int maxState = 128 * 1024;
        var settings = lifecycle
            ? VehicleNetSettings.Production(maxState, NetScene.Dt, 500f, 0)
            : VehicleNetSettings.Default(maxState);
        return VehicleNetServer.Create(NetScene.Build(3), settings, [0]);
    }

    static ShotCommand At(long tick, float fraction, V3 target) => new ShotCommand
    {
        Tick = tick, Fraction = fraction, From = target - 4f * V3.Forward,
        To = target + 4f * V3.Forward, Filter = Filter.Default
    };

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RespawnHoldsThePreviousPoseUntilTheNextTick(bool lifecycle)
    {
        var server = Server(lifecycle);
        try
        {
            int body = server.Sim.BodyIds[1];
            long tick = server.Tick;
            var old = server.Sim.CarPose(1);
            Assert.True(server.DespawnCar(1));
            Assert.True(server.SpawnCar(1, new Pose(Q.Identity, old.pos + 50f * V3.Right), default, 1u));
            Assert.True(server.Step());
            var current = server.Sim.CarPose(1);
            var between = (old.pos + current.pos) * 0.5f;
            Assert.True(server.Lag.TryGetPose(tick, 0.5f, body, out var held));
            Assert.Equal(old, held);
            var phantom = At(tick, 0.5f, between);
            var ray = new RayInput(phantom.From, phantom.To, phantom.Filter);
            Assert.False(server.Lag.CastRay(server.Sim.World, tick, 0.5f, ray, out _));
            var shot = At(tick, 0.5f, old.pos);
            ray = new RayInput(shot.From, shot.To, shot.Filter);
            Assert.True(server.Lag.CastRay(server.Sim.World, tick, 0.5f, ray, out var hit));
            Assert.Equal(body, hit.Body);
            Assert.False(server.Shoot(0, phantom));
            Assert.False(server.Shoot(0, shot));
            Assert.True(server.Shoot(0, At(server.Tick, 0f, current.pos)));
            Assert.Equal(body, server.Shots[2].Hit.Body);
        }
        finally
        {
            server.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RetiredRecipientBlocksTheRayWithoutPassingAHitToItsReplacement(bool lifecycle)
    {
        var server = Server(lifecycle);
        try
        {
            var old = server.Sim.CarPose(1);
            var shot = At(server.Tick, 0f, old.pos);
            shot.From = old.pos - 4f * V3.Right;
            shot.To = old.pos + 18f * V3.Right;
            Assert.True(server.Shoot(0, shot));
            Assert.Equal(server.Sim.BodyIds[1], server.Shots[0].Hit.Body);
            Assert.True(server.DespawnCar(1));
            Assert.False(server.Shoot(0, shot));
            Assert.True(server.SpawnCar(1, old, default, 1u));
            Assert.False(server.Shoot(0, shot));
            Assert.True(server.Step());
            Assert.False(server.Shoot(0, shot));
            for (int i = 1; i < 4; i++)
            {
                Assert.Equal(1, server.Shots[i].Accepted);
                Assert.Equal(-1, server.Shots[i].Hit.Body);
            }
            shot.Tick = server.Tick;
            Assert.True(server.Shoot(0, shot));
            Assert.Equal(server.Sim.BodyIds[1], server.Shots[4].Hit.Body);
            Assert.Equal(1, server.Shots[0].TargetGeneration);
            Assert.Equal(2, server.Shots[4].TargetGeneration);
            if (lifecycle) Assert.Equal(server.Entities[1].Generation, server.Shots[4].TargetGeneration);
        }
        finally
        {
            server.Dispose();
        }
    }

    [Fact]
    public void EmptyRayIsAnAcceptedMiss()
    {
        var server = Server(true);
        try
        {
            var shot = At(server.Tick, 0f, new V3(-30f, 1f, 0f));
            Assert.False(server.Shoot(0, shot));
            Assert.Equal(1, server.Shots[0].Accepted);
            Assert.Equal(-1, server.Shots[0].Hit.Body);
            Assert.Equal(1f, server.Shots[0].Hit.Fraction);
            Assert.Equal(shot.To, server.Shots[0].Hit.Position);
        }
        finally
        {
            server.Dispose();
        }
    }
}
