using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public unsafe class RaceRoundTests
{
    readonly Gate[] gates =
    {
        new Gate(Pose.Identity, 2, 2),
        new Gate(new Pose(Q.Identity, new V3(0, 0, 10)), 2, 2)
    };

    static NetEntity[] Roster(int count)
    {
        var roster = new NetEntity[count];
        for (int i = 0; i < count; i++) roster[i] = new NetEntity { User = (uint)(i + 100), Generation = i + 1 };
        return roster;
    }

    static RaceMovement Cross(NetEntity entity, float z = 0) =>
        new() { Entity = entity, From = new V3(0, 0, z - 1), To = new V3(0, 0, z + 1) };

    [Fact]
    public void CountdownOrderedGatesAndInclusiveGraceFreezeResults()
    {
        var roster = Roster(3);
        var rows = new RaceStanding[3];
        var moves = Array.ConvertAll(roster, e => Cross(e));
        var race = new RaceRound();
        Assert.True(race.Begin(7, 10, 90, 2, 1, 2, roster, rows));
        Assert.True(race.Step(9, gates, moves, rows));
        Assert.All(rows, r => Assert.Equal(0, r.Progress.Lap));
        Assert.True(race.Step(10, gates, moves, rows));
        Assert.False(race.Step(10, gates, moves, rows));
        Assert.False(race.Step(9, gates, moves, rows));
        Assert.False(race.Step(11, gates, moves.AsSpan(0, 2), rows));
        Assert.False(race.Step(11, gates.AsSpan(0, 1), moves, rows));
        Assert.False(race.Step(11, gates, moves, rows.AsSpan(0, 2)));
        moves[0] = Cross(roster[0], 10);
        moves[1] = Cross(roster[1], 10);
        moves[2].To.x = float.NaN;
        Assert.False(race.Step(11, gates, moves, rows));
        Assert.Equal(10, race.Tick);
        Assert.All(rows, r => Assert.Equal(1, r.Progress.Next));
        moves[2] = Cross(roster[2]);
        Assert.True(race.Step(11, gates, moves, rows));
        moves[1] = Cross(roster[1]);
        Assert.True(race.Step(12, gates, moves, rows));
        Assert.Equal(14, race.Deadline);
        Assert.Equal(1, rows[1].Rank);
        moves[1] = Cross(roster[1], 10);
        Assert.True(race.Step(13, gates, moves, rows));
        Assert.Equal(12, rows[1].Progress.LastTick);
        moves[0] = Cross(roster[0]);
        Assert.True(race.Step(14, gates, moves, rows));
        Assert.True(race.Closed);
        Assert.Equal(2, rows[0].Rank);
        Assert.Equal(14, rows[0].Progress.LastTick);
        Assert.False(Race.Finished(rows[2].Progress, race.Laps));
        Assert.False(race.Step(15, gates, moves, rows));
        Assert.Equal(14, race.Tick);
    }

    [Fact]
    public void ChangedIdentityCannotAdvanceAndSkippedDeadlineCannotAwardALateCrossing()
    {
        var roster = Roster(2);
        var rows = new RaceStanding[2];
        var race = new RaceRound();
        var moves = new[] { Cross(roster[0]), Cross(roster[1]) };
        Assert.True(race.Begin(1, 0, 2, 1, 1, 2, roster, rows));
        moves[0].Entity.User++;
        moves[1].Entity.Generation++;
        Assert.True(race.Step(0, gates, moves, rows));
        Assert.All(rows, r => Assert.Equal(0, r.Progress.Lap));
        moves[0] = Cross(roster[0]);
        moves[1] = Cross(roster[1]);
        Assert.True(race.Step(1, gates, moves, rows));
        moves[0] = Cross(roster[0], 10);
        Assert.True(race.Step(3, gates, moves, rows));
        Assert.True(race.Closed);
        Assert.Equal(2, race.Tick);
        Assert.All(rows, r => Assert.Equal(1, r.Progress.Next));
    }

    [Fact]
    public void FullFieldTiesAndLargeTicksRoundTripWithoutABaseline()
    {
        int count = RaceRound.MaxRacers;
        var roster = Roster(count);
        var rows = new RaceStanding[count];
        var remote = new RaceStanding[count];
        var moves = Array.ConvertAll(roster, e => Cross(e));
        var race = new RaceRound();
        var client = new RaceRound();
        long start = long.MaxValue - uint.MaxValue;
        Assert.True(race.Begin(uint.MaxValue, start, long.MaxValue, 0, 1, 1, roster, rows));
        Assert.True(race.Step(start, gates.AsSpan(0, 1), moves, rows));
        Assert.True(race.Step(long.MaxValue, gates.AsSpan(0, 1), moves, rows));
        Assert.True(race.Closed);
        Assert.InRange(race.PacketBytes, 1, 1200);
        byte* packet = stackalloc byte[race.PacketBytes + 1];
        packet[race.PacketBytes] = 37;
        Assert.Equal(race.PacketBytes, race.Write(rows, packet, race.PacketBytes + 1));
        Assert.Equal(37, packet[race.PacketBytes]);
        Assert.True(client.Receive(race.Id, packet, race.PacketBytes, remote));
        Assert.Equal(race, client);
        Assert.Equal(rows, remote);
        for (int i = 0; i < count; i++)
        {
            Assert.Equal(i + 1, remote[i].Rank);
            Assert.Equal(long.MaxValue, remote[i].Progress.LastTick);
        }
    }

    [Fact]
    public void StaleTruncatedAndInconsistentPacketsLeaveTheLastCompleteBoardIntact()
    {
        var roster = Roster(2);
        var rows = new RaceStanding[2];
        var remote = new RaceStanding[2];
        var moves = Array.ConvertAll(roster, e => Cross(e));
        var race = new RaceRound();
        var client = new RaceRound();
        Assert.True(race.Begin(5, 10, 99, 10, 1, 2, roster, rows));
        int n = race.PacketBytes;
        byte* packet = stackalloc byte[n + 1];
        Assert.Equal(-1, race.Write(rows, packet, n));
        Assert.True(race.Step(9, gates, moves, rows));
        Assert.Equal(-1, race.Write(rows, packet, n - 1));
        Assert.Equal(n, race.Write(rows, packet, n));
        Assert.False(client.Receive(6, packet, n, remote));
        Assert.True(client.Receive(5, packet, n, remote));
        Assert.False(client.Receive(5, packet, n, remote));
        var previous = remote.ToArray();
        var state = client;
        Assert.True(race.Step(10, gates, moves, rows));
        Assert.Equal(n, race.Write(rows, packet, n));
        for (int length = 0; length < n; length++) Assert.False(client.Receive(5, packet, length, remote));
        Assert.False(client.Receive(5, packet, n + 1, remote));
        Assert.False(client.Receive(5, packet, n, remote.AsSpan(0, 1)));
        for (int i = 0; i < 2; i++)
        {
            if (i == 0) rows[1].User++;
            else rows[1].Generation++;
            Assert.Equal(n, race.Write(rows, packet, n));
            Assert.False(client.Receive(5, packet, n, remote));
            rows[1].User = roster[1].User;
            rows[1].Generation = roster[1].Generation;
        }
        Assert.Equal(n, race.Write(rows, packet, n));
        packet[n - 1] = (byte)rows[0].Rank;
        Assert.False(client.Receive(5, packet, n, remote));
        Assert.Equal(previous, remote);
        Assert.Equal(state, client);
        Assert.Equal(n, race.Write(rows, packet, n));
        Assert.True(client.Receive(5, packet, n, remote));
        Assert.Equal(rows, remote);
    }

    [Fact]
    public void ANewBoardCannotReverseAPartialOrCompletedLead()
    {
        var roster = Roster(2);
        var rows = new RaceStanding[2];
        var remote = new RaceStanding[2];
        var moves = new[] { Cross(roster[0]), default };
        var race = new RaceRound();
        Assert.True(race.Begin(4, 1, 100, 10, 1, 1, roster, rows));
        byte* packet = stackalloc byte[1200];
        int n = race.PacketBytes;
        for (int tick = 1; tick <= 3; tick++)
        {
            if (tick == 2) moves[1] = Cross(roster[1]);
            Assert.True(race.Step(tick, gates.AsSpan(0, 1), moves, rows));
            Assert.Equal(n, race.Write(rows, packet, n));
            packet[n - 18] = 2;
            packet[n - 1] = 1;
            var client = new RaceRound();
            Assert.False(client.Receive(4, packet, n, remote));
            Assert.Equal(default, client);
            Assert.Equal(new RaceStanding[2], remote);
            (rows[0].Rank, rows[1].Rank) = (2, 1);
            Assert.Equal(-1, race.Write(rows, packet, n));
            (rows[0].Rank, rows[1].Rank) = (1, 2);
        }
    }

    [Fact]
    public void AnEntrantCannotPassTwoGatesInOneTickEvenAfterLostBoards()
    {
        var roster = Roster(1);
        var rows = new RaceStanding[1];
        var remote = new RaceStanding[1];
        var moves = new RaceMovement[1];
        var race = new RaceRound();
        var client = new RaceRound();
        Assert.True(race.Begin(4, 1, 100, 10, 3, 1, roster, rows));
        byte* packet = stackalloc byte[1200];
        int n = race.PacketBytes;
        Assert.True(race.Step(9, gates.AsSpan(0, 1), moves, rows));
        Assert.True(client.Receive(4, packet, race.Write(rows, packet, n), remote));
        moves[0] = Cross(roster[0]);
        Assert.True(race.Step(10, gates.AsSpan(0, 1), moves, rows));
        Assert.Equal(n, race.Write(rows, packet, n));
        packet[n - 9] = 2;
        Assert.False(client.Receive(4, packet, n, remote));
        Assert.Equal(9, client.Tick);
        Assert.Equal(0, remote[0].Progress.Lap);
        var late = new RaceRound();
        packet[n - 5] = 0;
        Assert.False(late.Receive(4, packet, n, remote));
        Assert.True(race.Step(11, gates.AsSpan(0, 1), moves, rows));
        Assert.True(client.Receive(4, packet, race.Write(rows, packet, n), remote));
        Assert.Equal(2, remote[0].Progress.Lap);
    }

    [Fact]
    public void InvalidSetupCannotReplaceAnExistingRound()
    {
        var roster = Roster(2);
        var rows = new RaceStanding[2];
        var race = new RaceRound();
        Assert.True(race.Begin(1, 10, 20, 2, 3, 4, roster, rows));
        var previous = race;
        var original = rows.ToArray();
        Assert.False(race.Begin(0, 10, 20, 2, 3, 4, roster, rows));
        Assert.False(race.Begin(2, 20, 10, 2, 3, 4, roster, rows));
        Assert.False(race.Begin(2, 0, 1L << 32, 2, 3, 4, roster, rows));
        Assert.False(race.Begin(2, 10, 20, -1, 3, 4, roster, rows));
        Assert.False(race.Begin(2, 10, 20, 2, 3, 0, roster, rows));
        Assert.False(race.Begin(2, 10, 20, 2, 65534, 65535, roster, rows));
        Assert.False(race.Begin(2, 10, 20, 2, 3, 4, Roster(65), new RaceStanding[65]));
        roster[0].User++;
        roster[1].Generation = 0;
        Assert.False(race.Begin(2, 10, 20, 2, 3, 4, roster, rows));
        Assert.Equal(previous, race);
        Assert.Equal(original, rows);
    }

    [Fact]
    public void CompleteUnalignedPacketHasStableLittleEndianFields()
    {
        const long start = (1L << 32) + 1;
        NetEntity[] roster = { new NetEntity { User = 0xAABBCCDD, Generation = 0x01020304 } };
        var rows = new RaceStanding[1];
        var race = new RaceRound();
        Assert.True(race.Begin(0x11223344, start, start + 10, 5, 2, 2, roster, rows));
        Assert.True(race.Step(start + 2, gates, new[] { Cross(roster[0]) }, rows));
        byte* packet = stackalloc byte[57];
        packet[0] = packet[56] = 37;
        Assert.Equal(55, race.Write(rows, packet + 1, 55));
        Assert.Equal(37, packet[0]);
        Assert.Equal(37, packet[56]);
        byte[] expected = Convert.FromHexString("BA0144332211010000000100000003000000010000000B000000010000000200020005000000DDCCBBAA04030201010001000200000001");
        Assert.True(expected.AsSpan().SequenceEqual(new ReadOnlySpan<byte>(packet + 1, 55)));
        var client = new RaceRound();
        var remote = new RaceStanding[1];
        Assert.True(client.Receive(race.Id, packet + 1, 55, remote));
        Assert.Equal(rows, remote);
        Assert.Equal(race, client);
    }

    [Fact]
    public void LaterFramesCannotRewriteAFinishTimeOrRank()
    {
        var roster = Roster(2);
        var rows = new RaceStanding[2];
        var remote = new RaceStanding[2];
        var moves = new[] { Cross(roster[0]), default };
        var race = new RaceRound();
        var client = new RaceRound();
        Assert.True(race.Begin(1, 1, 100, 10, 1, 1, roster, rows));
        Assert.True(race.Step(1, gates.AsSpan(0, 1), moves, rows));
        Assert.True(race.Step(2, gates.AsSpan(0, 1), moves, rows));
        byte* packet = stackalloc byte[1200];
        Assert.True(client.Receive(1, packet, race.Write(rows, packet, 1200), remote));
        Assert.True(race.Step(3, gates.AsSpan(0, 1), moves, rows));
        rows[0].Progress.LastTick = 3;
        Assert.False(client.Receive(1, packet, race.Write(rows, packet, 1200), remote));
        rows[0].Progress.LastTick = 2;
        rows[0].Rank = 2;
        rows[1].Rank = 1;
        Assert.False(client.Receive(1, packet, race.Write(rows, packet, 1200), remote));
        Assert.Equal(2, client.Tick);
        Assert.Equal(2, remote[0].Progress.LastTick);
        Assert.Equal(1, remote[0].Rank);
    }

    [Fact]
    public void LateJoinAndReconnectRecoverOutOfViewProgressOverLossAndJitter()
    {
        var settings = VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 0.25f, 600);
        var link = NetLinkSettings.Lossless(2, 1200, 32);
        link.Loss = 0.25f;
        link.Jitter = 6;
        using var world = new NetHarness(3, 1, link, link, settings);
        var race = new RaceRound();
        var board = new RaceRound();
        var rows = new RaceStanding[3];
        var remote = new RaceStanding[3];
        var moves = new RaceMovement[3];
        Gate[] course =
        {
            new Gate(new Pose(Q.Identity, new V3(0, 0, 0.15f)), 50f, 5f),
            new Gate(new Pose(Q.Identity, new V3(0, 0, 0.80f)), 50f, 5f)
        };
        Assert.True(race.Begin(8, 1, 200, 30, 1, course.Length, world.Server.Entities.AsSpan(), rows));
        byte* packet = stackalloc byte[1200];
        var updates = NetLink.Create(link);
        try
        {
            int droppedOld = 0;
            for (int t = 1; t <= 250; t++)
            {
                if (t == 90)
                {
                    Assert.True(world.Server.DespawnCar(2));
                    Assert.True(world.Server.SpawnCar(2, new Pose(Q.Identity, new V3(20, 1, 0)), default, 123));
                }
                for (int i = 0; i < moves.Length; i++)
                {
                    moves[i].Entity = world.Server.Entities[i];
                    moves[i].From = world.Server.Sim.CarPose(i).pos;
                }
                world.TickAdaptive();
                for (int i = 0; i < moves.Length; i++) moves[i].To = world.Server.Sim.CarPose(i).pos;
                if (!race.Closed) Assert.True(race.Step(world.ServerTick, course, moves, rows));
                if (t == 150)
                {
                    Assert.True(board.Tick >= 80);
                    Assert.True(remote[1].Progress.Lap >= 1);
                    Assert.False(world.Clients[0].RemotePose(1, out _));
                    board = default;
                    remote.AsSpan().Clear();
                    updates.Clear();
                }
                if (t < 80) continue;
                int bytes = race.Write(rows, packet, 1200);
                Assert.Equal(race.PacketBytes, bytes);
                updates.Send(t, packet, bytes);
                int n;
                while ((n = updates.Receive(t, packet, 1200)) >= 0)
                {
                    long before = board.Tick;
                    if (!board.Receive(8, packet, n, remote))
                    {
                        Assert.Equal(before, board.Tick);
                        if (!board.Closed) droppedOld++;
                    }
                }
            }
            Assert.True(updates.Lost > 0);
            Assert.True(droppedOld > 0);
            Assert.True(board.Closed);
            Assert.Equal(race, board);
            Assert.Equal(rows, remote);
            Assert.Equal(2u, remote[2].User);
            Assert.NotEqual(world.Server.Entities[2].Generation, remote[2].Generation);
            Assert.True(remote[1].Progress.LastTick > 0);
        }
        finally { updates.Dispose(); }
    }

    [Fact]
    public void WarmStepAndStandingsUseCallerStorageWithoutAllocating()
    {
        var roster = Roster(32);
        var rows = new RaceStanding[32];
        var remote = new RaceStanding[32];
        var moves = Array.ConvertAll(roster, e => new RaceMovement { Entity = e });
        var race = new RaceRound();
        var board = new RaceRound();
        Assert.True(race.Begin(1, 1, 2000, 120, 3, 2, roster, rows));
        byte* packet = stackalloc byte[race.PacketBytes];
        bool ok = true;
        long before = 0;
        for (int i = 1; i <= 1024; i++)
        {
            if (i == 32)
            {
                before = GC.GetAllocatedBytesForCurrentThread();
                ok &= race.Begin(2, i, 2000, 120, 3, 2, roster, rows);
                board = default;
            }
            ok &= race.Step(i, gates, moves, rows);
            int n = race.Write(rows, packet, race.PacketBytes);
            ok &= board.Receive(race.Id, packet, n, remote);
        }
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.True(ok);
        Assert.Equal(1024, board.Tick);
        Assert.Equal(0, allocated);
    }
}
