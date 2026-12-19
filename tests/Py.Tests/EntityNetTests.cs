using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class EntityNetTests
{
    const int K = 3;

    static uint Next(ref uint s) => NetLink.Next(ref s);

    static float Unit(ref uint s) => (Next(ref s) >> 8) * (1f / 16777216f);

    sealed class Scene
    {
        public readonly int N;
        public readonly V3[] Pos;
        public readonly V3[] Vel;
        public readonly bool[] Alive;
        public readonly NetEntity[] Entities;
        public readonly int[] Extras;
        public readonly QBody[] Table;
        public uint Seed;

        public Scene(int n, uint seed)
        {
            N = n;
            Seed = seed;
            Pos = new V3[n];
            Vel = new V3[n];
            Alive = new bool[n];
            Entities = new NetEntity[n];
            Extras = new int[n * K];
            Table = new QBody[n];
            for (int i = 0; i < n; i++)
            {
                Alive[i] = i % 3 != 2;
                Pos[i] = new V3((Unit(ref Seed) - 0.5f) * 240f, 1f, (Unit(ref Seed) - 0.5f) * 240f);
                Vel[i] = new V3((Unit(ref Seed) - 0.5f) * 40f, 0f, (Unit(ref Seed) - 0.5f) * 40f);
                Entities[i] = new NetEntity { Prefab = i % 5, User = 1000u + (uint)i, Generation = Alive[i] ? 1 : 0 };
            }

            Pos[0] = default;
            Vel[0] = new V3(3f, 0f, 1f);
            Alive[0] = true;
        }

        public void Step(long tick, bool events, in BodyQuant q, float dt)
        {
            for (int i = 0; i < N; i++)
            {
                Pos[i] += Vel[i] * dt;
                if (Pos[i].x > 150f || Pos[i].x < -150f) Vel[i].x = -Vel[i].x;
                if (Pos[i].z > 150f || Pos[i].z < -150f) Vel[i].z = -Vel[i].z;
                if (events && (Next(ref Seed) & 7) == 0) Extras[i * K + (int)(Next(ref Seed) % K)] += (int)(Next(ref Seed) % 9) - 4;
            }

            if (events)
            {
                int i = 1 + (int)(Next(ref Seed) % (uint)(N - 1));
                uint roll = Next(ref Seed) % 16;
                if (roll == 0 && Alive[i]) Alive[i] = false;
                else if (roll == 1 && !Alive[i])
                {
                    Alive[i] = true;
                    Entities[i].Generation++;
                    Entities[i].User = Next(ref Seed);
                    Entities[i].Prefab = (int)(Next(ref Seed) % 7);
                    Pos[i] = Pos[0] + new V3((Unit(ref Seed) - 0.5f) * 80f, 0f, (Unit(ref Seed) - 0.5f) * 80f);
                }
                else if (roll == 2 && Alive[i])
                {
                    Entities[i].Generation++;
                    Pos[i] = Pos[0] + new V3(10f, 0f, -10f);
                }
                else if (roll == 3 && Alive[i])
                {
                    Pos[i] = new V3(140f, 1f, 140f);
                }
            }

            var rot = Q.Identity;
            for (int i = 0; i < N; i++) Table[i] = Alive[i] ? BodyStates.Quantise(new Pose(rot, Pos[i]), Vel[i], default, in q, tick) : new QBody { Tick = tick };
        }
    }

    static bool Same(in QBody a, in QBody b) => BodyStates.Same(in a, in b) && (a.Valid == 0 || a.Tick == b.Tick);

    static void AssertSameView(in EntitySender sender, in EntityReceiver receiver, long tick)
    {
        ReadOnlySpan<QBody> want = sender.View(tick);
        ReadOnlySpan<QBody> got = receiver.Table(tick);
        Assert.Equal(want.Length, got.Length);
        ReadOnlySpan<NetEntity> we = sender.EntitiesAt(tick);
        ReadOnlySpan<NetEntity> ge = receiver.EntitiesAt(tick);
        for (int i = 0; i < want.Length; i++)
        {
            Assert.True(Same(in want[i], in got[i]), $"slot {i} tick {tick}");
            Assert.Equal(we[i].Generation, ge[i].Generation);
            Assert.Equal(we[i].User, ge[i].User);
            Assert.Equal(we[i].Prefab, ge[i].Prefab);
        }

        Assert.True(sender.ExtrasAt(tick).SequenceEqual(receiver.ExtrasAt(tick)));
    }

    [Fact]
    public void SpawnsDespawnsAndExtrasArriveReliablyUnderLossAndStayInsideTheView()
    {
        const int N = 48;
        var q = BodyQuant.Default(1f / 60f);
        var scene = new Scene(N, 77u);
        var view = StateView.Around(default, 60f, 0);
        view.Self = 0;
        var sender = EntitySender.Create(N, 32, K);
        var receiver = EntityReceiver.Create(N, 32, K);
        var down = NetLink.Create(new NetLinkSettings { Latency = 3, Jitter = 2, Loss = 0.25f, Seed = 5u, MaxPacket = 8192, MaxInFlight = 64 });
        var up = NetLink.Create(new NetLinkSettings { Latency = 3, Jitter = 1, Loss = 0.25f, Seed = 6u, MaxPacket = 64, MaxInFlight = 64 });
        int capacity = StatePacket.MaxEntityPacketBytes(N, in q, K);
        byte* packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        byte* ack = stackalloc byte[8];
        int accepted = 0, spawnsSeen = 0, despawnsSeen = 0, checkedView = 0;
        try
        {
            for (long tick = 1; tick <= 900; tick++)
            {
                bool calm = tick > 820;
                if (calm)
                {
                    down.Settings.Loss = 0f;
                    up.Settings.Loss = 0f;
                }

                scene.Step(tick, !calm, in q, 1f / 60f);
                int n = sender.Write(scene.Table, scene.Entities, scene.Extras, tick, in q, in view, default, packet, capacity);
                Assert.True(n > 0);
                ReadOnlySpan<QBody> sent = sender.View(tick);
                ReadOnlySpan<NetEntity> sentEntities = sender.EntitiesAt(tick);
                for (int i = 0; i < N; i++)
                {
                    float d = M.Length(scene.Pos[i] - scene.Pos[0]);
                    if (sent[i].Valid != 0)
                    {
                        Assert.True(scene.Alive[i], $"slot {i} dead but known at {tick}");
                        Assert.Equal(scene.Entities[i].Generation, sentEntities[i].Generation);
                        Assert.True(d <= 75.01f, $"slot {i} at {d} m known");
                    }
                    else if (scene.Alive[i] && d < 59.9f)
                    {
                        Assert.Fail($"slot {i} alive at {d} m not sent at {tick}");
                    }

                    checkedView++;
                }

                down.Send(tick, packet, n);
                while ((n = down.Receive(tick, packet, capacity)) >= 0)
                {
                    long previous = receiver.Newest;
                    ReadOnlySpan<QBody> before = receiver.Table(previous);
                    QBody[] old = before.ToArray();
                    if (receiver.Receive(packet, n, in q, tick, out long t, out NetSync sync) < 0) continue;
                    Assert.Equal(0, sync.Has);
                    accepted++;
                    AssertSameView(in sender, in receiver, t);
                    ReadOnlySpan<QBody> now = receiver.Table(t);
                    for (int i = 0; i < N && old.Length == N; i++)
                    {
                        if (old[i].Valid == 0 && now[i].Valid != 0) spawnsSeen++;
                        if (old[i].Valid != 0 && now[i].Valid == 0) despawnsSeen++;
                    }

                    *(long*)ack = t;
                    up.Send(tick, ack, 8);
                }

                while (up.Receive(tick, ack, 8) == 8) sender.Ack(*(long*)ack);
            }

            ReadOnlySpan<QBody> last = receiver.Table(receiver.Newest);
            ReadOnlySpan<NetEntity> lastEntities = receiver.EntitiesAt(receiver.Newest);
            for (int i = 0; i < N; i++)
            {
                float d = M.Length(scene.Pos[i] - scene.Pos[0]);
                if (scene.Alive[i] && d < 59f)
                {
                    Assert.True(last[i].Valid != 0);
                    Assert.Equal(scene.Entities[i].Generation, lastEntities[i].Generation);
                    Assert.Equal(scene.Entities[i].User, lastEntities[i].User);
                    for (int j = 0; j < K; j++) Assert.Equal(scene.Extras[i * K + j], receiver.ExtrasAt(receiver.Newest)[i * K + j]);
                }

                if (!scene.Alive[i] || d > 78f) Assert.True(last[i].Valid == 0, $"slot {i} alive {scene.Alive[i]} at {d} m known at {receiver.Newest}");
            }

            Assert.True(accepted > 400, accepted.ToString());
            Assert.True(spawnsSeen > 20 && despawnsSeen > 20, $"{spawnsSeen} {despawnsSeen}");
            Assert.True(receiver.Rejected > 0);
            Assert.True(checkedView > 40000);
        }
        finally
        {
            NativeMemory.AlignedFree(packet);
            sender.Dispose();
            receiver.Dispose();
            down.Dispose();
            up.Dispose();
        }
    }

    [Fact]
    public void BudgetsHoldEveryRelevantBodyGetsItsTurnAndTheSelfBodyAlwaysGoes()
    {
        const int N = 64;
        var q = BodyQuant.Default(1f / 60f);
        var scene = new Scene(N, 91u);
        for (int i = 0; i < N; i++)
        {
            scene.Alive[i] = true;
            scene.Entities[i].Generation = 1;
            scene.Pos[i] = new V3((i % 8) * 4f, 1f, (i / 8) * 4f);
        }

        var view = StateView.Around(default, 1000f, 160);
        view.Self = 9;
        var sender = EntitySender.Create(N, 16, K);
        var receiver = EntityReceiver.Create(N, 16, K);
        int capacity = StatePacket.MaxEntityPacketBytes(N, in q, K);
        byte* packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        var lastSeen = new long[N];
        try
        {
            for (long tick = 1; tick <= 120; tick++)
            {
                scene.Step(tick, false, in q, 1f / 60f);
                int n = sender.Write(scene.Table, scene.Entities, scene.Extras, tick, in q, in view, new NetSync { Has = 3, Echo = (int)tick, Hold = 1, Depth = -2 }, packet, capacity);
                Assert.InRange(n, 20, 160);
                Assert.True(receiver.Receive(packet, n, in q, tick, out long t, out NetSync sync) >= 1);
                Assert.Equal(3, sync.Has);
                Assert.Equal((int)tick, sync.Echo);
                Assert.Equal(-2, sync.Depth);
                AssertSameView(in sender, in receiver, t);
                sender.Ack(t);
                ReadOnlySpan<QBody> table = receiver.Table(t);
                Assert.Equal(t, table[9].Tick);
                for (int i = 0; i < N; i++)
                {
                    if (table[i].Valid != 0 && table[i].Tick == t) lastSeen[i] = t;
                }
            }

            for (int i = 0; i < N; i++) Assert.True(lastSeen[i] > 60, $"slot {i} last sent at {lastSeen[i]}");
        }
        finally
        {
            NativeMemory.AlignedFree(packet);
            sender.Dispose();
            receiver.Dispose();
        }
    }

    [Fact]
    public void DecodingRejectsTruncationsAndSurvivesBitFlips()
    {
        const int N = 24;
        var q = BodyQuant.Default(1f / 60f);
        var scene = new Scene(N, 5u);
        var view = StateView.All(0);
        var sender = EntitySender.Create(N, 16, K);
        int capacity = StatePacket.MaxEntityPacketBytes(N, in q, K);
        byte* packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        byte* copy = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        var table = new QBody[N];
        var entities = new NetEntity[N];
        var extras = new int[N * K];
        try
        {
            scene.Step(1, false, in q, 1f / 60f);
            Assert.True(sender.Write(scene.Table, scene.Entities, scene.Extras, 1, in q, in view, default, packet, capacity) > 0);
            sender.Ack(1);
            ReadOnlySpan<QBody> baseline = sender.View(1).ToArray();
            ReadOnlySpan<NetEntity> baseEntities = sender.EntitiesAt(1).ToArray();
            ReadOnlySpan<int> baseExtras = sender.ExtrasAt(1).ToArray();
            for (long tick = 2; tick < 12; tick++) scene.Step(tick, true, in q, 1f / 60f);
            scene.Alive[4] = false;
            scene.Entities[7].Generation++;
            scene.Step(12, false, in q, 1f / 60f);
            int n = sender.Write(scene.Table, scene.Entities, scene.Extras, 12, in q, in view, new NetSync { Has = 1, Echo = 7, Hold = 2 }, packet, capacity);
            Assert.True(n > 0);
            Assert.True(StatePacket.ReadEntityHeader(packet, n, 10, out long tick12, out long base1, out NetSync sync));
            Assert.Equal(12, tick12);
            Assert.Equal(1, base1);
            Assert.Equal(1, sync.Has);
            int records = StatePacket.DecodeEntities(packet, n, 12, baseline, baseEntities, baseExtras, K, in q, table, entities, extras, out _);
            Assert.True(records > 0);
            Assert.Equal(0, table[4].Valid);
            Assert.Equal(scene.Entities[7].Generation, entities[7].Generation);
            for (int cut = 0; cut < n; cut++) Assert.Equal(-1, StatePacket.DecodeEntities(packet, cut, 12, baseline, baseEntities, baseExtras, K, in q, table, entities, extras, out _));
            Assert.Equal(-1, StatePacket.DecodeEntities(packet, n, 12, default, default, default, K, in q, table, entities, extras, out _));
            int failed = 0;
            for (int bit = 0; bit < n * 8; bit++)
            {
                Buffer.MemoryCopy(packet, copy, capacity, n);
                copy[bit >> 3] ^= (byte)(1 << (bit & 7));
                int r = StatePacket.DecodeEntities(copy, n, 12, baseline, baseEntities, baseExtras, K, in q, table, entities, extras, out _);
                Assert.InRange(r, -1, N);
                if (r < 0) failed++;
            }

            Assert.True(failed > n, failed.ToString());
        }
        finally
        {
            NativeMemory.AlignedFree(packet);
            NativeMemory.AlignedFree(copy);
            sender.Dispose();
        }
    }

    struct Flight
    {
        public long Due;
        public int Stamp;
        public long Tick;
        public NetSync Sync;
    }

    [Fact]
    public void TheClockFindsTheServerTickAndLeadsItByHalfTheRoundTripPlusMargin()
    {
        var clock = NetClock.Create(NetClockSettings.Default(4));
        var echo = NetEcho.Create();
        var toServer = new List<Flight>();
        var toClient = new List<Flight>();
        long server = 100;
        long predicted = 0;
        long newestInput = long.MinValue;
        int upLatency = 4, downLatency = 6;
        int dilations = 0, steadyFrames = 0;
        long late = 0, consumed = 0;
        uint seed = 3u;
        for (long frame = 0; frame < 2400; frame++)
        {
            if (frame == 1200)
            {
                upLatency = 9;
                downLatency = 11;
            }

            for (int i = toServer.Count - 1; i >= 0; i--)
            {
                if (toServer[i].Due > frame) continue;
                echo.OnInput(toServer[i].Stamp, server + 1);
                if (toServer[i].Tick > newestInput) newestInput = toServer[i].Tick;
                toServer.RemoveAt(i);
            }

            echo.OnConsume(newestInput, server);
            if (clock.Synced != 0 && (frame % 1200) > 300)
            {
                consumed++;
                if (newestInput < server) late++;
            }

            server++;
            toClient.Add(new Flight { Due = frame + downLatency + (Next(ref seed) & 1), Tick = server, Sync = echo.Report(server) });
            for (int i = 0; i < toClient.Count; i++)
            {
                if (toClient[i].Due > frame) continue;
                Flight f = toClient[i];
                clock.OnState(f.Tick, in f.Sync);
                toClient.RemoveAt(i);
                i--;
            }

            int ticks = clock.Advance(predicted);
            if (clock.Synced != 0 && predicted == 0) predicted = server;
            predicted += ticks;
            if (frame % 1200 > 600)
            {
                steadyFrames++;
                if (ticks != 1) dilations++;
                long lead = predicted - server;
                Assert.InRange(lead, upLatency + 1, upLatency + 6);
            }

            if (predicted > 0) toServer.Add(new Flight { Due = frame + upLatency + (Next(ref seed) & 1), Stamp = clock.Stamp, Tick = predicted - 1 });
        }

        Assert.InRange(clock.Srtt / 256f, upLatency + downLatency - 1f, upLatency + downLatency + 2f);
        Assert.True(dilations * 8 < steadyFrames, $"{dilations} of {steadyFrames}");
        Assert.Equal(0, late);
        Assert.True(consumed > 1500);
        Assert.InRange(clock.ServerNow, server - 2, server + 2);
        Assert.True(clock.Target > clock.ServerNow);
        Assert.True(clock.Margin >= clock.Settings.MinMargin);
        Assert.True(clock.HalfRtt > 0);
        Assert.True(clock.WindowMin >= 0);
    }

    [Fact]
    public void TheClockSnapsAcrossHugeJumpsAndRaisesItsTrimWhenInputsArriveLate()
    {
        var clock = NetClock.Create(NetClockSettings.Default(4));
        clock.OnState(1000, default);
        Assert.Equal(1, clock.Synced);
        int first = clock.Advance(1000);
        Assert.True(first > 1);
        Assert.Equal(1, clock.Advance(1000 + first - 1 + 1) >= 0 ? 1 : 0);
        clock.OnState(5000, default);
        Assert.True(clock.Advance(1100) > 100);
        Assert.True(clock.Snaps > 0);
        clock.Local += 100;
        clock.OnState(clock.ServerNow, new NetSync { Has = 3, Echo = clock.Stamp - 10, Hold = 0, Depth = -3 });
        Assert.Equal(4 * 256, clock.Trim);
        clock.OnState(clock.ServerNow, new NetSync { Has = 2, Depth = -3 });
        Assert.Equal(4 * 256, clock.Trim);
        Assert.Equal(-3, clock.LastDepth);
        var echo = NetEcho.Create();
        Assert.Equal(0, echo.Report(10).Has);
        echo.OnInput(5, 20);
        echo.OnInput(4, 21);
        Assert.Equal(5, echo.Stamp);
        Assert.Equal(20, echo.At);
        echo.OnConsume(25, 22);
        echo.OnConsume(23, 22);
        echo.OnConsume(long.MinValue, 22);
        NetSync s = echo.Report(24);
        Assert.Equal(3, s.Has);
        Assert.Equal(4, s.Hold);
        Assert.Equal(1, s.Depth);
        Assert.Equal(1, echo.Report(25).Has);
    }

    [Fact]
    public void ReviveBringsABodyBackAtItsOldIdOnly()
    {
        var w = World.Create(16);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int a = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 3f, 0f)), 1f, Filter.Default);
        int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(3f, 3f, 0f)), 1f, Filter.Default);
        int c = w.AddDynamic(box, new Pose(Q.Identity, new V3(6f, 3f, 0f)), 1f, Filter.Default);
        Body template = w.Bodies[b];
        Motion motion = w.MotionRef(b);
        for (int i = 0; i < 20; i++) w.Step();
        w.Remove(a);
        w.Remove(b);
        Assert.True(w.IsFree(a) && w.IsFree(b));
        Assert.False(w.IsFree(c));
        Assert.False(w.Revive(c, in template, in motion));
        Assert.False(w.Revive(w.BodyCount + 1, in template, in motion));
        Assert.False(w.Revive(b, default, in motion));
        template.Pose = new Pose(Q.Identity, new V3(3f, 5f, 0f));
        motion.Linear = new V3(0f, 0f, 2f);
        Assert.True(w.Revive(b, in template, in motion));
        Assert.False(w.IsFree(b));
        Assert.True(w.IsFree(a));
        Assert.False(w.Revive(b, in template, in motion));
        Assert.Equal(a, w.AddDynamic(box, new Pose(Q.Identity, new V3(-3f, 3f, 0f)), 1f, Filter.Default));
        int end = w.BodyCount;
        Assert.True(w.Revive(end, in template, in motion));
        Assert.Equal(end + 1, w.BodyCount);
        byte* snap = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
        try
        {
            w.Capture(snap);
            for (int i = 0; i < 30; i++) w.Step();
            ulong d = w.Digest();
            Assert.True(w.Bodies[b].Pose.pos.z > 0.5f);
            w.Restore(snap);
            for (int i = 0; i < 30; i++) w.Step();
            Assert.Equal(d, w.Digest());
        }
        finally
        {
            NativeMemory.AlignedFree(snap);
            w.Dispose();
        }
    }
}
