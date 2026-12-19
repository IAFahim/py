using System;
using System.Collections.Generic;
using Py.Vehicles.Testing;
using Xunit;
using Xunit.Abstractions;

namespace Py.Vehicles.Tests
{
    public unsafe class BandwidthLoopTests
    {
        const int MaxState = 128 * 1024;
        readonly ITestOutputHelper output;

        public BandwidthLoopTests(ITestOutputHelper output) => this.output = output;

        static NetLinkSettings Link(int latency, int jitter, float loss, uint seed) => new NetLinkSettings
        {
            Latency = latency,
            Jitter = jitter,
            Loss = loss,
            Seed = seed,
            MaxPacket = 140 * 1024,
            MaxInFlight = 64,
        };

        static VehicleNetSettings Quantised(float radius, int budget)
        {
            var s = VehicleNetSettings.Relevant(MaxState, NetScene.Dt, radius, budget);
            s.Lead = 8;
            return s;
        }

        static VehicleNetSettings Whole()
        {
            var s = VehicleNetSettings.Default(MaxState);
            s.Lead = 8;
            return s;
        }

        [Fact]
        public void WithQuantisedAuthorityEveryPredictedOwnCarTickEqualsTheServerBitForBit()
        {
            using var h = new NetHarness(4, 4, Link(6, 0, 0f, 11u), Link(6, 0, 0f, 12u), Quantised(0f, 0));
            var server = new Dictionary<(int, long), ulong>();
            var client = new Dictionary<(int, long), ulong>();
            long synced = long.MaxValue;
            for (int t = 0; t < 360; t++)
            {
                h.ReceiveAtServer();
                h.StepServer();
                for (int c = 0; c < 4; c++) server[(c, h.ServerTick)] = h.Server.Sim.CarDigest(c);
                h.SendSnapshots();
                for (int c = 0; c < 4; c++)
                {
                    h.StepClient(c);
                    if (h.Clients[c].Synced)
                    {
                        client[(c, h.Clients[c].Tick)] = h.Clients[c].Sim.CarDigest(c);
                        if (synced == long.MaxValue) synced = h.Clients[c].Tick;
                    }
                }

                h.Time++;
            }

            int compared = 0;
            foreach (var kv in client)
            {
                if (kv.Key.Item2 <= synced + 40 || !server.TryGetValue(kv.Key, out ulong s)) continue;
                Assert.Equal(s, kv.Value);
                compared++;
            }

            Assert.True(compared > 4 * 280, $"compared {compared}");
            Assert.True(h.Server.StatePackets > 4 * 300, h.Server.StatePackets.ToString());
            Assert.True(h.Server.JoinPackets <= 4 * 20, h.Server.JoinPackets.ToString());
            for (int c = 0; c < 4; c++)
            {
                Assert.Equal(0, h.Clients[c].Rejected);
                Assert.Equal(0f, h.Clients[c].LastError);
                Assert.True(h.Clients[c].Offset.IsZero);
                Assert.True(h.Clients[c].Corrections > 300);
            }

            output.WriteLine($"quantised: {(double)h.Server.StateBytes / h.Server.StatePackets:F1} B per state packet for 4 cars; compared {compared} ticks");
        }

        static (double Bytes, long Rejected, float Error) Lossy(int workers, out List<ulong> digests)
        {
            digests = new List<ulong>();
            using var h = new NetHarness(6, 3, Link(6, 3, 0.1f, 21u), Link(6, 3, 0.1f, 22u), Quantised(40f, 700), workers, steps: true);
            for (int t = 0; t < 480; t++)
            {
                if (t == 360)
                {
                    for (int c = 0; c < 3; c++)
                    {
                        h.Up[c].Settings.Loss = 0f;
                        h.Up[c].Settings.Jitter = 0;
                        h.Down[c].Settings.Loss = 0f;
                        h.Down[c].Settings.Jitter = 0;
                    }
                }

                h.Tick();
                digests.Add(h.Server.Sim.Digest());
                for (int c = 0; c < 3; c++) digests.Add(h.Clients[c].Sim.CarDigest(c));
            }

            long rejected = 0;
            float error = 0f;
            for (int c = 0; c < 3; c++)
            {
                Assert.True(h.Clients[c].Synced);
                rejected += h.Clients[c].Rejected;
                error = MathF.Max(error, h.Clients[c].LastError);
            }

            return ((double)h.Server.DeltaBytes / h.Server.SnapshotsSent, rejected, error);
        }

        [Fact]
        public void UnderLossAndJitterQuantisedClientsConvergeAndResimulateIdenticallyOnOneAndFourWorkers()
        {
            var one = Lossy(1, out List<ulong> a);
            var four = Lossy(4, out List<ulong> b);
            Assert.Equal(a, b);
            output.WriteLine($"lossy quantised: {one.Bytes:F1} B per snapshot per client, rejected {one.Rejected}, final error {one.Error}");
            Assert.Equal(0f, one.Error);
            Assert.Equal(one.Bytes, four.Bytes);
        }

        static double Measure(int cars, int clients, in VehicleNetSettings settings, int ticks, out double full)
        {
            using var h = new NetHarness(cars, clients, Link(6, 1, 0f, 31u), Link(6, 1, 0f, 32u), settings);
            for (int t = 0; t < 60; t++) h.Tick();
            long bytes0 = h.Server.DeltaBytes;
            long sent0 = h.Server.SnapshotsSent;
            long full0 = h.Server.FullBytes;
            for (int t = 0; t < ticks; t++) h.Tick();
            for (int c = 0; c < clients; c++) Assert.True(h.Clients[c].Synced);
            long sent = h.Server.SnapshotsSent - sent0;
            full = (double)(h.Server.FullBytes - full0) / sent;
            return (double)(h.Server.DeltaBytes - bytes0) / sent;
        }

        [Fact]
        public void RelevantQuantisedStateIsFarSmallerThanTheWholeWorldDeltaFor16And64Cars()
        {
            foreach (int cars in new[] { 16, 64 })
            {
                double whole = Measure(cars, 4, Whole(), 240, out double full);
                double all = Measure(cars, 4, Quantised(0f, 0), 240, out _);
                double near = Measure(cars, 4, Quantised(60f, 0), 240, out _);
                double budget = Measure(cars, 4, Quantised(60f, 96), 240, out _);
                output.WriteLine($"{cars} cars, bytes per snapshot per client: full {full:F0}, whole-world delta {whole:F0}, quantised all bodies {all:F0} ({whole / all:F1}x), within 60 m {near:F0} ({whole / near:F1}x), within 60 m and 96 B budget {budget:F0} ({whole / budget:F1}x)");
                Assert.True(all * 4 < whole, $"{cars}: all {all} whole {whole}");
                Assert.True(near <= all);
                Assert.True(budget <= 96.0);
                Assert.True(near * 8 < whole, $"{cars}: near {near} whole {whole}");
            }
        }

        [Fact]
        public void WarmQuantisedServerAndClientTicksAllocateNothing()
        {
            using var h = new NetHarness(8, 2, Link(6, 2, 0.1f, 61u), Link(6, 2, 0.1f, 62u), Quantised(50f, 400), steps: true);
            for (int t = 0; t < 120; t++) h.Tick();
            Pose sink = default;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 240; t++)
            {
                h.Tick();
                h.Clients[0].RemotePose(1, out Pose p);
                sink.pos += p.pos;
            }

            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0L, allocated);
            Assert.True(float.IsFinite(sink.pos.x));
        }
    }
}
