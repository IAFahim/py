using System;
using System.Collections.Generic;
using Py.Vehicles.Testing;
using Xunit;
using Xunit.Abstractions;

namespace Py.Vehicles.Tests
{
    public unsafe class NetLoopTests
    {
        const int MaxState = 64 * 1024;
        readonly ITestOutputHelper output;

        public NetLoopTests(ITestOutputHelper output) => this.output = output;

        static NetLinkSettings Link(int latency, int jitter, float loss, uint seed) => new NetLinkSettings
        {
            Latency = latency,
            Jitter = jitter,
            Loss = loss,
            Seed = seed,
            MaxPacket = 72 * 1024,
            MaxInFlight = 64,
        };

        static VehicleNetSettings Net(int lead) {
            var s = VehicleNetSettings.Default(MaxState);
            s.Lead = lead;
            return s;
        }

        [Fact]
        public void WithoutLossOrLateInputsEveryPredictedTickEqualsTheServerBitForBit()
        {
            using var h = new NetHarness(4, 4, Link(6, 0, 0f, 11u), Link(6, 0, 0f, 12u), Net(8));
            var server = new Dictionary<(int, long), ulong>();
            var client = new Dictionary<(int, long), ulong>();
            long synced = long.MaxValue;
            long lateAtWarm = -1;
            for (int t = 0; t < 360; t++)
            {
                if (t == 40) lateAtWarm = h.Server.LateInputs;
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
            Assert.Equal(lateAtWarm, h.Server.LateInputs);
            for (int c = 0; c < 4; c++)
            {
                Assert.True(h.Clients[c].Corrections > 300);
                Assert.Equal(0f, h.Clients[c].LastError);
                Assert.True(h.Clients[c].Offset.IsZero);
                Assert.Equal(13, h.Clients[c].LastResimTicks);
            }

            Pose end = h.Server.Sim.CarPose(0);
            output.WriteLine($"car 0 at {end.pos.x:F2}, {end.pos.z:F2}; compared {compared} ticks");
            Assert.True(M.Length(end.pos) > 40f);
        }

        sealed class Run
        {
            public readonly List<ulong> ServerDigests = new List<ulong>();
            public readonly List<ulong> ClientDigests = new List<ulong>();
            public readonly List<float> CorrectedErrors = new List<float>();
            public readonly List<float> PredictionErrors = new List<float>();
            public float RenderedJerk;
            public float RawJerk;
            public float MaxRawError;
            public long Resims;
            public long Corrections;
            public long Late;
            public long Delta;
            public long Full;
            public long Snapshots;
            public float FinalError;
            public bool FinalOffsetZero;
        }

        static Run Converge(int workers, int ticks, int calm)
        {
            var run = new Run();
            using var h = new NetHarness(4, 4, Link(6, 3, 0.1f, 21u), Link(6, 3, 0.1f, 22u), Net(8), workers, steps: true);
            var serverPose = new Dictionary<long, Pose>();
            var predicted = new Dictionary<long, Pose>();
            var rendered = new List<V3>();
            var raw = new List<V3>();
            var corrections = new List<(long, V3)>();
            for (int t = 0; t < ticks + calm; t++)
            {
                if (t == ticks)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        h.Up[c].Settings.Loss = 0f;
                        h.Up[c].Settings.Jitter = 0;
                        h.Down[c].Settings.Loss = 0f;
                        h.Down[c].Settings.Jitter = 0;
                    }
                }

                h.ReceiveAtServer();
                h.StepServer();
                serverPose[h.ServerTick] = h.Server.Sim.CarPose(0);
                run.ServerDigests.Add(h.Server.Sim.Digest());
                h.SendSnapshots();
                for (int c = 0; c < 4; c++)
                {
                    h.StepClient(c);
                    run.ClientDigests.Add(h.Clients[c].Sim.Digest());
                }

                ref VehicleNetClient me = ref h.Clients[0];
                if (me.Synced)
                {
                    predicted[me.Tick] = me.Sim.CarPose(0);
                    rendered.Add(me.Rendered.pos);
                    raw.Add(me.Sim.CarPose(0).pos);
                    if (me.LastResimTicks > 0)
                    {
                        corrections.Add((me.CorrectedTick, me.Corrected.pos));
                        run.MaxRawError = MathF.Max(run.MaxRawError, me.LastError);
                    }
                }

                h.Time++;
            }

            foreach (var (tick, pos) in corrections)
            {
                if (serverPose.TryGetValue(tick, out Pose truth)) run.CorrectedErrors.Add(M.Length(truth.pos - pos));
            }

            foreach (var kv in predicted)
            {
                if (serverPose.TryGetValue(kv.Key, out Pose truth)) run.PredictionErrors.Add(M.Length(truth.pos - kv.Value.pos));
            }

            for (int i = 2; i < rendered.Count; i++)
            {
                run.RenderedJerk = MathF.Max(run.RenderedJerk, M.Length(rendered[i] - rendered[i - 1] * 2f + rendered[i - 2]));
                run.RawJerk = MathF.Max(run.RawJerk, M.Length(raw[i] - raw[i - 1] * 2f + raw[i - 2]));
            }

            ref VehicleNetClient last = ref h.Clients[0];
            run.Resims = last.ResimTicks;
            run.Corrections = last.Corrections;
            run.Late = h.Server.LateInputs;
            run.Delta = h.Server.DeltaBytes;
            run.Full = h.Server.FullBytes;
            run.Snapshots = h.Server.SnapshotsSent;
            run.FinalError = last.LastError;
            run.FinalOffsetZero = last.Offset.IsZero;
            return run;
        }

        static float Percentile(List<float> values, float p)
        {
            var sorted = new List<float>(values);
            sorted.Sort();
            return sorted[(int)((sorted.Count - 1) * p)];
        }

        [Fact]
        public void WithLatencyLossAndJitterTheClientConvergesAndSmoothingHidesThePop()
        {
            Run run = Converge(1, 600, 120);
            float p95 = Percentile(run.CorrectedErrors, 0.95f);
            float max = Percentile(run.CorrectedErrors, 1f);
            float predictedP95 = Percentile(run.PredictionErrors, 0.95f);
            output.WriteLine($"corrections {run.Corrections}, resim ticks {run.Resims} (avg {(double)run.Resims / run.Corrections:F1}), late inputs {run.Late}");
            output.WriteLine($"error after correction: p95 {p95 * 1000f:F3} mm, max {max * 1000f:F3} mm; prediction error p95 {predictedP95 * 1000f:F3} mm, raw correction max {run.MaxRawError * 1000f:F2} mm");
            output.WriteLine($"rendered jerk max {run.RenderedJerk * 1000f:F2} mm/tick^2, raw jerk max {run.RawJerk * 1000f:F2} mm/tick^2");
            output.WriteLine($"bytes per snapshot: delta {(double)run.Delta / run.Snapshots:F0}, full {(double)run.Full / run.Snapshots:F0}");
            Assert.True(run.Late > 0, "the scenario must contain late inputs");
            Assert.True(run.MaxRawError > 0.001f, $"the scenario must contain mispredictions, max {run.MaxRawError}");
            Assert.True(p95 < 0.01f, $"p95 error after correction {p95}");
            Assert.True(run.RenderedJerk < 0.02f, $"rendered jerk {run.RenderedJerk}");
            Assert.True(run.RenderedJerk < run.RawJerk, $"smoothing {run.RenderedJerk} vs raw {run.RawJerk}");
            float avg = (float)run.Resims / run.Corrections;
            Assert.InRange(avg, 10f, 20f);
            Assert.Equal(0f, run.FinalError);
            Assert.True(run.FinalOffsetZero);
            Assert.True(run.Delta * 2 < run.Full, $"delta {run.Delta} full {run.Full}");
        }

        [Fact]
        public void ResimulationIsBitIdenticalOnOneAndFourWorkers()
        {
            Run one = Converge(1, 240, 0);
            Run four = Converge(4, 240, 0);
            Assert.Equal(one.ServerDigests, four.ServerDigests);
            Assert.Equal(one.ClientDigests, four.ClientDigests);
            output.WriteLine($"resimulated {one.Resims} ticks in {one.Corrections} corrections");
            Assert.True(one.Resims > one.Corrections * 10);
            Assert.True(one.Corrections > 100);
        }

        [Fact]
        public void DeltaSnapshotsAreSmallerThanFullSnapshotsFor16Cars()
        {
            foreach (int loss in new[] { 0, 10 })
            {
                using var h = new NetHarness(16, 4, Link(6, 1, loss / 100f, 31u), Link(6, 1, loss / 100f, 32u), Net(8));
                for (int t = 0; t < 300; t++) h.Tick();
                double delta = (double)h.Server.DeltaBytes / h.Server.SnapshotsSent;
                double full = (double)h.Server.FullBytes / h.Server.SnapshotsSent;
                output.WriteLine($"16 cars, loss {loss}%: {delta:F0} B per snapshot per client with deltas, {full:F0} B full ({full / delta:F1}x)");
                Assert.True(delta * 2 < full);
                for (int c = 0; c < 4; c++) Assert.True(h.Clients[c].Synced);
            }
        }

        [Fact]
        public void ALagCompensatedShotHitsTheCarWhereTheShooterSawIt()
        {
            using var h = new NetHarness(2, 2, Link(6, 0, 0f, 41u), Link(6, 0, 0f, 42u), Net(8));
            for (int t = 0; t < 240; t++) h.Tick();
            ref VehicleNetClient shooter = ref h.Clients[0];
            long tick = shooter.RenderTick;
            float fraction = 0.375f;
            Assert.True(shooter.Poses.Has(tick) && shooter.Poses.Has(tick + 1));
            Assert.True(shooter.RemotePose(1, out Pose rendered));
            Assert.True(shooter.PoseAt(1, tick, fraction, out Pose seen));
            Assert.True(M.Length(rendered.pos - seen.pos) < 2f);
            Assert.True(h.Server.Lag.TryGetPose(tick, fraction, h.Server.Sim.BodyIds.Ptr[1], out Pose past));
            Assert.True(M.Length(seen.pos - past.pos) < 1e-4f);
            V3 center = seen.Apply(new V3(0f, 0f, 0f));
            h.Shot = new ShotCommand { Tick = tick, Fraction = fraction, From = center + new V3(-6f, 0f, 0f), To = center + new V3(6f, 0f, 0f), Filter = Filter.Default };
            h.Shooter = 0;
            h.HasShot = true;
            h.Server.Shots.Clear();
            for (int t = 0; t < 8 && h.Server.Shots.Length == 0; t++) h.Tick();
            Assert.Equal(1, h.Server.Shots.Length);
            ShotResult r = h.Server.Shots[0];
            Assert.Equal(1, r.Accepted);
            Assert.Equal(h.Server.Sim.BodyIds.Ptr[1], r.Hit.Body);
            Assert.True(MathF.Abs(r.Hit.Position.z - center.z) < 1e-3f);
            Assert.InRange(r.Hit.Position.x, center.x - 1.2f, center.x - 0.6f);
            Pose now = h.Server.Sim.CarPose(1);
            output.WriteLine($"shot at tick {tick}+{fraction:F3}, server at {r.ServerTick}; target moved {M.Length(now.pos - seen.pos):F2} m since");
            Assert.True(M.Length(now.pos - seen.pos) > 3f);
            var input = new RayInput(h.Shot.From, h.Shot.To, Filter.Default, h.Server.Sim.BodyIds.Ptr[0]);
            bool hitNow = h.Server.Sim.World.CastRay(input, out RayHit current) && current.Body == h.Server.Sim.BodyIds.Ptr[1];
            Assert.False(hitNow);
            var stale = new ShotCommand { Tick = h.Server.Tick - 100, From = h.Shot.From, To = h.Shot.To, Filter = Filter.Default };
            Assert.False(h.Server.Shoot(0, in stale));
            Assert.Equal(0, h.Server.Shots[h.Server.Shots.Length - 1].Accepted);
        }

        [Fact]
        public void LinksDropDelayAndReorderDeterministically()
        {
            var link = NetLink.Create(Link(3, 2, 0.25f, 99u));
            byte* buf = stackalloc byte[16];
            var arrivals = new List<(long, int)>();
            for (int t = 0; t < 400; t++)
            {
                buf[0] = (byte)t;
                link.Send(t, buf, 1);
                int n;
                while ((n = link.Receive(t, buf, 16)) >= 0) arrivals.Add((t, buf[0]));
            }

            Assert.InRange(link.Lost, 70, 130);
            Assert.Equal(link.Sent - link.Lost, link.Delivered + link.InFlight);
            foreach (var (time, sent) in arrivals)
            {
                long d = ((time & 255) - sent + 256) & 255;
                Assert.InRange(d, 3, 5);
            }

            link.Dispose();
            var again = NetLink.Create(Link(3, 2, 0.25f, 99u));
            int same = 0;
            for (int t = 0; t < 400; t++)
            {
                buf[0] = (byte)t;
                again.Send(t, buf, 1);
                while (again.Receive(t, buf, 16) >= 0)
                {
                    Assert.Equal(arrivals[same].Item2, buf[0]);
                    same++;
                }
            }

            Assert.Equal(arrivals.Count, same);
            again.Dispose();
        }

        [Fact]
        public void TickRingKeepsTheNewestEntryPerRow()
        {
            var ring = TickRing.Create(8, 100);
            Assert.Equal(128, ring.Stride);
            byte* src = stackalloc byte[100];
            for (int t = 0; t < 20; t++)
            {
                src[0] = (byte)t;
                Assert.True(ring.Put(t, src, 1 + t));
            }

            Assert.False(ring.Has(11));
            Assert.True(ring.Has(12) && ring.Has(19));
            byte* p = ring.Get(15, out int length);
            Assert.Equal(16, length);
            Assert.Equal(15, p[0]);
            Assert.Equal(19L, ring.Newest(25, 8));
            ring.Forget(19);
            Assert.False(ring.Has(19));
            Assert.Equal(18L, ring.Newest(25, 8));
            Assert.False(ring.Put(30, src, 200));
            byte* w = ring.Begin(-3);
            w[0] = 7;
            Assert.False(ring.Has(-3));
            Assert.True(ring.Commit(-3, 1));
            Assert.True(ring.Has(-3));
            ring.Dispose();
        }

        [Fact]
        public void ClientsRejectMalformedAndStaleSnapshots()
        {
            using var h = new NetHarness(2, 1, Link(0, 0, 0f, 51u), Link(0, 0, 0f, 52u), Net(4));
            for (int t = 0; t < 30; t++) h.Tick();
            byte* packet = stackalloc byte[h.Server.MaxSnapshotPacket];
            int n = h.Server.WriteSnapshot(0, packet, h.Server.MaxSnapshotPacket);
            Assert.True(n > 0);
            ref VehicleNetClient c = ref h.Clients[0];
            long rejected = c.Rejected;
            Assert.False(c.Receive(packet, n));
            Assert.Equal(rejected + 1, c.Rejected);
            h.ReceiveAtServer();
            h.StepServer();
            n = h.Server.WriteSnapshot(0, packet, h.Server.MaxSnapshotPacket);
            packet[n - 1] ^= 0x40;
            Assert.False(c.Receive(packet, n));
            Assert.False(c.Receive(packet, 8));
            packet[n - 1] ^= 0x40;
            Assert.True(c.Receive(packet, n));
            Assert.False(h.Server.Receive(0, packet, 16));
            Assert.False(h.Server.Receive(5, packet, n));
        }

        [Fact]
        public void WarmServerAndClientTicksAllocateNothing()
        {
            using var h = new NetHarness(4, 2, Link(6, 2, 0.1f, 61u), Link(6, 2, 0.1f, 62u), Net(8), steps: true);
            for (int t = 0; t < 120; t++) h.Tick();
            Pose sink = default;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 240; t++)
            {
                h.Tick();
                h.Clients[0].RemotePose(1, out Pose p);
                sink.pos += p.pos;
                h.Server.Shoot(0, new ShotCommand { Tick = h.Server.Tick - 3, Fraction = 0.5f, From = new V3(-5f, 0.75f, 0f), To = new V3(50f, 0.75f, 0f), Filter = Filter.Default });
                h.Server.Shots.Clear();
            }

            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0L, allocated);
            Assert.True(float.IsFinite(sink.pos.x));
        }
    }
}
