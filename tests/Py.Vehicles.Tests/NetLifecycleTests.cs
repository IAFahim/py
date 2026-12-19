using System;
using System.Collections.Generic;
using Py.Vehicles.Testing;
using Xunit;
using Xunit.Abstractions;

namespace Py.Vehicles.Tests
{
    public unsafe class NetLifecycleTests
    {
        const int MaxState = 128 * 1024;
        readonly ITestOutputHelper output;

        public NetLifecycleTests(ITestOutputHelper output) => this.output = output;

        static NetLinkSettings Link(int latency, int jitter, float loss, uint seed) => new NetLinkSettings
        {
            Latency = latency,
            Jitter = jitter,
            Loss = loss,
            Seed = seed,
            MaxPacket = 140 * 1024,
            MaxInFlight = 128,
        };

        static VehicleNetSettings Production(float radius, int budget, bool remote = true)
        {
            var s = VehicleNetSettings.Production(MaxState, NetScene.Dt, radius, budget);
            s.Lead = 8;
            s.RemoteState = remote;
            return s;
        }

        static bool SameBody(in QBody a, in QBody b) => BodyStates.Same(in a, in b) && (a.Valid == 0 || a.Tick == b.Tick);

        static void CheckTables(NetHarness h, int c, ref int compared)
        {
            ref VehicleNetClient client = ref h.Clients[c];
            long t = client.Newest;
            if (t == long.MinValue) return;
            ReadOnlySpan<QBody> got = client.Entities.Table(t);
            ReadOnlySpan<QBody> want = h.Server.EntitySenders.Ptr[c].View(t);
            if (got.Length == 0 || want.Length == 0) return;
            ReadOnlySpan<NetEntity> ge = client.Entities.EntitiesAt(t);
            ReadOnlySpan<NetEntity> we = h.Server.EntitySenders.Ptr[c].EntitiesAt(t);
            ReadOnlySpan<int> gx = client.Entities.ExtrasAt(t);
            ReadOnlySpan<int> wx = h.Server.EntitySenders.Ptr[c].ExtrasAt(t);
            for (int v = 0; v < got.Length; v++)
            {
                Assert.True(SameBody(in got[v], in want[v]), $"client {c} car {v} tick {t}");
                Assert.Equal(we[v].Generation, ge[v].Generation);
                Assert.Equal(we[v].User, ge[v].User);
                Assert.Equal(we[v].Prefab, ge[v].Prefab);
            }

            Assert.True(gx.SequenceEqual(wx));
            compared++;
        }

        static float Distance(in VehicleNetServer s, int a, int b) => M.Length(s.Sim.CarPose(a).pos - s.Sim.CarPose(b).pos);

        [Fact]
        public void CarsSpawnMidGameAndDriveInAndOutOfRangeUnderLoss()
        {
            using var h = new NetHarness(12, 2, Link(4, 2, 0.2f, 71u), Link(4, 2, 0.2f, 72u), Production(45f, 0), steps: true);
            for (int v = 6; v < 12; v++) Assert.True(h.Server.DespawnCar(v));
            int compared = 0;
            int checkedRange = 0;
            for (int t = 0; t < 1500; t++)
            {
                if (t == 1260)
                {
                    for (int c = 0; c < 2; c++)
                    {
                        h.Up[c].Settings.Loss = 0f;
                        h.Down[c].Settings.Loss = 0f;
                        h.Up[c].Settings.Jitter = 0;
                        h.Down[c].Settings.Jitter = 0;
                    }
                }

                Pose me = h.Server.Sim.CarPose(0);
                if (t == 100) Assert.True(h.Server.SpawnCar(6, new Pose(Q.Identity, me.pos + new V3(0f, 0.2f, 12f)), default, 106u));
                if (t == 150) Assert.True(h.Server.SpawnCar(7, new Pose(Q.Identity, me.pos + new V3(-15f, 0.2f, -10f)), default, 107u));
                if (t == 200) Assert.True(h.Server.SpawnCar(8, new Pose(Q.Identity, new V3(900f, 0.95f, 900f)), default, 108u));
                if (t == 260) Assert.True(h.Server.SpawnCar(9, new Pose(Q.Identity, me.pos + new V3(120f, 0.2f, 3f)), new V3(-30f, 0f, 0f), 109u));
                if (t == 420) Assert.True(h.Server.DespawnCar(6));
                if (t == 520) Assert.True(h.Server.SpawnCar(6, new Pose(Q.Identity, me.pos + new V3(4f, 0.2f, -12f)), default, 206u));
                if (t == 700) Assert.True(h.Server.DespawnCar(7));
                if (t == 760) Assert.True(h.Server.SpawnCar(10, new Pose(Q.Identity, h.Server.Sim.CarPose(1).pos + new V3(0f, 0.2f, 15f)), default, 110u));
                h.TickAdaptive();
                for (int c = 0; c < 2; c++) CheckTables(h, c, ref compared);
                if (t > 1380)
                {
                    for (int c = 0; c < 2; c++)
                    {
                        ref VehicleNetClient client = ref h.Clients[c];
                        ReadOnlySpan<QBody> table = client.Entities.Table(client.Newest);
                        for (int v = 0; v < 12; v++)
                        {
                            bool alive = h.Server.Sim.IsActive(v);
                            bool known = table[v].Valid != 0;
                            Assert.Equal(known, client.Sim.IsActive(v));
                            if (!alive)
                            {
                                Assert.False(known, $"car {v} removed on the server but known to client {c}");
                                continue;
                            }

                            float d = Distance(in h.Server, c, v);
                            if (d < 40f) Assert.True(known, $"car {v} at {d:F1} m not known to client {c}");
                            if (d > 60f) Assert.False(known, $"car {v} at {d:F1} m still known to client {c}");
                            checkedRange++;
                        }
                    }
                }
            }

            for (int c = 0; c < 2; c++)
            {
                ref VehicleNetClient client = ref h.Clients[c];
                output.WriteLine($"client {c}: spawns {client.Spawns}, despawns {client.Despawns}, joins {client.Joins}, capture failures {client.CaptureFailures}, rejected {client.Rejected}, error {client.LastError * 1000f:F3} mm");
                Assert.True(client.Synced);
                Assert.True(client.Spawns >= 4, client.Spawns.ToString());
                Assert.True(client.Despawns >= 4, client.Despawns.ToString());
            }

            output.WriteLine($"server spawns {h.Server.Spawns}, despawns {h.Server.Despawns}, entity packets {h.Server.EntityPackets}, {(double)h.Server.EntityBytes / h.Server.EntityPackets:F1} B each, joins {h.Server.JoinPackets} ({(double)h.Server.JoinBytes / Math.Max(1, h.Server.JoinPackets):F1} B each); compared {compared} tables, range checks {checkedRange}");
            Assert.True(compared > 2 * 900, compared.ToString());
            Assert.True(checkedRange > 100);
        }

        static ulong Mix(ulong h, float f) => (h ^ (uint)BitConverter.SingleToInt32Bits(f)) * 0x100000001B3ul;

        static ulong Physical(in VehicleSim sim, int car)
        {
            int id = sim.BodyIds.Ptr[car];
            Pose p = sim.World.Bodies[id].Pose;
            Motion m = sim.World.MotionRef(id);
            ulong h = 0xCBF29CE484222325ul;
            h = Mix(Mix(Mix(h, p.pos.x), p.pos.y), p.pos.z);
            h = Mix(Mix(Mix(Mix(h, p.rot.x), p.rot.y), p.rot.z), p.rot.w);
            h = Mix(Mix(Mix(h, m.Linear.x), m.Linear.y), m.Linear.z);
            h = Mix(Mix(Mix(h, m.Angular.x), m.Angular.y), m.Angular.z);
            VehicleState st = sim.States.Ptr[car];
            h = Mix(Mix(Mix(h, st.SteeringPosition), st.EngineAngularVelocity), st.GearRatio) ^ (ulong)st.Gear ^ ((ulong)st.EngineRunning << 40);
            VehicleSpec spec = sim.Specs.Ptr[car];
            for (int w = spec.FirstWheel; w < spec.FirstWheel + spec.WheelCount; w++)
            {
                WheelState ws = sim.Wheels.Ptr[w];
                h = Mix(Mix(Mix(Mix(Mix(h, ws.AngularVelocity), ws.SlipLongitudinal), ws.SlipLateral), ws.SuspensionLength), ws.SteerAngle);
                h = Mix(Mix(Mix(h, ws.StaticAnchor.x), ws.StaticAnchor.y), ws.StaticAnchor.z) ^ ((ulong)ws.StaticAnchorSet << 50);
            }

            return h;
        }

        [Fact]
        public void JoinsFromEntityPacketsAndPredictsTheOwnCarBitForBit()
        {
            using var h = new NetHarness(4, 4, Link(6, 0, 0f, 81u), Link(6, 0, 0f, 82u), Production(0f, 0), steps: true);
            var server = new Dictionary<(int, long), ulong>();
            var client = new Dictionary<(int, long), ulong>();
            for (int t = 0; t < 420; t++)
            {
                h.ReceiveAtServer();
                h.StepServer();
                for (int c = 0; c < 4; c++) server[(c, h.ServerTick)] = Physical(in h.Server.Sim, c);
                h.SendSnapshots();
                for (int c = 0; c < 4; c++)
                {
                    h.StepClientAdaptive(c);
                    if (h.Clients[c].Synced && t > 90) client[(c, h.Clients[c].Tick)] = Physical(in h.Clients[c].Sim, c);
                }

                h.Time++;
            }

            int compared = 0;
            foreach (var kv in client)
            {
                if (!server.TryGetValue(kv.Key, out ulong s)) continue;
                Assert.Equal(s, kv.Value);
                compared++;
            }

            double join = (double)h.Server.JoinBytes / h.Server.JoinPackets;
            output.WriteLine($"compared {compared} own-car ticks; {h.Server.JoinPackets} join packets of {join:F0} B each (whole snapshot {h.Server.Sim.StateSize} B); steady {(double)(h.Server.EntityBytes - h.Server.JoinBytes) / (h.Server.EntityPackets - h.Server.JoinPackets):F1} B per packet");
            Assert.True(compared > 4 * 250, compared.ToString());
            Assert.True(join * 5 < h.Server.Sim.StateSize, join.ToString());
            for (int c = 0; c < 4; c++)
            {
                Assert.Equal(1, h.Clients[c].Joins);
                Assert.Equal(0, h.Clients[c].Rejected);
                Assert.Equal(0f, h.Clients[c].LastError);
            }
        }

        [Fact]
        public void AdaptiveLeadFollowsLatencyChangesAndKeepsTheServerInputBufferInRange()
        {
            using var h = new NetHarness(4, 2, Link(3, 2, 0f, 91u), Link(3, 2, 0f, 92u), Production(0f, 0), steps: true);
            int[] latency = { 3, 10, 5 };
            const int Phase = 1200;
            long lateStart = 0;
            long consumed = 0;
            for (int p = 0; p < latency.Length; p++)
            {
                for (int c = 0; c < 2; c++)
                {
                    h.Up[c].Settings.Latency = latency[p];
                    h.Down[c].Settings.Latency = latency[p];
                }

                long steadyLate = 0;
                int low = int.MaxValue, high = int.MinValue;
                long sum = 0, samples = 0;
                long leadSum = 0;
                for (int t = 0; t < Phase; t++)
                {
                    if (p == 0 && t == 60) lateStart = h.Server.LateInputs;
                    if (t == Phase / 2) steadyLate = h.Server.LateInputs;
                    h.TickAdaptive();
                    if (p > 0 || t >= 60) consumed += 2;
                    if (t < Phase / 2) continue;
                    for (int c = 0; c < 2; c++)
                    {
                        int d = h.Server.InputDepth.Ptr[c];
                        low = Math.Min(low, d);
                        high = Math.Max(high, d);
                        sum += d;
                        samples++;
                        leadSum += h.Clients[c].Tick - h.Server.Tick;
                    }
                }

                double mean = (double)sum / samples;
                output.WriteLine($"latency {latency[p]} +0..2 each way: server input buffer {low}..{high} ticks (mean {mean:F2}), client lead {(double)leadSum / samples:F1} ticks, srtt {h.Clients[0].Clock.Srtt / 256f:F2}, trim {h.Clients[0].Clock.Trim / 256f:F2}, late in steady half {h.Server.LateInputs - steadyLate}");
                Assert.Equal(steadyLate, h.Server.LateInputs);
                Assert.InRange(low, 0, 3);
                Assert.InRange(high, 2, 9);
                Assert.InRange(mean, 1.0, 5.5);
            }

            double late = (double)(h.Server.LateInputs - lateStart) / consumed;
            output.WriteLine($"late inputs after the join, latency steps included: {h.Server.LateInputs - lateStart} of {consumed} ({late * 100:F2} %); extra ticks {h.Clients[0].Clock.Extra}, skipped {h.Clients[0].Clock.Skipped}, snaps {h.Clients[0].Clock.Snaps}");
            Assert.True(late < 0.01, late.ToString());
        }

        static ulong Bits(in VehicleInput i) => (ulong)BitConverter.SingleToInt32Bits(i.Steering) ^ ((ulong)BitConverter.SingleToInt32Bits(i.Throttle) << 21) ^ ((ulong)BitConverter.SingleToInt32Bits(i.Brake) << 42) ^ (ulong)BitConverter.SingleToInt32Bits(i.Handbrake) * 31ul ^ (i.ShiftUp ? 1ul << 62 : 0ul) ^ (i.ShiftDown ? 1ul << 61 : 0ul) ^ (i.ToggleEngine ? 1ul << 60 : 0ul);

        [Fact]
        public void RedundantCompressedInputsGiveTheServerTheRightInputUnderTwentyPercentLoss()
        {
            using var h = new NetHarness(4, 2, Link(4, 1, 0.2f, 101u), Link(4, 1, 0.2f, 102u), Production(0f, 0), steps: true);
            var used = new Dictionary<(int, long), ulong>();
            var sent = new Dictionary<(int, long), ulong>();
            long packets = 0, bytes = 0;
            for (int t = 0; t < 2400; t++)
            {
                h.ReceiveAtServer();
                long tick = h.Server.Tick;
                h.StepServer();
                for (int c = 0; c < 2; c++) used[(c, tick)] = Bits(in h.Server.LastUsed.Ptr[c]);
                h.SendSnapshots();
                for (int c = 0; c < 2; c++)
                {
                    ref VehicleNetClient client = ref h.Clients[c];
                    long before = client.Tick;
                    h.ReceiveAtClient(c);
                    client.Step(NetScene.Drive(c, client.Tick, true));
                    for (long k = before; k < client.Tick; k++)
                    {
                        int row = (int)(k % client.InputRing.Length);
                        if (client.InputTicks.Ptr[row] == k) sent[(c, k)] = Bits(in client.InputRing.Ptr[row]);
                    }

                    int n = h.SendInput(c);
                    if (n > 0 && client.Synced)
                    {
                        packets++;
                        bytes += n;
                    }
                }

                h.Time++;
            }

            int right = 0, total = 0;
            foreach (var kv in sent)
            {
                if (kv.Key.Item2 < 120 || !used.TryGetValue(kv.Key, out ulong u)) continue;
                total++;
                if (u == kv.Value) right++;
            }

            double ratio = (double)right / total;
            int legacy = sizeof(InputPacketHeader) + 8 * sizeof(VehicleInput);
            output.WriteLine($"server used the client's input for {right} of {total} ticks ({ratio * 100:F2} %); compact input packet {(double)bytes / packets:F1} B with 8 inputs vs {legacy} B raw; late {h.Server.LateInputs}; trim {h.Clients[0].Clock.Trim / 256f:F2}");
            Assert.True(total > 2 * 2000, total.ToString());
            Assert.True(ratio > 0.99, ratio.ToString());
            Assert.True((double)bytes / packets * 4 < legacy);
        }

        static (double Mean, double P95, double Bytes) RemoteError(bool remote)
        {
            using var h = new NetHarness(6, 1, Link(6, 1, 0.05f, 111u), Link(6, 1, 0.05f, 112u), Production(0f, 0, remote), steps: true);
            var server = new Dictionary<(int, long), V3>();
            var predicted = new Dictionary<(int, long), V3>();
            for (int t = 0; t < 900; t++)
            {
                h.ReceiveAtServer();
                h.StepServer();
                for (int v = 0; v < 6; v++) server[(v, h.Server.Tick)] = h.Server.Sim.CarPose(v).pos;
                h.SendSnapshots();
                h.StepClientAdaptive(0);
                h.Time++;
                ref VehicleNetClient c = ref h.Clients[0];
                if (t > 120 && c.Synced)
                {
                    for (int v = 1; v < 6; v++) predicted[(v, c.Tick)] = c.Sim.CarPose(v).pos;
                }
            }

            var errors = new List<double>();
            foreach (var kv in predicted)
            {
                if (server.TryGetValue(kv.Key, out V3 p)) errors.Add(M.Length(p - kv.Value));
            }

            errors.Sort();
            double mean = 0;
            foreach (double e in errors) mean += e;
            return (mean / errors.Count, errors[(int)(errors.Count * 0.95)], (double)h.Server.EntityBytes / h.Server.EntityPackets);
        }

        [Fact]
        public void RemoteWheelEngineAndInputStateCutsRemoteCarPredictionError()
        {
            var chassis = RemoteError(false);
            var full = RemoteError(true);
            output.WriteLine($"remote car prediction error, chassis only: mean {chassis.Mean * 1000:F1} mm, p95 {chassis.P95 * 1000:F1} mm, {chassis.Bytes:F0} B per packet");
            output.WriteLine($"with wheel, engine and input state: mean {full.Mean * 1000:F1} mm, p95 {full.P95 * 1000:F1} mm, {full.Bytes:F0} B per packet");
            Assert.True(full.Mean * 2 < chassis.Mean, $"{full.Mean} vs {chassis.Mean}");
            Assert.True(full.P95 < chassis.P95);
        }

        static List<ulong> Lossy(int workers)
        {
            var digests = new List<ulong>();
            using var h = new NetHarness(8, 2, Link(5, 2, 0.15f, 121u), Link(5, 2, 0.15f, 122u), Production(35f, 600), workers, steps: true);
            for (int v = 5; v < 8; v++) h.Server.DespawnCar(v);
            for (int t = 0; t < 360; t++)
            {
                if (t == 80) h.Server.SpawnCar(5, new Pose(Q.Identity, h.Server.Sim.CarPose(0).pos + new V3(0f, 0.2f, 12f)), default, 5u);
                if (t == 140) h.Server.SpawnCar(6, new Pose(Q.Identity, h.Server.Sim.CarPose(1).pos + new V3(80f, 0.2f, 0f)), new V3(-25f, 0f, 0f), 6u);
                if (t == 220) h.Server.DespawnCar(5);
                h.TickAdaptive();
                digests.Add(h.Server.Sim.Digest());
                for (int c = 0; c < 2; c++)
                {
                    digests.Add(h.Clients[c].Sim.Digest());
                    digests.Add((ulong)h.Clients[c].Tick);
                }
            }

            return digests;
        }

        [Fact]
        public void TheLifecycleLoopIsBitIdenticalOnOneAndFourWorkers()
        {
            List<ulong> one = Lossy(1);
            List<ulong> four = Lossy(4);
            Assert.Equal(one, four);
        }

        [Fact]
        public void SpawnedAndRemovedCarsRewindWithTheSimulation()
        {
            VehicleSim sim = NetScene.Build(4);
            int size = sim.StateSize + 256;
            byte* before = (byte*)System.Runtime.InteropServices.NativeMemory.AlignedAlloc((nuint)size, 64);
            byte* after = (byte*)System.Runtime.InteropServices.NativeMemory.AlignedAlloc((nuint)size, 64);
            try
            {
                for (int t = 0; t < 30; t++)
                {
                    for (int v = 0; v < 4; v++) sim.Inputs.Ptr[v] = NetScene.Drive(v, t, true);
                    sim.Step();
                }

                int n = sim.Capture(before, size);
                Assert.True(n > 0);
                Assert.Equal(4, sim.ActiveCount);
                Assert.True(sim.Despawn(2));
                Assert.False(sim.Despawn(2));
                Assert.False(sim.IsActive(2));
                for (int t = 0; t < 30; t++) sim.Step();
                Assert.Equal(3, sim.ActiveCount);
                Assert.True(sim.World.IsFree(sim.BodyIds.Ptr[2]));
                var spawn = new Pose(Q.Identity, new V3(5f, 1f, 40f));
                Assert.True(sim.Spawn(2, in spawn, new V3(0f, 0f, 10f), default));
                Assert.False(sim.Spawn(2, in spawn, default, default));
                Assert.True(sim.IsActive(2));
                Assert.Equal(VehicleBody.Load(spawn, sim.World.MotionRef(sim.BodyIds.Ptr[2])).Position.z, sim.Chassis.Ptr[2].Position.z);
                for (int t = 0; t < 30; t++) sim.Step();
                Assert.True(sim.CarPose(2).pos.z > 43f);
                int m = sim.Capture(after, size);
                ulong digest = sim.Digest();
                Assert.True(sim.Restore(before, n));
                Assert.Equal(4, sim.ActiveCount);
                Assert.True(sim.Despawn(2));
                for (int t = 0; t < 30; t++) sim.Step();
                Assert.True(sim.Spawn(2, in spawn, new V3(0f, 0f, 10f), default));
                for (int t = 0; t < 30; t++) sim.Step();
                Assert.Equal(digest, sim.Digest());
                Assert.True(sim.Restore(after, m));
                Assert.Equal(digest, sim.Digest());
            }
            finally
            {
                System.Runtime.InteropServices.NativeMemory.AlignedFree(before);
                System.Runtime.InteropServices.NativeMemory.AlignedFree(after);
                sim.Dispose();
            }
        }

        [Fact]
        public void CompactInputPacketsRoundTripAndRejectGarbage()
        {
            byte* packet = stackalloc byte[VehicleInputs.MaxPacketBytes(8)];
            VehicleInput* back = stackalloc VehicleInput[VehicleInputs.MaxCount];
            Span<VehicleInput> inputs = stackalloc VehicleInput[8];
            uint s = 7u;
            for (int round = 0; round < 200; round++)
            {
                int count = round % 9;
                for (int i = 0; i < count; i++)
                {
                    s = NetLink.Next(ref s);
                    var input = new VehicleInput { Steering = (s % 2001) / 1000f - 1f, Throttle = ((s >> 11) % 1001) / 1000f, Brake = (i & 1) * 0.5f, Handbrake = 0f, ShiftUp = (s & 64) != 0, ToggleEngine = (s & 128) != 0 };
                    inputs[i] = i > 0 && (s & 3) == 0 ? inputs[i - 1] : VehicleInputs.Quantise(in input);
                    Assert.Equal(Bits(in inputs[i]), Bits(VehicleInputs.Quantise(in inputs[i])));
                }

                var shot = new ShotCommand { Tick = 990 + round, Fraction = 0.25f, From = new V3(1f, 2f, 3f), To = new V3(-4f, 5f, 6f), Filter = new Filter(3u, 5u, -2) };
                bool hasShot = (round & 1) != 0;
                long ack = round % 3 == 0 ? long.MinValue : 5000 + round;
                int n = VehicleInputs.Write(packet, VehicleInputs.MaxPacketBytes(8), round * 977, ack, 1000 + round, inputs.Slice(0, count), in shot, hasShot);
                Assert.True(n > 0);
                int read = VehicleInputs.Read(packet, n, 1000, out VehicleInputHeader header, new Span<VehicleInput>(back, VehicleInputs.MaxCount), out ShotCommand got);
                Assert.Equal(count, read);
                Assert.Equal((round * 977) & 0xFFFF, header.Stamp);
                Assert.Equal(ack, header.Ack);
                Assert.Equal(1000 + round, header.Last);
                Assert.Equal(hasShot ? 1 : 0, header.HasShot);
                for (int i = 0; i < count; i++) Assert.Equal(Bits(in inputs[i]), Bits(in back[i]));
                if (hasShot)
                {
                    Assert.Equal(shot.Tick, got.Tick);
                    Assert.Equal(shot.To.y, got.To.y);
                    Assert.Equal(shot.Filter.GroupIndex, got.Filter.GroupIndex);
                }

                for (int cut = 0; cut < n; cut++) Assert.True(VehicleInputs.Read(packet, cut, 1000, out _, new Span<VehicleInput>(back, VehicleInputs.MaxCount), out _) < 0 || cut == n);
            }

            packet[0] = 0;
            Assert.True(VehicleInputs.Read(packet, 8, 0, out _, new Span<VehicleInput>(back, VehicleInputs.MaxCount), out _) < 0);
            Assert.Equal(-1, VehicleInputs.Write(packet, 2, 0, 0, 0, inputs.Slice(0, 4), default, false));
        }

        static (double State, double Join, double Input) Bytes(int cars, in VehicleNetSettings settings, bool adaptive)
        {
            using var h = new NetHarness(cars, 4, Link(6, 1, 0f, 141u), Link(6, 1, 0f, 142u), settings, steps: true);
            long inputs = 0, inputPackets = 0;
            byte* input = stackalloc byte[h.Clients[0].MaxInputPacket];
            for (int t = 0; t < 60; t++)
            {
                if (adaptive) h.TickAdaptive();
                else h.Tick();
            }

            long bytes0 = h.Server.DeltaBytes, sent0 = h.Server.SnapshotsSent;
            for (int t = 0; t < 240; t++)
            {
                if (adaptive) h.TickAdaptive();
                else h.Tick();
                inputs += h.Clients[1].WriteInput(input, h.Clients[1].MaxInputPacket);
                inputPackets++;
            }

            double join;
            byte* packet = (byte*)System.Runtime.InteropServices.NativeMemory.AlignedAlloc((nuint)h.Server.MaxSnapshotPacket, 64);
            try
            {
                if (settings.Lifecycle)
                {
                    h.Server.EntitySenders.Ptr[0].Acked = long.MinValue;
                    join = h.Server.WriteSnapshot(0, packet, h.Server.MaxSnapshotPacket);
                }
                else
                {
                    h.Server.Acked.Ptr[0] = long.MinValue;
                    join = h.Server.WriteSnapshot(0, packet, h.Server.MaxSnapshotPacket);
                }
            }
            finally
            {
                System.Runtime.InteropServices.NativeMemory.AlignedFree(packet);
            }

            return ((double)(h.Server.DeltaBytes - bytes0) / (h.Server.SnapshotsSent - sent0), join, (double)inputs / inputPackets);
        }

        [Fact]
        public void ProductionBandwidthStaysNearTheRelevantStreamAndJoinsAreSmall()
        {
            foreach (int cars in new[] { 16, 64 })
            {
                foreach (float radius in new[] { 0f, 60f })
                {
                    var relevant = VehicleNetSettings.Relevant(MaxState, NetScene.Dt, radius, 0);
                    relevant.Lead = 8;
                    var before = Bytes(cars, in relevant, false);
                    var lean = Bytes(cars, Production(radius, 0, false), true);
                    var full = Bytes(cars, Production(radius, 0, true), true);
                    output.WriteLine($"{cars} cars, radius {(radius > 0f ? radius + " m" : "all")}: state {before.State:F0} B before, {lean.State:F0} B with lifecycle and clock, {full.State:F0} B with remote wheel/engine/input state; join {before.Join:F0} B whole world vs {lean.Join:F0} / {full.Join:F0} B; input packet {before.Input:F0} B raw vs {full.Input:F0} B compact");
                    Assert.True(lean.State < before.State * 1.15 + 8, $"{lean.State} vs {before.State}");
                    Assert.True(lean.Join * 4 < before.Join, $"{lean.Join} vs {before.Join}");
                    Assert.True(full.Input * 4 < before.Input);
                }
            }
        }

        [Fact]
        public void WarmProductionTicksAllocateNothing()
        {
            using var h = new NetHarness(8, 2, Link(6, 2, 0.1f, 131u), Link(6, 2, 0.1f, 132u), Production(50f, 600), steps: true);
            for (int t = 0; t < 120; t++) h.TickAdaptive();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 240; t++)
            {
                if (t == 40) h.Server.DespawnCar(6);
                if (t == 90) h.Server.SpawnCar(6, new Pose(Q.Identity, h.Server.Sim.CarPose(0).pos + new V3(0f, 0.2f, 10f)), default, 9u);
                h.TickAdaptive();
            }

            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0L, allocated);
            Assert.True(h.Clients[0].Spawns > 0 && h.Clients[0].Despawns > 0);
        }
    }
}
