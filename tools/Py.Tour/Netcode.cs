using System;
using System.Runtime.InteropServices;
using Py.Vehicles;

namespace Py.Tour;

public static unsafe class Netcode
{
    public static void Run(Stop stop, bool quick)
    {
        PredictedCar(stop, quick ? 300 : 900);
        StateSync(stop, quick ? 120 : 300);
        LagCompensation(stop);
    }

    static void PredictedCar(Stop stop, int ticks)
    {
        var settings = VehicleNetSettings.Default(64 * 1024);
        ReadOnlySpan<int> carOfClient = stackalloc int[] { 0 };
        var server = VehicleNetServer.Create(Vehicles.Fleet(2), settings, carOfClient);
        var client = VehicleNetClient.Create(Vehicles.Fleet(2), settings, 0);
        var link = NetLinkSettings.Lossless(6, 72 * 1024, 64);
        link.Jitter = 2;
        link.Loss = 0.05f;
        var up = NetLink.Create(link);
        link.Seed ^= 0x5bd1e995u;
        var down = NetLink.Create(link);
        int capacity = Math.Max(server.MaxSnapshotPacket, client.MaxInputPacket);
        byte* packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        try
        {
            float worst = 0f;
            for (long time = 0; time < ticks; time++)
            {
                int n;
                while ((n = up.Receive(time, packet, capacity)) >= 0) server.Receive(0, packet, n);
                server.Sim.Inputs[1] = new VehicleInput { Throttle = 0.6f };
                server.Step();
                if (server.SendTick(server.Tick) && (n = server.WriteSnapshot(0, packet, capacity)) > 0) down.Send(time, packet, n);
                while ((n = down.Receive(time, packet, capacity)) >= 0) client.Receive(packet, n);
                float steer = time % 240 < 120 ? 0.3f : -0.3f;
                client.Step(new VehicleInput { Throttle = 1f, Steering = steer }, server.Tick);
                if ((n = client.WriteInput(packet, capacity)) > 0) up.Send(time, packet, n);
                if (time > 120) worst = MathF.Max(worst, client.LastError);
            }

            double seconds = ticks / 60.0;
            stop.Line($"predicted car over a 100 ms link with jitter and 5% loss each way, {seconds:0} s: the client rewound and replayed on each of {client.Corrections} snapshots ({client.ResimTicks:N0} ticks resimulated), and its prediction was off by {worst * 1000f:0.0} mm at worst");
            stop.Line($"bandwidth: {down.BytesSent / seconds / 1024.0:0.0} KB/s server to client (whole-world deltas), {up.BytesSent / seconds / 1024.0:0.00} KB/s client to server; {down.Lost + up.Lost} packets lost");
            stop.Check(client.Synced && down.Lost + up.Lost > 0 && worst < 0.05f, "the client predicts its own car, survives lost packets and stays within 5 cm of the server");
            stop.Check(client.RemotePose(1, out _), "the client also sees the other car the server drives");
        }
        finally
        {
            NativeMemory.AlignedFree(packet);
            up.Dispose();
            down.Dispose();
            client.Dispose();
            server.Dispose();
        }
    }

    static World Drifting(int count, out int[] ids)
    {
        var world = World.Create(count + 8);
        world.Gravity = V3.Zero;
        int box = world.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
        ids = new int[count];
        for (int i = 0; i < count; i++)
        {
            ids[i] = world.AddDynamic(box, new Pose(Q.Identity, new V3((i % 8) * 3f, 1f, (i / 8) * 3f)), 1f, Filter.Default);
            world.MotionRef(ids[i]).Linear = new V3((i % 5) - 2f, 0f, (i % 3) - 1f);
        }

        world.UpdateBroadphase();
        return world;
    }

    static void StateSync(Stop stop, int ticks)
    {
        const int count = 64;
        var q = BodyQuant.Default(Scenes.Dt);
        var server = Drifting(count, out int[] ids);
        var client = Drifting(count, out _);
        using var sender = StateSender.Create(count, 32);
        using var receiver = StateReceiver.Create(count, 32);
        var authority = new QBody[count];
        int capacity = StatePacket.MaxPacketBytes(count, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)capacity);
        try
        {
            long bytes = 0;
            int mismatches = 0;
            BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
            BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
            sender.Put(server.Tick, authority);
            receiver.Put(server.Tick, authority);
            sender.Ack(server.Tick);
            bool ok = true;
            for (int t = 0; t < ticks && ok; t++)
            {
                server.Step();
                BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
                int n = sender.Write(authority, server.Tick, in q, StateView.All(0), packet, capacity);
                bytes += n;
                client.Step();
                BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
                ok = receiver.Receive(packet, n, in q, client.Tick, out long tick) >= 0;
                if (!ok) break;
                BodyStates.Apply(ref client, ids, receiver.Table(tick), tick, in q);
                sender.Ack(tick);
                if (server.Digest() != client.Digest()) mismatches++;
            }

            stop.Line($"quantised state sync of {count} moving bodies: {bytes / ticks} bytes per tick instead of a {server.SnapshotSize:N0} byte snapshot, and the client's world digest differed from the server's on {mismatches} of {ticks} ticks");
            stop.Check(ok && mismatches == 0, "the server simulates the same quantised state it sends, so the client matches it bit for bit");
        }
        finally
        {
            NativeMemory.Free(packet);
            server.Dispose();
            client.Dispose();
        }
    }

    static void LagCompensation(Stop stop)
    {
        var world = World.Create(16);
        var history = PoseHistory.Create(64, 16);
        try
        {
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.9f, 0.4f), Q.Identity);
            int target = world.AddKinematic(box, new Pose(Q.Identity, new V3(0f, 1f, 10f)), Filter.Default);
            world.MotionRef(target).Linear = new V3(6f, 0f, 0f);
            history.Track(target);
            for (int t = 0; t < 30; t++)
            {
                world.Step();
                history.Record(world);
            }

            long seen = world.Tick - 10;
            history.TryGetPose(seen, target, out Pose then);
            var shot = new RayInput(new V3(then.pos.x, 1f, 0f), new V3(then.pos.x, 1f, 20f), Filter.Default);
            bool past = history.CastRay(world, seen, 0f, shot, out RayHit hit) && hit.Body == target;
            bool present = world.CastRay(shot, out _);
            stop.Line($"lag compensation: a runner moving at 6 m/s, shot where a client saw it 10 ticks (167 ms) ago, {(past ? "is hit" : "is missed")} against the server's pose history; the same ray against the present world {(present ? "hits" : "misses by 1 m")}");
            stop.Check(past && !present, "the server rewinds the target to what the shooter saw and confirms the hit");
        }
        finally
        {
            history.Dispose();
            world.Dispose();
        }
    }
}
