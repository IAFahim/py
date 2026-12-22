using System.Runtime.InteropServices;
using Py;
using Py.Vehicles;

namespace Py.Examples;

public static unsafe class Cars
{
    public const float Dt = 1f / 60f;
    public const uint GroundLayer = 1u;
    public const uint CarLayer = 2u;

    public static VehicleSim Build(int cars)
    {
        var world = World.Create(cars + 16);
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(2000f, 0.5f, 2000f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, new Filter(GroundLayer, ~0u));
        int chassis = world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
        var sim = VehicleSim.Create(world, cars, Dt);
        Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
        VehiclePresets.WriteCarTable(table, 0);
        int tableStart = sim.AddTable(table);
        Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
        for (int car = 0; car < cars; car++)
        {
            VehiclePresets.WriteCarWheels(wheels, 0, true, false);
            for (int w = 0; w < wheels.Length; w++) wheels[w].Filter = new Filter(GroundLayer, GroundLayer);
            var pose = new Pose(Q.Identity, new V3(car * 10f, 0.75f, 0f));
            int body = sim.World.AddDynamic(chassis, pose, VehiclePresets.CarMass, new Filter(CarLayer, ~0u));
            sim.World.MotionRef(body).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
            sim.AddCar(body, VehiclePresets.Car(0, tableStart), wheels);
        }

        sim.World.UpdateBroadphase();
        return sim;
    }

    public static float Drive(int ticks)
    {
        var sim = Build(1);
        try
        {
            V3 start = sim.CarPose(0).pos;
            for (int t = 0; t < ticks; t++)
            {
                sim.Inputs[0] = new VehicleInput { Throttle = 1f, Steering = 0.1f };
                sim.Step();
            }

            return M.Length(sim.CarPose(0).pos - start);
        }
        finally
        {
            sim.Dispose();
        }
    }
}

public struct RaceResult
{
    public bool Synced;
    public float LastError;
    public long Corrections;
    public float Travelled;
    public bool RemoteVisible;
}

public static unsafe class PredictedRace
{
    public static RaceResult Run(int ticks)
    {
        var settings = VehicleNetSettings.Default(64 * 1024);
        ReadOnlySpan<int> carOfClient = stackalloc int[] { 0 };
        var server = VehicleNetServer.Create(Cars.Build(2), settings, carOfClient);
        var client = VehicleNetClient.Create(Cars.Build(2), settings, 0);
        var link = NetLinkSettings.Lossless(6, 72 * 1024, 64);
        var up = NetLink.Create(link);
        var down = NetLink.Create(link);
        int capacity = Math.Max(server.MaxSnapshotPacket, client.MaxInputPacket);
        byte* packet = (byte*)NativeMemory.AlignedAlloc((nuint)capacity, 64);
        try
        {
            for (long time = 0; time < ticks; time++)
            {
                int n;
                while ((n = up.Receive(time, packet, capacity)) >= 0) server.Receive(0, packet, n);
                server.Sim.Inputs[1] = new VehicleInput { Throttle = 0.6f };
                server.Step();
                if (server.SendTick(server.Tick) && (n = server.WriteSnapshot(0, packet, capacity)) > 0) down.Send(time, packet, n);
                while ((n = down.Receive(time, packet, capacity)) >= 0) client.Receive(packet, n);
                client.Step(new VehicleInput { Throttle = 1f }, server.Tick);
                if ((n = client.WriteInput(packet, capacity)) > 0) up.Send(time, packet, n);
            }

            return new RaceResult
            {
                Synced = client.Synced,
                LastError = client.LastError,
                Corrections = client.Corrections,
                Travelled = client.Rendered.pos.z,
                RemoteVisible = client.RemotePose(1, out _),
            };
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
}

public static unsafe class StateSync
{
    public static World Boxes(int count, out int[] ids)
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

    public static (bool Match, long AverageBytes, int SnapshotBytes) Run(int count, int ticks)
    {
        var q = BodyQuant.Default(1f / 60f);
        var server = Boxes(count, out int[] ids);
        var client = Boxes(count, out _);
        using var sender = StateSender.Create(count, 32);
        using var receiver = StateReceiver.Create(count, 32);
        var authority = new QBody[count];
        int capacity = StatePacket.MaxPacketBytes(count, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)capacity);
        long bytes = 0;
        bool match = true;
        try
        {
            BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
            BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
            sender.Put(server.Tick, authority);
            receiver.Put(server.Tick, authority);
            sender.Ack(server.Tick);
            for (int t = 0; t < ticks; t++)
            {
                server.Step();
                BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
                int n = sender.Write(authority, server.Tick, in q, StateView.All(0), packet, capacity);
                bytes += n;
                client.Step();
                BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
                if (receiver.Receive(packet, n, in q, client.Tick, out long tick) < 0) return (false, 0, 0);
                BodyStates.Apply(ref client, ids, receiver.Table(tick), tick, in q);
                sender.Ack(tick);
                match &= server.Digest() == client.Digest();
            }

            return (match, bytes / ticks, server.SnapshotSize);
        }
        finally
        {
            NativeMemory.Free(packet);
            server.Dispose();
            client.Dispose();
        }
    }
}

public static unsafe class Deltas
{
    public static (bool Match, int DeltaBytes, int SnapshotBytes) SendOneDelta()
    {
        var server = DeterministicLoop.Build();
        var client = DeterministicLoop.Build();
        for (int t = 0; t < 120; t++) server.Step();
        int room = 2 * server.SnapshotSize;
        int deltaRoom = SnapshotDelta.MaxEncodedSize(room);
        byte* baseline = (byte*)NativeMemory.Alloc((nuint)room);
        byte* scratch = (byte*)NativeMemory.Alloc((nuint)room);
        byte* delta = (byte*)NativeMemory.Alloc((nuint)deltaRoom);
        try
        {
            int baselineLength = server.SnapshotSize;
            server.Capture(baseline);
            client.Restore(baseline);
            for (int t = 0; t < 10; t++) server.Step();
            int n = server.CaptureDelta(baseline, baselineLength, scratch, room, delta, deltaRoom);
            bool ok = n > 0 && client.RestoreDelta(baseline, baselineLength, delta, n, scratch, room) > 0;
            return (ok && client.Digest() == server.Digest(), n, server.SnapshotSize);
        }
        finally
        {
            NativeMemory.Free(delta);
            NativeMemory.Free(scratch);
            NativeMemory.Free(baseline);
            server.Dispose();
            client.Dispose();
        }
    }
}

public static class LagCompensation
{
    public static (bool PastHit, bool PresentHit) Run()
    {
        var world = World.Create();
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
            return (past, present);
        }
        finally
        {
            history.Dispose();
            world.Dispose();
        }
    }
}

public static unsafe class Smoothing
{
    public static Pose Render(in Pose previous, in Pose current, float alpha) => PoseInterp.Lerp(previous, current, alpha);

    public static (float JumpAtCorrection, bool SettledToZero) Correct()
    {
        var rendered = new Pose(Q.Identity, new V3(10f, 0f, 0f));
        var corrected = new Pose(Q.Identity, new V3(10.5f, 0f, 0f));
        PoseOffset offset = PoseInterp.Correct(rendered, corrected);
        float jump = M.Length(PoseInterp.Apply(corrected, offset).pos - rendered.pos);
        for (int t = 0; t < 600; t++) PoseInterp.Decay(&offset, 1, 0.1f);
        return (jump, offset.IsZero);
    }
}
