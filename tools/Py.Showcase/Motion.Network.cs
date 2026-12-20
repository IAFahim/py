using Py.Vehicles;

namespace Py.Showcase;

internal static partial class Motion
{
    static unsafe Take Prediction(int delay)
    {
        var take = new Take($"{delay * Dt * 1000:0} ms", new V3(0, 0.5f, 7), new V3(-19, 19, 3), 30,
            "Correction · m", "Ticks replayed", "Age · ms");
        V3 road = new V3(0, -0.2f, 8);
        V3 size = new V3(7, 0.4f, 24);
        V3 spawn = new V3(-1, 0.75f, 0);
        V3 offset = V3.Right * 3.8f;
        take.Add("box", "ground", size, "Server lane", road - offset);
        take.Add("box", "ground", size, "Client lane", road + offset);
        Markings(take, -offset.x - 2.9f, 19);
        Markings(take, offset.x - 2.9f, 19);
        int authoritative = take.Add("car", "teal", VehiclePresets.CarSize, "Server");
        int predicted = take.Add("car", "amber", VehiclePresets.CarSize, "Client");
        var settings = VehicleNetSettings.Default(64 * 1024);
        var server = VehicleNetServer.Create(Car(spawn, road, size), settings, stackalloc int[] { 0 });
        var client = VehicleNetClient.Create(Car(spawn, road, size), settings, 0);
        int capacity = Math.Max(server.MaxSnapshotPacket, client.MaxInputPacket);
        var link = NetLinkSettings.Lossless(delay, capacity, settings.History);
        var up = NetLink.Create(link);
        var down = NetLink.Create(link);
        var packet = new Buf<byte>(capacity);
        try
        {
            const int impact = 104;
            float peak = 0;
            for (int t = 0; t < 210; t++)
            {
                int n;
                while ((n = up.Receive(t, packet.Ptr, capacity)) >= 0)
                    if (!server.Receive(0, packet.Ptr, n)) throw new InvalidOperationException("Server rejected the drive input.");
                if (t == impact) server.Sim.World.MotionRef(server.Sim.BodyIds[0]).Linear.x += 6f;
                server.Step();
                if (server.SendTick(server.Tick))
                {
                    n = server.WriteSnapshot(0, packet.Ptr, capacity);
                    if (n <= 0 || !down.Send(t, packet.Ptr, n)) throw new InvalidOperationException("Could not send snapshot.");
                }
                while ((n = down.Receive(t, packet.Ptr, capacity)) >= 0)
                    if (!client.Receive(packet.Ptr, n)) throw new InvalidOperationException("Client rejected a snapshot.");
                var input = new VehicleInput { Throttle = t is >= 30 and < 124 ? 0.65f : 0, Brake = t is >= 136 and < 164 ? 0.4f : 0 };
                client.Step(input, server.Tick);
                n = client.WriteInput(packet.Ptr, capacity);
                if (n > 0 && !up.Send(t, packet.Ptr, n)) throw new InvalidOperationException("Could not send drive input.");
                peak = M.Max(peak, client.LastError);
                if ((t & 1) != 0) continue;
                var pose = server.Sim.CarPose(0);
                take.Set(authoritative, pose.pos - offset, pose.rot);
                take.Set(predicted, client.Rendered.pos + offset, client.Rendered.rot);
                string note = !client.Synced ? "Waiting for first snapshot" : t < impact ? "Client predicts ahead" :
                    client.Applied <= impact ? "Side impact on server" : "Client has the impact";
                float age = client.Synced ? (server.Tick - client.Applied) * Dt * 1000 : 0f;
                take.Capture(note, client.LastError, client.LastResimTicks, age);
            }
            if (!client.Synced || client.ResimTicks <= 0 || client.Applied <= impact || peak < 0.05f)
                throw new InvalidOperationException("Prediction did not correct the side impact.");
            take.Result = $"Largest correction {peak:0.00} m. The client replayed {client.ResimTicks} physics ticks in total.";
            return take;
        }
        finally
        {
            packet.Dispose();
            down.Dispose();
            up.Dispose();
            client.Dispose();
            server.Dispose();
        }
    }
}
