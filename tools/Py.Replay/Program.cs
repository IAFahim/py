using System.Net;
using System.Net.Sockets;
using System.Text.Json;
using Py;
using Py.Vehicles;
using Py.Vehicles.Testing;

static unsafe class Program
{
    const int Players = 4;
    const int Duration = 720;
    const int Capacity = 1200;
    const int Rate = 60;
    struct Traffic
    {
        public int Datagrams;
        public long Bytes;
        public int Ignored;
        public int Outdated;
    }

    static Socket LocalSocket()
    {
        var socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
        try
        {
            socket.Bind(new IPEndPoint(IPAddress.Loopback, 0));
            socket.ReceiveTimeout = 2000;
            return socket;
        }
        catch
        {
            socket.Dispose();
            throw;
        }
    }

    static void Require(bool valid, string message)
    {
        if (!valid) throw new InvalidOperationException(message);
    }

    static void Transfer(ref Traffic traffic, Socket sender, Socket recipient, byte* packet, byte* copy, int length)
    {
        var payload = new ReadOnlySpan<byte>(packet, length);
        Require(sender.Send(payload) == length, "Truncated send");
        var received = new Span<byte>(copy, Capacity);
        int n = recipient.Receive(received);
        Require(n == length && payload.SequenceEqual(received[..n]), "Datagram mismatch");
        traffic.Bytes += length;
        traffic.Datagrams++;
    }

    static void Lifecycle(NetHarness harness, int t)
    {
        ref var server = ref harness.Server;
        if (t == 210) Require(server.DespawnCar(2), "Driver three did not leave");
        if (t == 246)
        {
            var old = server.Sim.CarPose(0).pos;
            Require(server.SpawnCar(2, new Pose(Q.Identity, new V3(old.x - 13, 0.75f, old.z + 12)), default, 203), "Rejoin failed");
        }
        if (t == 435)
        {
            var old = server.Sim.CarPose(1).pos;
            Require(server.DespawnCar(1), "Driver two did not leave");
            Require(server.SpawnCar(1, new Pose(Q.Identity, new V3(old.x + 38, 0.75f, old.z - 12)), default, 202), "Replacement failed");
        }
    }

    static void Tick(NetHarness harness, Socket[] clients, Socket[] servers, ref Traffic traffic)
    {
        byte* packet = stackalloc byte[Capacity];
        byte* copy = stackalloc byte[Capacity];
        for (int c = 0; c < Players; c++)
        {
            int n;
            while ((n = harness.Up[c].Receive(harness.Time, packet, Capacity)) >= 0)
            {
                Transfer(ref traffic, clients[c], servers[c], packet, copy, n);
                if (!harness.Server.Receive(c, copy, n)) traffic.Ignored++;
            }
        }
        harness.StepServer();
        harness.SendSnapshots();
        for (int c = 0; c < Players; c++)
        {
            int n;
            ref var client = ref harness.Clients[c];
            while ((n = harness.Down[c].Receive(harness.Time, packet, Capacity)) >= 0)
            {
                Transfer(ref traffic, servers[c], clients[c], packet, copy, n);
                if (!client.Receive(copy, n)) traffic.Outdated++;
            }
            client.Step(NetScene.Drive(c, client.Tick, harness.Steps));
            Require(harness.SendInput(c) > 0, "Input encoding failed");
        }
        harness.Time++;
    }

    static float[] Point(in Pose pose)
    {
        V3 heading = pose.rot * V3.Forward;
        return [pose.pos.x, pose.pos.z, M.Atan2(heading.x, heading.z)];
    }

    static object Record(NetHarness net, NetHarness control, int t)
    {
        ref var server = ref net.Server;
        Require(server.Sim.Digest() == control.Server.Sim.Digest(), "Server diverged");
        var cars = new object[Players];
        for (int c = 0; c < Players; c++)
        {
            ref var client = ref net.Clients[c];
            ref var reference = ref control.Clients[c];
            Require(client.Sim.Digest() == reference.Sim.Digest(), "Prediction diverged");
            Require(client.Rendered.Equals(reference.Rendered) && client.ResimTicks == reference.ResimTicks, "Render state diverged");
            Require(client.CaptureFailures == 0, "Prediction buffer exceeded");
            Require(t < 30 || client.Synced, "Join timeout");
            bool visible = net.Clients[0].RemotePose(c, out var remote);
            bool shown = control.Clients[0].RemotePose(c, out var expected);
            Require(visible == shown && (!visible || remote.Equals(expected)), "Remote render diverged");
            bool present = server.Sim.IsActive(c);
            if (c == 2 && t == 232) Require(!present && !visible, "Ghost after departure");
            if (c == 2 && t == 270) Require(present && visible, "Missing after rejoin");
            cars[c] = new {
                a = present ? Point(server.Sim.CarPose(c)) : null,
                p = client.Synced && client.Sim.IsActive(c) ? Point(client.Sim.CarPose(c)) : null,
                r = visible ? Point(remote) : null,
                g = server.Entities[c].Generation,
                k = client.Tick, q = client.LastResimTicks, e = client.LastError,
                s = server.Sim.Inputs[c].Steering, h = server.Sim.Inputs[c].Throttle,
                b = server.Sim.Inputs[c].Brake
            };
        }
        return new { t = server.Tick, cars, loss = net.Up.Sum(x => x.Lost) + net.Down.Sum(x => x.Lost) };
    }

    static object Run(string name, int latency, int jitter, int percent)
    {
        Traffic traffic = default;
        var settings = VehicleNetSettings.Production(32 * 1024, NetScene.Dt, 1000, 600);
        var up = NetLinkSettings.Lossless(latency, Capacity, 96);
        up.Jitter = jitter;
        up.Loss = percent / 100f;
        var down = up;
        down.Seed ^= 0x94B4AF9u;
        using var net = new NetHarness(Players, Players, up, down, settings, steps: true);
        using var control = new NetHarness(Players, Players, up, down, settings, steps: true);
        var clients = new Socket[Players];
        var servers = new Socket[Players];
        var frames = new object[Duration];
        try
        {
            for (int i = 0; i < Players; i++)
            {
                clients[i] = LocalSocket();
                servers[i] = LocalSocket();
                clients[i].Connect(servers[i].LocalEndPoint!);
                servers[i].Connect(clients[i].LocalEndPoint!);
            }
            for (int t = 0; t < Duration; t++)
            {
                Lifecycle(control, t);
                Lifecycle(net, t);
                control.TickAdaptive();
                Tick(net, clients, servers, ref traffic);
                frames[t] = Record(net, control, t);
            }
            long resim = net.Clients.Sum(x => x.ResimTicks);
            int datagrams = traffic.Datagrams, ignored = traffic.Ignored, outdated = traffic.Outdated;
            long bytes = traffic.Bytes;
            Require(resim > Duration && datagrams > 4500, "Incomplete replay");
            Require(net.Server.Spawns == 2 && net.Server.Despawns == 2, "Wrong lifecycle");
            Require(net.Up.All(x => x.Dropped == 0) && net.Down.All(x => x.Dropped == 0), "Queue overflow");
            Require(net.Up.Sum(x => x.Delivered) + net.Down.Sum(x => x.Delivered) == datagrams, "Missing delivery");
            Require(net.Up.Sum(x => x.BytesDelivered) + net.Down.Sum(x => x.BytesDelivered) == bytes, "Missing payload");
            Require(percent > 0 ? net.Up.Any(x => x.Lost > 0) && net.Down.Any(x => x.Lost > 0) : outdated == 0, "Trace conditions differ");
            string digest = net.Server.Sim.Digest().ToString("X16");
            Console.WriteLine($"{name}   packets={datagrams} bytes={bytes} skipped_inputs={ignored} rejected_states={outdated} replayed_ticks={resim} digest={digest}");
            return new { name, latency, jitter, percent, rate = Rate, datagrams, bytes, ignored, outdated, resim, digest, frames };
        }
        finally
        {
            foreach (var socket in clients) socket?.Dispose();
            foreach (var socket in servers) socket?.Dispose();
        }
    }

    public static void Main(string[] args)
    {
        if (args.Length > 1) throw new ArgumentException("Supply one HTML output path or omit the path.");
        string path = Path.GetFullPath(args.Length == 1 ? args[0] : Path.Join(AppContext.BaseDirectory, "Py-Replay.html"));
        if (!path.EndsWith(".html", StringComparison.OrdinalIgnoreCase)) throw new ArgumentException("Use an .html output path.");
        long live = PyMemory.Live;
        object[] traces = [Run("Clean", 1, 0, 0), Run("Jitter", 3, 2, 5), Run("Heavy loss", 5, 3, 12)];
        Require(live == PyMemory.Live, "Native allocations leaked");
        using var stream = typeof(Program).Assembly.GetManifestResourceStream("Py.Replay.html")!;
        using var reader = new StreamReader(stream);
        string template = reader.ReadToEnd();
        Require(template.Contains("__TRACES__"), "Missing replay data slot");
        string result = template.Replace("__TRACES__", JsonSerializer.Serialize(traces));
        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
        File.WriteAllText(path, result);
        Console.WriteLine($"Matched {Duration * traces.Length} server and {Duration * Players * traces.Length} predicted frames. Native block delta {PyMemory.Live - live}.");
        Console.WriteLine(path);
    }
}
