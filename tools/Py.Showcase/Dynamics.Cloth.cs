namespace Py.Showcase;

internal static partial class Dynamics
{
    static List<(int Id, int A, int B)> Mesh(Take t, ClothRange sheet, int stride)
    {
        var links = new List<(int, int, int)>();
        int rows = sheet.Count / sheet.Columns;
        for (int y = 0; y < rows; y += stride)
        for (int x = 0; x < sheet.Columns; x += stride)
        {
            int a = sheet.At(x, y);
            if (x > 0)
            {
                string color = y == rows - 1 || y == 0 ? "amber" : "teal";
                links.Add((t.Add("link", color, new(0.07f), "Row"), a, sheet.At(x - stride, y)));
            }
            if (y > 0)
            {
                string color = x == sheet.Columns - 1 || x == 0 ? "amber" : "blue";
                links.Add((t.Add("link", color, new(0.07f), "Column"), a, sheet.At(x, y - stride)));
            }
        }
        return links;
    }

    static void Post(Take t, ref Cloth cloth, int i)
    {
        var p = cloth.Position(i);
        cloth.Pin(i, p);
        t.Add("cylinder", "slate", new(0.14f, p.y, 0.14f), "Post", p - V3.Up * (p.y / 2));
        t.Add("ball", "white", new(0.22f), "Pin", p);
    }

    static Take Sail(int speed)
    {
        var t = new Take($"{speed} m/s", new(0, 2, 0.5f), new(5f, 4f, 5f), 30,
            "Wind (m/s)", "Drift (m)", "Lift (m)");
        var w = World.Create(8);
        var sheet = Cloth.Create();
        try
        {
            Floor(ref w, t, 6, 6);
            w.UpdateBroadphase();
            sheet.Drag = 1;
            var sail = sheet.Sheet(new(-2, 3.6f, 0), V3.Right, V3.Down, 4, 2.4f, 11, 7, 2f, 0f, 0.01f);
            Post(t, ref sheet, sail.At(0, 0));
            Post(t, ref sheet, sail.At(10, 0));
            var links = Mesh(t, sail, 2);
            float peak = 0;
            for (int tick = 0; tick <= 300; tick++)
            {
                int wind = tick >= 30 && tick < 180 ? speed : 0;
                var tip = sheet.Position(sail.At(5, 6));
                peak = MathF.Max(peak, tip.z);
                if (tick % 2 == 0)
                {
                    foreach (var (id, a, b) in links) t.Link(id, sheet.Position(a), sheet.Position(b));
                    t.Capture(tick < 30 ? "Hanging at rest" : wind > 0 ? "Wind against the sheet" : "Wind off · sheet settling",
                        wind, tip.z, tip.y - 1.2f);
                }
                if (tick < 300) Cloth.Step(ref sheet, w, w.FixedDelta, 6, V3.Forward * wind);
            }
            if (!(peak > 0 && peak < 2.6f && (speed < 10 ? peak < 1.7f : peak > 1.7f)))
                throw new InvalidOperationException($"Wind at {speed} m/s moved the edge by {peak} m.");
            t.Result = $"The middle of the free edge moved {peak:F2} m downwind at its peak.";
            return t;
        }
        finally
        {
            sheet.Dispose();
            w.Dispose();
        }
    }

    static Take Net(bool coupled)
    {
        var t = new Take(coupled ? "Two-way" : "One-way", new(0, 2.2f, 0), new(3.4f, 4.8f, 7.8f), 30,
            "Crate height (m)", "Net center (m)", "Vertical speed (m/s)");
        var w = World.Create(8);
        var sheet = Cloth.Create(1024, 4096);
        try
        {
            Floor(ref w, t, 5, 5);
            int cube = w.Shapes.AddBox(V3.Zero, new(0.3f), Q.Identity);
            int body = w.AddDynamic(cube, new Pose(Q.Identity, new(0, 4.5f, 0)), 1, Filter.Default);
            int crate = t.Add("box", "coral", new(0.6f), "Crate");
            w.UpdateBroadphase();
            sheet.Drag = 0;
            sheet.Damping = 1;
            if (coupled) sheet.Flags = ClothFlags.Couple;
            var net = sheet.Sheet(new(-1.5f, 3, -1.5f), V3.Right, V3.Forward, 3, 3, 25, 25, 3, 0, 1e-4f, 0.04f);
            for (int corner = 0; corner < 4; corner++)
                Post(t, ref sheet, net.At((corner & 1) * 24, (corner >> 1) * 24));
            var links = Mesh(t, net, 6);
            float lowest = 4.5f;
            for (int tick = 0; tick <= 210; tick++)
            {
                var pose = w.BodyRef(body).Pose;
                lowest = MathF.Min(lowest, pose.pos.y);
                if (tick % 2 == 0)
                {
                    t.Set(crate, pose);
                    foreach (var (id, a, b) in links) t.Link(id, sheet.Position(a), sheet.Position(b));
                    t.Capture(lowest > 3.34f ? "Free fall" : coupled ? "Net supports the load" :
                        pose.pos.y < 0.35f ? "Crate on the floor" : "Passing through the net",
                        pose.pos.y, sheet.Position(net.At(12, 12)).y, w.MotionRef(body).Linear.y);
                }
                if (tick == 210) break;
                Cloth.Step(ref sheet, w, w.FixedDelta, 8);
                sheet.ApplyPushes(ref w);
                w.Step();
            }
            float end = w.BodyRef(body).Pose.pos.y;
            if (coupled ? lowest < 2.4f || end < 2.7f || end > 3.4f : end > 0.35f)
                throw new InvalidOperationException($"Net ({t.Label}) ended at {end} m, low {lowest} m.");
            t.Result = $"The crate dropped {4.5f - lowest:F2} m and finished with its center {end:F2} m above the floor.";
            return t;
        }
        finally
        {
            sheet.Dispose();
            w.Dispose();
        }
    }

    static Take Swing(int speed)
    {
        var t = new Take($"{speed} m/s", new(0.5f, 2, 0), new(1.8f, 3.8f, 8.3f), 30,
            "Load travel (m)", "Speed (m/s)", "Blocks moved");
        var w = World.Create(16);
        var rope = Cloth.Create();
        try
        {
            Floor(ref w, t, 10, 4);
            var anchor = new V3(0, 4.2f, 0);
            var start = new V3(0, 1.25f, 0);
            t.Add("box", "slate", new(0.4f, 0.24f, 2.6f), "Gantry", anchor + new V3(0, 0.14f, -1));
            t.Add("box", "slate", new(0.4f, 4.4f, 0.4f), "Gantry post", new(0, 2.2f, -1.8f));
            t.Add("ball", "white", new(0.3f), "Anchor", anchor);
            int load = w.AddDynamic(w.Shapes.AddBox(V3.Zero, new(0.35f), Q.Identity), new Pose(Q.Identity, start), 2, Filter.Default);
            w.MotionRef(load).Linear = V3.Right * speed;
            int weight = t.Add("box", "amber", new(0.7f), "Weight");
            var end = V3.Up * 0.35f;
            var r = rope.Rope(anchor, start + end, 12, 0.4f, 0f);
            rope.Pin(r.First, anchor);
            rope.Attach(r.Last, load, end);
            var links = new int[r.Count - 1];
            for (int i = 0; i < links.Length; i++)
                links[i] = t.Add("link", i % 2 == 0 ? "teal" : "white", new(0.09f), "Rope");
            var tower = new (int Body, int Id, V3 Origin)[6];
            int block = w.Shapes.AddBox(V3.Zero, new(0.3f), Q.Identity);
            for (int i = 0; i < tower.Length; i++)
            {
                var pos = new V3(2, i * 0.6f + 0.3f, 0);
                tower[i] = (w.AddDynamic(block, new Pose(Q.Identity, pos), 0.4f, Filter.Default),
                    t.Add("box", i % 2 == 0 ? "blue" : "coral", new(0.6f), "Block"), pos);
            }
            w.UpdateBroadphase();
            int moved = 0;
            float reach = 0;
            for (int tick = 0; tick <= 300; tick++)
            {
                var pose = w.BodyRef(load).Pose;
                reach = MathF.Max(reach, pose.pos.x);
                if (tick % 2 == 0)
                {
                    t.Set(weight, pose);
                    for (int i = 0; i < links.Length; i++)
                        t.Link(links[i], rope.Position(r.First + i), rope.Position(r.First + i + 1));
                    moved = 0;
                    foreach (var (body, id, origin) in tower)
                    {
                        var p = w.BodyRef(body).Pose;
                        t.Set(id, p);
                        if (M.Distance(p.pos, origin) > 0.3f) moved++;
                    }
                    t.Capture(moved > 0 ? "Tower disturbed" : w.MotionRef(load).Linear.x > 0 ? "Swing toward tower" : "Return swing",
                        pose.pos.x, M.Length(w.MotionRef(load).Linear), moved);
                }
                if (tick == 300) break;
                Cloth.Step(ref rope, w, w.FixedDelta, 8);
                rope.ApplyPushes(ref w);
                w.Step();
            }
            if ((moved > 0) != (speed > 1) || reach > 3.1f)
                throw new InvalidOperationException($"Swing at {speed} m/s displaced {moved} blocks and reached {reach} m.");
            t.Result = $"The load reached {reach:F2} m to the right. {moved} of 6 blocks ended over 30 cm from their starts.";
            return t;
        }
        finally
        {
            rope.Dispose();
            w.Dispose();
        }
    }
}
