namespace Py.Showcase;

internal static class Lab
{
    public static IEnumerable<Stage> Build() =>
    [
        new("impact", "Rigid bodies", "Break the stack",
            "A weighted sphere hits 21 loose blocks. Compare how far the impact travels through the pyramid.",
            "Launch speed", "Use the slow shot to check that the wall stays put, then tune the faster hit for a chain reaction.",
            ["World.AddDynamic", "World.MotionRef", "World.Step"], [Impact(25), Impact(15), Impact(6)]),
        new("rebound", "Rigid bodies", "Bounce test",
            "Drop the same three balls onto a level court. Only the surface restitution changes.",
            "Restitution", "Tune the first rebound against your character’s reach. Check the time it takes for the ball to settle.",
            ["World.AddMaterial", "Material.Restitution", "Material.RestitutionCombine"], [Bounce(0.86f), Bounce(0.48f), Bounce(0)]),
        new("sensor", "Queries", "Proximity sensor",
            "The probe follows a fixed scan path. The line ends at the nearest point on an eligible surface.",
            "Sensor range", "Set the activation radius just above the maximum distance at which a pickup should respond.",
            ["World.PointDistance", "PointInput", "DistanceHit"], [Sensor(2.4f), Sensor(0.65f)]),
        new("gates", "Queries", "Collision lanes",
            "A pair of gates blocks different collision layers. Send a ball down the same lane with a different layer mask.",
            "Ball mask", "Use two-way masks for locked doors and team barriers. Test every allowed and denied path.",
            ["Filter.IsEnabled", "World.AddStatic", "World.AddDynamic"], [Gates(2), Gates(1), Gates(0)]),
        new("rewind", "Multiplayer", "Rewind the shot",
            "The player fires at a moving target. Compare what the server sees when the request arrives with the recorded firing pose.",
            "Server query", "Keep a history longer than the delay you support. Reject shots outside the history window.",
            ["PoseHistory.Record", "PoseHistory.CastRay", "World.CastRay"], [Rewind(true), Rewind(false)])
    ];

    static Pose At(float x, float y, float z = 0) => new(Q.Identity, new V3(x, y, z));

    static void Floor(ref World w, Take t, float width, float depth)
    {
        var size = new V3(width, 0.4f, depth);
        var p = At(0, -0.2f);
        w.AddStatic(w.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity), p, Filter.Default);
        t.Add("box", "ground", size, "Floor", p.pos);
    }

    static Take Impact(float speed)
    {
        var w = World.Create(32);
        try
        {
            var take = new Take($"{speed} m/s", new V3(0, 2.2f, -0.5f), new V3(9, 7.7f, -13.5f), 30, "Speed · m/s", "Blocks moved", "Peak lift · m");
            Floor(ref w, take, 23, 28);
            int cube = w.Shapes.AddBox(V3.Zero, new V3(0.49f), Q.Identity);
            var rows = new[] { "blue", "teal", "blue", "teal", "lime", "amber" };
            var starts = new List<V3>();
            for (int row = 0; row < 6; row++)
            for (int i = 0; i < 6 - row; i++)
            {
                var pos = At(i - (5 - row) * 0.5f, 0.5f + row * 0.985f, 0);
                starts.Add(pos.pos);
                w.AddDynamic(cube, pos, 1f, Filter.Default);
                take.Add("box", rows[row], new V3(0.98f), $"Block {starts.Count}");
            }
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.7f), At(-0.15f, 0.72f, -6.2f), 4f, Filter.Default);
            w.MotionRef(ball).Linear = new V3(0f, 0f, speed);
            take.Add("ball", "coral", new V3(1.4f), "Impact ball");
            float lift = 0;
            int peak = 0;
            for (int frame = 0; frame < 120; frame++)
            {
                int moved = 0;
                for (int i = 1; i <= ball; i++)
                {
                    var p = w.Bodies[i].Pose;
                    take.Set(i, p);
                    if (i == ball) break;
                    if (M.DistanceSq(starts[i - 1], p.pos) > 0.25f) moved++;
                    lift = M.Max(lift, p.pos.y - starts[i - 1].y);
                }
                peak = Math.Max(peak, moved);
                take.Capture(moved == 0 ? "Approach" : "Blocks displaced by at least 0.5 m", M.Length(w.MotionRef(ball).Linear), moved, lift);
                w.Step();
                w.Step();
            }
            take.Result = $"{peak} of 21 blocks moved at least half a metre at the same time.";
            return take;
        }
        finally { w.Dispose(); }
    }

    static Take Bounce(float bounce)
    {
        var w = World.Create(8);
        try
        {
            var take = new Take($"{bounce:0.00}", new V3(0, 3, 0), new V3(3, 5, 12), 30, "Height · m", "Vertical · m/s", "Rebound · m");
            Floor(ref w, take, 12, 6);
            var material = Material.Default;
            material.Restitution = bounce;
            ushort id = w.AddMaterial(material);
            int shape = w.Shapes.AddSphere(V3.Zero, 0.45f);
            for (int i = 0; i < 3; i++)
            {
                w.AddDynamic(shape, At((i - 1) * 2.5f, 2 + 2 * i), 1, Filter.Default, id);
                take.Add("ball", i == 0 ? "teal" : i == 1 ? "blue" : "amber", new V3(0.9f), $"Drop {i + 1}");
            }
            float peak = 0f;
            bool landed = false;
            for (int f = 0; f < 144; f++)
            {
                for (int i = 1; i <= 3; i++) take.Set(i, w.Bodies[i].Pose);
                float h = w.Bodies[3].Pose.pos.y - 0.45f;
                float v = w.MotionRef(3).Linear.y;
                if (h < 0.1f || v > 0f) landed = true;
                if (landed) peak = M.Max(peak, h);
                take.Capture(landed ? "Amber ball after contact" : "Tracking the amber ball", h, v, peak);
                w.Step();
                w.Step();
            }
            take.Result = $"The amber ball cleared the floor by {peak:0.00} m after contact.";
            return take;
        }
        finally { w.Dispose(); }
    }

    static Take Sensor(float range)
    {
        var w = World.Create(8);
        try
        {
            var take = new Take($"{range:0.##} m", new V3(0, 1, 0), new V3(3, 10, 11), 30, "In range", "Distance · m", "Detections");
            int cube = w.Shapes.AddBox(V3.Zero, new V3(1), Q.Identity);
            int orb = w.Shapes.AddSphere(V3.Zero, 1f);
            for (int i = -1; i <= 1; i++)
            {
                var pos = At(i * 3.6f, 1, i == 0 ? 1.8f : -1.8f);
                w.AddStatic(i == 0 ? orb : cube, pos, Filter.Default);
                take.Add(i == 0 ? "ball" : "box", i == 0 ? "blue" : "slate", new V3(2), "Scanned surface", pos.pos);
            }
            w.UpdateBroadphase();
            int probe = take.Add("ball", "amber", new V3(0.32f), "Probe");
            int line = take.Add("link", "amber", new V3(0.065f), "Shortest distance");
            int point = take.Add("ball", "lime", new V3(0.24f), "Nearest point");
            int ring = take.Add("ring", "teal", new V3(2 * range, 0.03f, 2 * range), "Scan radius");
            int found = 0;
            for (int f = 0; f <= 150; f++)
            {
                var p = new V3(f * 0.08f - 6, 1, 0.46f * M.Sin(f * 0.09f));
                take.Set(probe, p);
                take.Set(ring, p);
                bool hit = w.PointDistance(new PointInput(p, range, Filter.Default), out var h);
                if (hit)
                {
                    found++;
                    take.Link(line, p, h.Position);
                    take.Set(point, h.Position);
                }
                else
                {
                    take.Hide(point);
                    take.Hide(line);
                }
                take.Capture(hit ? $"Surface {h.Body + 1} detected" : "No hit within range", hit ? 1 : 0, hit ? h.Distance : 0, found);
            }
            take.Result = $"A surface was in range for {found} of {take.Frames.Count} samples.";
            return take;
        }
        finally { w.Dispose(); }
    }

    static Take Gates(uint mask)
    {
        var w = World.Create(8);
        try
        {
            w.Gravity = V3.Zero;
            var take = new Take(mask == 1 ? "Blue" : mask == 2 ? "Coral" : "Neither", new V3(0, 1, 0), new V3(3, 7, 12), 30, "Travel · m", "Speed · m/s");
            int gate = w.Shapes.AddBox(V3.Zero, new V3(0.13f, 1.3f, 1.5f), Q.Identity);
            for (int i = 0; i < 2; i++)
            {
                var pos = At(i * 4 - 2, 1.3f);
                w.AddStatic(gate, pos, new Filter(1u << i, 4));
                take.Add("box", i == 0 ? "blue" : "coral", new V3(0.26f, 2.6f, 3), "Barrier", pos.pos);
            }
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.45f), At(-5.5f, 1.3f), 1f, new Filter(4, mask));
            w.MotionRef(ball).Linear = new V3(3, 0, 0);
            take.Add("ball", "amber", new V3(0.9f), "Traveller");
            float distance = 0;
            for (int f = 0; f < 111; f++)
            {
                var pose = w.Bodies[ball].Pose;
                take.Set(ball, pose);
                distance = pose.pos.x + 5.5f;
                float speed = M.Length(w.MotionRef(ball).Linear);
                take.Capture(speed < 0.1f ? "Blocked by matching layer" : "Crossing the lane", distance, speed);
                w.Step();
                w.Step();
            }
            take.Result = $"The ball travelled {distance:0.00} m with {take.Label.ToLowerInvariant()} selected.";
            return take;
        }
        finally { w.Dispose(); }
    }

    static Take Rewind(bool compensate)
    {
        var w = World.Create(8);
        var history = PoseHistory.Create(128, 4);
        try
        {
            var take = new Take(compensate ? "At fire time" : "On arrival", new V3(0, 1, 0), new V3(1, 9, 12), 30, "Time · s", "Delay · ms", "Hit");
            int target = w.AddKinematic(w.Shapes.AddBox(V3.Zero, new V3(0.4f, 1, 0.4f), Q.Identity), At(-5, 1, -2), Filter.Default);
            w.MotionRef(target).Linear = new V3(3, 0, 0);
            history.Track(target);
            take.Add("box", "coral", new V3(0.8f, 2, 0.8f), "Current target");
            int ghost = take.Add("box", "glass", new V3(0.8f, 2, 0.8f), "Target at fire time");
            var start = new V3(0, 1, 3);
            take.Add("cylinder", "blue", new V3(1.2f, 1.8f, 1.2f), "Emitter", new V3(0, 0.9f, 3));
            int ray = take.Add("link", "amber", new V3(0.06f), "Sightline");
            int verdict = take.Add("ball", "lime", new V3(0.32f), "Confirmed hit");
            take.Hide(ghost);
            take.Hide(verdict);
            take.Hide(ray);
            bool hit = false;
            const int fire = 100, arrival = 124;
            var shot = new RayInput(start, new V3(0, 1, -5), Filter.Default);
            for (int tick = 1; tick <= 194; tick++)
            {
                w.Step();
                history.Record(w);
                if ((tick & 1) != 0) continue;
                take.Set(target, w.Bodies[target].Pose);
                if (tick == fire)
                {
                    if (!history.TryGetPose(fire, target, out var pose)) throw new InvalidOperationException();
                    take.Set(ghost, pose);
                    take.Link(ray, start, shot.End);
                }
                if (tick == arrival)
                {
                    RayHit h;
                    hit = compensate ? history.CastRay(w, fire, 0f, shot, out h) : w.CastRay(shot, out h);
                    if (hit)
                    {
                        take.Link(ray, start, h.Position);
                        take.Set(verdict, h.Position);
                    }
                }
                take.Capture(tick < fire ? "Target crossing" : tick < arrival ? "Shot in transit" : hit ? "Historical hit confirmed" : "Live target has moved",
                    tick / 60f, Math.Clamp(tick - fire, 0, arrival - fire) * (1000f / 60f), hit ? 1 : 0);
            }
            if (hit != compensate) throw new InvalidOperationException("Unexpected rewind result");
            take.Result = hit ? "The firing pose confirms a hit 400 ms later." : "The target moved 1.20 m before the shot arrived and the ray missed.";
            return take;
        }
        finally
        {
            history.Dispose();
            w.Dispose();
        }
    }
}
