namespace Py.Showcase;

internal static class ArcadeForce
{
    public static IEnumerable<Game> Build() =>
    [
        new("precision-demolition", "Precision demolition",
            "Break the amber panel on its plinth. Side aim 50 shoots straight. Increase lob power to aim higher.",
            "Side aim", "Lob power", Demolish, Aim),
        new("ring-drop", "Ring drop",
            "Keep the ball in the teal bin. Swing left below 50 and right above 50. Increase the delay to release later.",
            "Swing", "Release delay", Drop, Release)
    ];

    static void Block(ref World w, Take t, V3 center, V3 size, string color, string name)
    {
        int shape = w.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        w.AddStatic(shape, new Pose(Q.Identity, center), Filter.Default);
        t.Add("box", color, size, name, center);
    }

    static (V3 Start, V3 Target, int Ticks) Range(int level)
    {
        int ticks = 40 + level * 13 % 24;
        var start = new V3((level * 7 % 39 - 19) * 0.06f, 0.5f, 3.7f);
        var target = new V3((level * 37 % 53 - 26) * 0.09f, 1.3f + level * 19 % 31 * 0.06f,
            start.z - 8f * ticks / 60 - 0.36f);
        return (start, target, ticks);
    }

    static (int X, int Y) Aim(int level)
    {
        var (start, target, ticks) = Range(level);
        float time = ticks / 60f;
        float vx = (target.x - start.x) / time;
        float vy = (target.y - start.y) / time + 4.905f * time;
        return ((int)MathF.Round(50 + vx / 0.12f), (int)MathF.Round(vy / 0.1f));
    }

    static Round Demolish(int level, int x, int y)
    {
        var (start, center, ticks) = Range(level);
        var t = new Take($"Level {level}", new(0, 1.7f, 0), new(4.5f, 7.7f, 12), 20,
            "Ball height (m)", "Damage (N·s)", "Loose bricks");
        var w = World.Create(16);
        var walls = Destructibles.Create(1, 8);
        try
        {
            Block(ref w, t, new(0, -0.1f, 0), new(10, 0.2f, 13), "ground", "Floor");
            var half = new V3(0.84f - level * 0.0018f, 0.6f - level * 0.0012f, 0.16f);
            float pedestal = center.y - half.y;
            Block(ref w, t, new(center.x, pedestal / 2, center.z), new(half.x * 2 + 0.18f, pedestal, 0.6f), "slate", "Plinth");
            var origin = new Pose(Q.Identity, center);
            var settings = DestructibleDesc.Default(12);
            settings.Scatter = 1.6f;
            int wall;
            using (var bricks = Fracture.Bricks(ref w.Shapes, half, 3, 2, 1, 16))
                wall = walls.Add(ref w, bricks, origin, settings);
            var pieces = new int[walls[wall].PieceCount];
            for (int i = 0; i < pieces.Length; i++)
                pieces[i] = t.Add("box", i % 2 == 0 ? "amber" : "#ffcf67", new(half.x * 2 / 3 - 0.016f, half.y - 0.016f, 0.32f), "Tile");
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.2f), new Pose(Q.Identity, start), 4, Filter.Default);
            w.MotionRef(ball).Linear = new V3((x - 50) * 0.12f, y * 0.1f, -8);
            t.Add("cylinder", "slate", new(0.7f, 0.3f, 0.7f), "Launcher", start - V3.Up * 0.35f);
            int shot = t.Add("ball", "teal", new(0.4f), "Ball");
            var miss = V3.Zero;
            for (int tick = 0; tick <= 150; tick++)
            {
                var pose = w.BodyRef(ball).Pose;
                if (tick == ticks) miss = pose.pos - center;
                if (tick % 3 == 0)
                {
                    ref readonly var panel = ref walls[wall];
                    for (int i = 0; i < pieces.Length; i++)
                    {
                        int piece = panel.FirstPiece + i;
                        t.Set(pieces[i], panel.IsIntact ? origin * walls.Pieces[piece].Local : w.BodyRef(walls.PieceBodies[piece]).Pose);
                    }
                    if (pose.pos.z < -6.5f || MathF.Abs(pose.pos.x) > 5) t.Hide(shot);
                    else t.Set(shot, pose);
                    t.Capture(!panel.IsIntact ? "Panel shattered" : tick < ticks ? "Ball in flight" : "Panel still standing",
                        pose.pos.y, panel.Damage, panel.IsIntact ? 0 : panel.PieceCount);
                }
                if (tick == 150) break;
                w.Step();
                walls.Update(ref w);
            }
            bool won = !walls[wall].IsIntact;
            string feedback = won ? $"All six tiles broke free after {walls[wall].BrokenTick * w.FixedDelta:F2} s." :
                MathF.Abs(miss.x) > half.x ? miss.x > 0 ? "Aim further left." : "Aim further right." :
                miss.y < 0 ? "Too low. Add lob power." : "Too high. Reduce lob power.";
            t.Result = $"The panel took {walls[wall].Damage:F1} N·s of damage against a 12 N·s threshold. {feedback}";
            return new(t, won, feedback);
        }
        finally
        {
            walls.Dispose();
            w.Dispose();
        }
    }

    static int Direction(int level) => level % 2 == 0 ? -1 : 1;

    static (int X, int Y) Release(int level) => (50 + Direction(level) * (14 + level * 7 % 18), 10 + level * 13 % 30);

    static Round Drop(int level, int x, int y)
    {
        var t = new Take($"Level {level}", new(0, 2.5f, 0), new(0.6f, 5.6f, 12.5f), 20,
            "Height (m)", "Speed (m/s)", "Bin offset (m)");
        var hint = Release(level);
        float height = 0.85f + 0.04f * (level * 5 % 17);
        float radius = 0.77f - level * 0.00145f;
        float center = Swing(level, hint.X, hint.Y, height).x;
        var landing = Swing(level, x, y, height, t, center, radius);
        float miss = landing.x - center;
        bool won = Inside(landing, center, radius, height);
        string feedback = won ? $"Caught the ball {MathF.Abs(miss):F2} m from the center." :
            miss < 0 ? $"Finished {MathF.Abs(miss):F2} m left of center. Move the swing slider right." :
            $"Finished {miss:F2} m right of center. Move the swing slider left.";
        t.Result = $"The bin is {radius * 2:F2} m wide. {feedback}";
        return new(t, won, feedback);
    }

    static bool Inside(V3 p, float center, float radius, float height)
        => MathF.Abs(p.x - center) + 0.23f <= radius + 0.01f && p.y >= 0 && p.y + 0.23f < height;

    static V3 Swing(int level, int x, int y, float height, Take? t = null, float center = 0, float radius = 0)
    {
        var w = World.Create(16);
        try
        {
            float length = 2 + 0.04f * (level * 11 % 25);
            var start = new V3(-2.6f * Direction(level), 2.3f + 0.03f * (level % 11), 0);
            var anchor = start + V3.Up * length;
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.23f), new Pose(Q.Identity, start), 1, Filter.Default);
            w.MotionRef(ball).Linear = V3.Right * ((x - 50) * 0.16f);
            int cable = w.AddJoint(Joint.Distance(Joint.World, anchor, ball, V3.Zero, length, length));
            int release = 3 * y / 4;
            int weight = 0, line = 0;
            if (t != null)
            {
                Block(ref w, t, new(0, -0.1f, 0), new(12, 0.2f, 4), "ground", "Floor");
                for (int side = -1; side <= 1; side += 2)
                    Block(ref w, t, new(side * 5.65f, 0.35f, 0), new(0.2f, 0.7f, 1.5f), "slate", "End stop");
                t.Add("box", "slate", new(0.2f, anchor.y, 0.2f), "Mast", new(anchor.x, anchor.y / 2, -1));
                t.Add("box", "slate", new(0.2f, 0.2f, 1.2f), "Beam", anchor - V3.Forward * 0.5f);
                t.Add("ball", "white", new(0.32f), "Anchor", anchor);
                t.Add("ring", "teal", new(2 * radius, 0.07f, 2 * radius), "Goal", new(center, height, 0));
                for (int side = -1; side <= 1; side += 2)
                    Block(ref w, t, new(center + side * (radius + 0.08f), height / 2, 0),
                        new(0.16f, height, 2 * radius), "teal", "Bin wall");
                t.Add("box", "glass", new(2 * radius, height, 2 * radius), "Catch zone", new(center, height / 2, 0));
                weight = t.Add("ball", "amber", new(0.46f), "Weight");
                line = t.Add("link", "white", new(0.06f), "Cable");
            }
            for (int tick = 0; ; tick++)
            {
                if (tick == release)
                {
                    w.Joints[cable].Enabled = 0;
                    w.Wake(ball);
                }
                var pose = w.BodyRef(ball).Pose;
                if (t != null && tick % 3 == 0)
                {
                    if (MathF.Abs(pose.pos.x) > 5.9f) t.Hide(weight);
                    else t.Set(weight, pose);
                    if (tick < release) t.Link(line, anchor, pose.pos);
                    else t.Hide(line);
                    t.Capture(tick < release ? "Swing" : Inside(pose.pos, center, radius, height) ? "In the bin" :
                        pose.pos.y < height ? "Outside the bin" : "Cable released",
                        pose.pos.y, M.Length(w.MotionRef(ball).Linear), pose.pos.x - center);
                }
                if (tick == 180)
                {
                    if (t == null) throw new InvalidOperationException($"No reference landing for level {level}.");
                    return pose.pos;
                }
                w.Step();
                var next = w.BodyRef(ball).Pose.pos;
                if (t == null && pose.pos.y >= height && next.y < height)
                    return pose.pos + (next - pose.pos) * ((pose.pos.y - height) / (pose.pos.y - next.y));
            }
        }
        finally { w.Dispose(); }
    }
}
