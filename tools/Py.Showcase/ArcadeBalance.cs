namespace Py.Showcase;

internal static class ArcadeBalance
{
    public static IEnumerable<Game> Build() =>
    [
        new("cargo-scale", "Cargo scale",
            "Keep both crates on the beam. Match the landing times and finish within 3° of level. The wider crate is heavier.",
            "Teal arm length", "Teal drop delay", Balance, BalanceHint),
        new("split-line", "Split line",
            "Bowl over all three coral pins and keep the amber pin upright inside its ring. Aim at 50 to roll straight.",
            "Start left to right", "Aim left to right", Bowl, BowlHint)
    ];

    static void Block(ref World w, Take t, V3 position, V3 size, string color, string name)
    {
        int shape = w.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        w.AddStatic(shape, new Pose(Q.Identity, position), Filter.Default);
        t.Add("box", color, size, name, position);
    }

    static (int X, int Y) BalanceHint(int level) => (13 + level * 23 % 75, 12 + level * 41 % 73);

    static int DropTick(int setting) => 10 + setting * 3 / 5;

    static float Arm(int setting) => 0.6f + setting * 0.026f;

    static Round Balance(int level, int arm, int delay)
    {
        var hint = BalanceHint(level);
        float ratio = 0.83f + (level * 11 % 13) * 0.035f;
        float height = 3.55f + (level * 17 % 37) * 0.03f;
        float limit = 10 - level * 0.02f;
        var t = new Take($"Scale {level}", new(0, 2.4f, 0), new(1.6f, 5.2f, 10.8f), 30,
            "Tilt (°)", "Peak (°)", "Limit (°)");
        var w = World.Create(16);
        try
        {
            w.Materials[0].Friction = 0.7f;
            Block(ref w, t, new(0, -0.1f, 0), new(13, 0.2f, 4), "ground", "Floor");
            var pivot = new V3(0, 1.95f, 0);
            t.Add("box", "slate", new(0.46f, pivot.y, 0.38f), "Support", new(0, pivot.y / 2, -0.94f));
            int axle = t.Add("link", "white", new(0.36f), "Axle");
            t.Link(axle, pivot - V3.Forward, pivot + V3.Forward * 0.86f);
            var size = new V3(8.4f, 0.22f, 1.5f);
            int beam = w.AddDynamic(w.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity), new Pose(Q.Identity, pivot), 4, Filter.Default);
            var axis = M.FromTo(V3.Right, V3.Forward);
            w.AddJoint(Joint.Servo(Joint.World, new Pose(axis, pivot), beam, new Pose(axis, V3.Zero), 0, 78, 18, 30));
            int plank = t.Add("box", "blue", size, "Beam");
            int marks = t.Shapes.Count;
            for (int i = -8; i <= 8; i++)
                t.Add("box", Math.Abs(i) == 8 ? "coral" : "white", new(0.05f, 0.02f, i % 2 == 0 ? 0.38f : 0.2f), "Graduation");
            var loads = new (int Body, int Model, int Band, int Cable, int Release)[2];
            for (int i = 0; i < 2; i++)
            {
                float weight = i == 0 ? ratio : 1;
                var start = new V3(i == 0 ? -Arm(hint.X) / ratio : Arm(arm), height, 0);
                var box = new V3(0.86f * weight, 0.86f, 0.86f);
                int body = w.AddDynamic(w.Shapes.AddBox(V3.Zero, box * 0.5f, Q.Identity), new Pose(Q.Identity, start), 2 * weight, Filter.Default);
                w.MotionRef(body).GravityFactor = 0;
                int model = t.Add("box", i == 0 ? "amber" : "teal", box, "Crate");
                int band = t.Add("box", "dark", new(0.12f, 0.88f, 0.88f), "Strap");
                int cable = t.Add("link", "white", new(0.05f), "Suspension");
                t.Link(cable, start + V3.Up * 0.43f, new(start.x, 5.45f, 0));
                t.Add("box", "slate", new(0.45f, 0.16f, 0.38f), "Clamp", new(start.x, 5.45f, 0));
                loads[i] = (body, model, band, cable, DropTick(i == 0 ? hint.Y : delay));
            }
            float peak = 0, late = 0;
            bool supported = true;
            for (int tick = 0; tick <= 228; tick++)
            {
                if (tick > 0) w.Step();
                var pose = w.BodyRef(beam).Pose;
                var direction = pose.Rotate(V3.Right);
                float angle = M.Atan2(direction.y, direction.x) / M.DegToRad;
                peak = MathF.Max(peak, MathF.Abs(angle));
                if (tick >= 198) late = MathF.Max(late, MathF.Abs(angle));
                foreach (var load in loads)
                {
                    if (tick == load.Release)
                    {
                        w.Wake(load.Body);
                        w.MotionRef(load.Body).GravityFactor = 1;
                        t.Hide(load.Cable);
                    }
                    var p = w.BodyRef(load.Body).Pose;
                    if (tick >= 198)
                    {
                        var local = pose.Inverse().Apply(p.pos);
                        supported &= MathF.Abs(local.y - 0.54f) < 0.1f && MathF.Abs(local.x) < 4.2f;
                    }
                    if (tick % 2 != 0) continue;
                    t.Set(load.Model, p);
                    t.Set(load.Band, p);
                }
                if (tick % 2 != 0) continue;
                t.Set(plank, pose);
                for (int i = -8; i <= 8; i++) t.Set(marks + i + 8, pose.Apply(new V3(i * 0.5f, 0.115f, 0.54f)), pose.rot);
                t.Capture(tick < loads[0].Release && tick < loads[1].Release ? "Suspended" :
                    tick < loads[0].Release ? "Teal released first" : tick < loads[1].Release ? "Amber released first" :
                    peak > limit ? "Tilt limit exceeded" : tick < 198 ? "Balancing" : "Final half second", angle, peak, limit);
            }
            bool won = peak <= limit && late <= 3 && supported;
            int mismatch = loads[1].Release - loads[0].Release;
            string feedback = won ? $"Balanced with {peak:F1}° peak tilt." :
                Math.Abs(mismatch) > 4 ? mismatch > 0 ? "Release teal earlier." : "Release teal later." :
                arm > hint.X ? "Move the teal crate closer to the pivot." : "Move the teal crate farther from the pivot.";
            t.Result = $"Stay within {limit:F1}° and finish within 3°. Peak tilt was {peak:F1}° and the final half second reached {late:F1}°.";
            return new(t, won, feedback);
        }
        finally { w.Dispose(); }
    }

    static float Lane(int x) => (x - 50) * 0.06f;

    static (int X, int Y) BowlHint(int level)
    {
        int lane = 14 + level * 13 % 73;
        float target = (level * 47 % 53 - 26) * 0.065f;
        return (lane, 50 + (int)MathF.Round((target - Lane(lane)) / 0.096f));
    }

    static V3 Heading(int aim) => new((aim - 50) * 0.012f, 0, -1);

    static Round Bowl(int level, int lane, int aim)
    {
        var hint = BowlHint(level);
        var line = Heading(hint.Y);
        var across = M.Normalize(new V3(1, 0, line.x));
        var origin = new V3(Lane(hint.X), 0, 4.35f);
        var target = origin + line * 7.5f;
        int side = level % 2 == 0 ? 1 : -1;
        float margin = 0.96f - level * 0.0014f;
        var guard = origin + line * (2f + (level * 17 % 29) * 0.055f) + across * (side * margin);
        var t = new Take($"Lane {level}", new(0, 0.2f, 0.1f), new(0.5f, 15, 10), 30,
            "Pins down", "Guard drift (m)", "Roll (m/s)");
        var w = World.Create(16);
        try
        {
            Block(ref w, t, new(0, -0.1f, -0.5f), new(9.2f, 0.2f, 12.6f), "ground", "Lane");
            for (int i = -1; i <= 1; i += 2)
                Block(ref w, t, new(i * 4.5f, 0.8f, -0.5f), new(0.2f, 1.6f, 12.6f), "slate", "Rail");
            Block(ref w, t, new(0, 1.3f, -6.7f), new(9.2f, 2.6f, 0.2f), "dark", "Backstop");
            for (int i = -3; i <= 3; i++)
                t.Add("box", "slate", new(0.025f, 0.012f, 12), "Lane mark", new(i, 0.006f, -0.5f));
            t.Add("box", "white", new(8.8f, 0.015f, 0.085f), "Start line", new(0, 0.008f, 3.7f));
            t.Add("ring", "amber", new(0.88f, 0.05f, 0.88f), "Guard ring", guard + V3.Up * 0.03f);
            const float radius = 0.43f;
            var start = new V3(Lane(lane), radius, 4.35f);
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, radius), new Pose(Q.Identity, start), 18, Filter.Default);
            int model = t.Add("ball", "teal", new(radius * 2), "Ball");
            int stripe = t.Add("ring", "white", new(2 * radius, 0.035f, 2 * radius), "Spin stripe");
            int arrow = t.Add("link", "teal", new(0.075f), "Aim");
            var direction = M.Normalize(Heading(aim));
            t.Link(arrow, start, start + direction * 1.8f);
            var pins = new (int Body, int Model, int Band, bool Fallen)[4];
            int shape = w.Shapes.AddCapsule(V3.Down * 0.52f, V3.Up * 0.52f, 0.16f);
            V3[] bases = [guard, target + across * 0.32f, target - across * 0.32f, target + line * 0.85f];
            for (int i = 0; i < pins.Length; i++)
            {
                int body = w.AddDynamic(shape, new Pose(Q.Identity, bases[i] + V3.Up * 0.68f), 0.65f, Filter.Default);
                w.MotionRef(body).LinearDamping = 1f;
                pins[i] = (body, t.Add("capsule", i == 0 ? "amber" : "coral", new(0.32f, 1.36f, 0.32f), "Pin"),
                    t.Add("cylinder", "white", new(0.34f, 0.13f, 0.34f), "Band"), false);
            }
            int knocked = 0;
            bool safe = true;
            float drift = 0;
            for (int tick = 0; tick <= 180; tick++)
            {
                if (tick == 14)
                {
                    var speed = direction * 8f;
                    w.MotionRef(ball).Linear = speed;
                    w.MotionRef(ball).Angular = M.Cross(V3.Up, speed) / radius;
                    t.Hide(arrow);
                }
                if (tick > 0) w.Step();
                for (int i = 0; i < pins.Length; i++)
                {
                    var pose = w.BodyRef(pins[i].Body).Pose;
                    float up = pose.Rotate(V3.Up).y;
                    if (i == 0)
                    {
                        drift = M.Distance(pose.pos, guard + V3.Up * 0.68f);
                        safe &= drift <= 0.26f && up > 0.9f;
                    }
                    else if (up < 0.6f && !pins[i].Fallen)
                    {
                        pins[i].Fallen = true;
                        knocked++;
                    }
                    if (tick % 2 != 0) continue;
                    t.Set(pins[i].Model, pose);
                    t.Set(pins[i].Band, pose.Apply(V3.Up * 0.35f), pose.rot);
                }
                if (tick % 2 != 0) continue;
                var ballPose = w.BodyRef(ball).Pose;
                t.Set(model, ballPose);
                t.Set(stripe, ballPose);
                t.Capture(!safe ? "Amber pin disturbed" : knocked == 3 ? "All three down" :
                    tick < 14 ? "Line up the roll" : "Rolling", knocked,
                    drift, M.Length(w.MotionRef(ball).Linear));
            }
            bool won = knocked == 3 && safe;
            string feedback = won ? "Clean strike. The amber pin stayed in its ring." : !safe ?
                side == 1 ? "Pass to the left of the amber pin." : "Pass to the right of the amber pin." :
                Lane(lane) + 7.5f * Heading(aim).x < target.x ? "Aim farther right." : "Aim farther left.";
            t.Result = $"{knocked} of 3 coral pins fell. The amber pin finished {drift:F2} m from its start.";
            return new(t, won, feedback);
        }
        finally { w.Dispose(); }
    }
}
