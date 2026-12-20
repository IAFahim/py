namespace Py.Showcase;

internal static class ArcadeAim
{
    public static IEnumerable<Game> Build() =>
    [
        new("crosswind", "Crosswind Court", "Shoot cleanly through the hoop from above. Avoid the rim and board as the wind and hoop speed change.", "Angle", "Power", Court, CourtHint),
        new("one-bank", "One Bank", "Bounce off the teal cushion exactly once. Finish with the whole ball inside the ring.", "Angle", "Power", Bank, BankHint)
    ];

    static (int X, int Y) CourtHint(int level) => (32 + level * 13 % 41, 40 + level * 23 % 43);

    static V3 Throw(int angle, int power)
    {
        M.SinCos((30 + angle * 0.55f) * M.DegToRad, out float sin, out float cos);
        return new V3(cos, sin, 0) * (5.3f + power * 0.074f);
    }

    static Round Court(int level, int angle, int power)
    {
        const float gravity = 9.81f, launch = 1.25f, ballRadius = 0.225f, tube = 0.055f;
        float wind = level <= 50 ? 0 : (level * 37 % 31 - 15) * (level <= 150 ? 0.06f : 0.10f);
        float drift = level <= 100 ? 0 : (level % 2 == 0 ? -1 : 1) * (0.36f + level * 7 % 13 * 0.04f);
        float height = 1.72f + level * 29 % 53 * 0.022f;
        var hint = CourtHint(level);
        var shot = Throw(hint.X, hint.Y);
        float flight = (shot.y + MathF.Sqrt(shot.y * shot.y - 2 * gravity * (height - launch))) / gravity;
        float slope = (shot.x + wind * flight - drift) / (gravity * flight - shot.y);
        float clearance = (ballRadius + tube) * MathF.Sqrt(1f + slope * slope);
        float radius = M.Max(0.93f - (level - 1) * 0.0014f, clearance + 0.1f);
        float range = flight * (shot.x + wind * flight * 0.5f);
        var start = new V3(-range * 0.5f, launch, 0);
        var target = new V3(range * 0.5f - drift * flight, height, 0);
        var launchSpeed = Throw(angle, power);
        float focus = M.Max(3.25f, (launch + launchSpeed.y * launchSpeed.y / (2 * gravity)) * 0.5f);
        float camera = M.Max(12.3f, M.Max(focus * 3.3f, (range + 6.4f) * 1.04f));
        var film = new Take($"Court {level}", new V3(0, focus, 0), new V3(0.6f, focus + 3.8f, camera), 30, "Height (m)", "Wind (m/s²)", "Rim (m/s)");
        var world = World.Create(16);
        try
        {
            world.Gravity = new V3(wind, -gravity, 0);
            int floor = Box(ref world, film, "Court", "ground", new V3(0, -0.15f, 0), new V3(range + 6, 0.3f, 4.6f));
            film.Add("ring", "white", new V3(1.7f, 0.045f, 1.7f), "Throw line", new V3(start.x, 0.03f, 0));
            film.Add("box", "teal", new V3(0.08f, 0.03f, 4.55f), "Midcourt", new V3(0, 0.02f, 0));
            if (wind != 0) WindArrow(film, start.x, wind);
            var velocity = new V3(drift, 0, 0);
            int edge = world.Shapes.AddSphere(V3.Zero, tube);
            int left = world.AddKinematic(edge, new Pose(Q.Identity, target - V3.Right * radius), Filter.Default);
            int right = world.AddKinematic(edge, new Pose(Q.Identity, target + V3.Right * radius), Filter.Default);
            world.MotionRef(left).Linear = velocity;
            world.MotionRef(right).Linear = velocity;
            int rim = film.Add("ring", "coral", new V3(2 * radius, 2 * tube, 2 * radius), "Rim");
            var panel = new V3(0.12f, 1.65f, 2.45f);
            int board = world.AddKinematic(world.Shapes.AddBox(V3.Zero, panel * 0.5f, Q.Identity),
                new Pose(Q.Identity, target + new V3(radius + 0.22f, 0.54f, 0)), Filter.Default);
            world.MotionRef(board).Linear = velocity;
            int back = film.Add("box", "white", panel, "Backboard");
            int post = film.Add("box", "teal", new V3(0.16f, height, 0.16f), "Hoop support");
            int net = film.Add("ring", "white", new V3(radius * 1.35f, 0.035f, radius * 1.35f), "Net");
            int cords = film.Shapes.Count;
            V3[] directions = [V3.Left, V3.Right, V3.Forward, V3.Back];
            foreach (var _ in directions) film.Add("link", "white", new V3(0.025f), "Net");
            int ball = Ball(ref world, start, ballRadius, launchSpeed, 0f);
            int orange = film.Add("ball", "amber", new V3(2 * ballRadius), "Basketball");
            int trail = film.Shapes.Count;
            for (int i = 0; i < 12; i++)
            {
                int id = film.Add("ball", "white", new V3(0.065f), "Flight path");
                film.Hide(id);
            }

            bool won = false, touched = false, underside = false;
            int end = 180;
            float? miss = null;
            string phase = "Release";
            for (int tick = 0; tick <= end; tick++)
            {
                var from = world.BodyRef(ball).Pose.pos;
                float previousX = world.BodyRef(left).Pose.pos.x + radius;
                if (tick > 0) world.Step();
                var pose = world.BodyRef(ball).Pose;
                var center = world.BodyRef(left).Pose.pos + V3.Right * radius;
                if ((from.y > height) != (pose.pos.y > height))
                {
                    float t = (from.y - height) / (from.y - pose.pos.y);
                    float offset = from.x - previousX + t * (pose.pos.x - from.x - (center.x - previousX));
                    if (from.y <= height) underside = MathF.Abs(offset) < radius;
                    else miss = offset;
                }
                for (int i = 0; i < world.Events.Length; i++)
                {
                    var hit = world.Events[i];
                    if (hit.Impulse <= 0) continue;
                    if (hit.BodyA == floor || hit.BodyB == floor) end = Math.Min(end, tick + 24);
                    else if (!won) touched = true;
                }
                if (!touched && !underside && miss.HasValue && pose.pos.y < height - ballRadius - tube)
                    won = MathF.Abs(miss.Value) <= radius - tube - ballRadius;
                if (tick > 0) phase = won ? "Clean basket" : touched ? "Rim or backboard" : end < 180 ? "On the floor" : world.MotionRef(ball).Linear.y > 0 ? "Rising" : "Descending";
                if (tick % 10 == 0 && tick < 120) film.Set(trail + tick / 10, pose.pos);
                if (tick % 2 == 0)
                {
                    film.Set(orange, pose);
                    film.Set(rim, center);
                    film.Set(back, world.BodyRef(board).Pose);
                    film.Set(post, new V3(center.x + radius + 0.22f, height * 0.5f, 0));
                    var bottom = center - V3.Up * 0.56f;
                    film.Set(net, bottom);
                    for (int i = 0; i < directions.Length; i++)
                        film.Link(cords + i, center + directions[i] * radius, bottom + directions[i] * (radius * 0.675f));
                    film.Capture(phase, pose.pos.y, wind, drift);
                    if (MathF.Abs(pose.pos.x) > range * 0.5f + 2.7f) break;
                }
            }

            string feedback = won ? "Clean basket!"
                : underside ? "Came up through the hoop. Increase the angle."
                : touched ? "Rim or board contact. Try a steeper arc."
                : !miss.HasValue ? "Too low. Increase the angle or power."
                : miss < 0 ? $"Short by {-miss:F2} m at rim height. Add power."
                : $"Long by {miss:F2} m at rim height. Ease off the power.";
            film.Result = feedback;
            return new Round(film, won, feedback);
        }
        finally
        {
            world.Dispose();
        }
    }

    static void WindArrow(Take film, float x, float wind)
    {
        float sign = wind > 0 ? 1 : -1;
        var mid = new V3(x, 5.9f, -1.1f);
        var tip = mid + V3.Right * (0.5f * sign + 0.4f * wind);
        var tail = mid - (tip - mid);
        film.Link(film.Add("link", "blue", new V3(0.08f), "Wind"), tail, tip);
        foreach (int y in new[] { -1, 1 })
            film.Link(film.Add("link", "blue", new V3(0.08f), "Wind"), tip, tip + new V3(-0.28f * sign, 0.22f * y, 0));
    }

    static (int X, int Y) BankHint(int level) => (17 + level * 29 % 67, 24 + level * 17 % 59);

    static V3 Stroke(int angle, int power, int side)
    {
        M.SinCos((14f + 0.46f * angle) * M.DegToRad, out float sin, out float cos);
        return new V3(cos, 0, side * sin) * (9.8f + power * 0.0825f);
    }

    static float Travel(float drag, int ticks)
    {
        float factor = 1 - drag / 60;
        float velocity = 1, distance = 0;
        for (int i = 0; i < ticks; i++)
        {
            velocity *= factor;
            distance += velocity / 60;
        }
        return distance;
    }

    static Round Bank(int level, int angle, int power)
    {
        const float radius = 0.22f, rail = 3f, edge = rail - radius;
        int side = level % 2 == 0 ? 1 : -1;
        float bounce = level <= 50 ? 1f : 0.72f + level * 11 % 15 * 0.02f;
        float drag = level <= 100 ? 1.7f : 1.62f + level * 7 % 13 * 0.03f;
        float goal = 0.95f - (level - 1) * 0.002f;
        var hint = BankHint(level);
        var path = Stroke(hint.X, hint.Y, side) * Travel(drag, 180);
        float split = 0.36f + level * 13 % 29 * 0.01f;
        var start = new V3(-4.9f, radius, side * edge - path.z * split);
        var target = new V3(start.x + path.x, radius, side * edge - path.z * (1 - split) * bounce);
        var film = new Take($"Table {level}", V3.Zero, new V3(0, 12.8f, 3.6f), 30, "Speed (m/s)", "Banks", "To center (m)");
        var world = World.Create(16);
        try
        {
            world.Gravity = V3.Zero;
            var rubber = Material.Default;
            rubber.Friction = 0;
            rubber.Restitution = bounce;
            world.Materials[0] = rubber;
            film.Add("box", "#145255", new V3(11.64f, 0.4f, 6.64f), "Felt", new V3(0, -0.2f, 0));
            int cushion = Box(ref world, film, "Bank here", "teal", new V3(0, 0.22f, side * 3.16f), new V3(11, 0.44f, 0.32f));
            Box(ref world, film, "Opposite rail", "dark", new V3(0, 0.22f, -side * 3.16f), new V3(11, 0.44f, 0.32f));
            for (int sign = -1; sign <= 1; sign += 2)
            {
                Box(ref world, film, "End rail", "dark", new V3(sign * 5.66f, 0.22f, 0), new V3(0.32f, 0.44f, 6.64f));
                for (int i = -3; i <= 3; i++)
                    film.Add("box", "white", new V3(0.055f, 0.012f, 0.14f), "Sight", new V3(1.375f * i, 0.45f, sign * 3.16f));
            }
            film.Add("ring", "amber", new V3(2 * goal, 0.065f, 2 * goal), "Target", new V3(target.x, 0.04f, target.z));
            film.Add("cylinder", "amber", new V3(0.12f, 0.02f, 0.12f), "Center", new V3(target.x, 0.02f, target.z));
            int ball = Ball(ref world, start, radius, Stroke(angle, power, side), drag);
            int cue = film.Add("ball", "white", new V3(2 * radius), "Cue ball");
            int aim = film.Add("link", "white", new V3(0.035f), "Incoming path");
            int outPath = film.Add("link", "teal", new V3(0.035f), "Outgoing path");
            film.Hide(aim);
            film.Hide(outPath);

            int banks = 0;
            bool marked = false;
            V3 pivot = default;
            float error = 0;
            for (int tick = 0; tick <= 180; tick++)
            {
                if (tick > 0) world.Step();
                var pose = world.BodyRef(ball).Pose;
                for (int i = 0; i < world.Events.Length; i++)
                {
                    var hit = world.Events[i];
                    if (hit.Kind != ContactKind.Enter) continue;
                    if (++banks == 1)
                    {
                        marked = hit.BodyA == cushion || hit.BodyB == cushion;
                        pivot = pose.pos;
                        film.Link(aim, start, pivot);
                    }
                    else if (banks == 2) film.Link(outPath, pivot, pose.pos);
                }
                if (tick % 2 != 0) continue;
                if (banks == 0 && tick > 0) film.Link(aim, start, pose.pos);
                if (banks == 1 && !pivot.Equals(pose.pos)) film.Link(outPath, pivot, pose.pos);
                film.Set(cue, pose);
                error = M.Length(pose.pos - target);
                film.Capture(banks == 0 ? "Approach" : banks > 1 ? "Extra cushion" : !marked ? "Wrong cushion" : "Banked", M.Length(world.MotionRef(ball).Linear), banks, error);
            }
            bool won = banks == 1 && marked && error + radius <= goal;
            var delta = world.BodyRef(ball).Pose.pos - target;
            string feedback = won ? $"One bank, {error:F2} m from center."
                : banks == 0 ? "Reach the teal cushion. Increase power or angle."
                : banks > 1 ? "Too many cushions. Reduce power."
                : !marked ? "Hit the teal cushion first. Increase the angle."
                : MathF.Abs(delta.x) > MathF.Abs(delta.z) ? (delta.x < 0 ? "Short of the ring. Add power." : "Past the ring. Reduce power.")
                : delta.z * side > 0 ? "Too close to the teal rail. Increase the angle." : "Wide of the rail. Reduce the angle.";
            film.Result = feedback;
            return new Round(film, won, feedback);
        }
        finally
        {
            world.Dispose();
        }
    }

    static int Box(ref World world, Take film, string name, string color, V3 center, V3 size)
    {
        film.Add("box", color, size, name, center);
        int shape = world.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        return world.AddStatic(shape, new Pose(Q.Identity, center), Filter.Default);
    }

    static int Ball(ref World world, V3 center, float radius, V3 launch, float drag)
    {
        int shape = world.Shapes.AddSphere(V3.Zero, radius);
        int ball = world.AddDynamic(shape, new Pose(Q.Identity, center), 1, Filter.Default);
        world.BodyRef(ball).Flags |= BodyFlags.ReportContacts;
        world.MotionRef(ball).Linear = launch;
        world.MotionRef(ball).LinearDamping = drag;
        return ball;
    }
}
