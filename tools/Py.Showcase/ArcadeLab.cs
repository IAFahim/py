namespace Py.Showcase;

internal static class ArcadeLab
{
    public static IEnumerable<Game> Build() =>
    [
        new("ice-house", "Ice house", "Stop the centre of the stone inside the white ring. Aim at 50 to slide straight. Higher friction needs a stronger push.",
            "Aim left to right", "Push strength", Curl, CurlHint),
        new("intercept", "Double intercept", "Tag both moving beacons with one pulse. Aim at 50 to fire straight ahead. Increase delay to fire later.",
            "Aim left to right", "Fire delay", Intercept, InterceptHint)
    ];

    static (int X, int Y) CurlHint(int level) => (14 + (level * 29 + 53) % 73, 31 + level * 19 % 62);
    static (int X, int Y) InterceptHint(int level) => (12 + level * 47 % 77, 19 + (level * 41 + 12) % 63);

    static V3 Slide(int x, int y)
    {
        float angle = (x - 50) * .011f;
        return new V3(M.Sin(angle), 0, -M.Cos(angle)) * (3.5f + y * .05f);
    }

    static Round Curl(int level, int x, int y)
    {
        var w = World.Create(8);
        try
        {
            var (aim, force) = CurlHint(level);
            var start = new V3(0, .32f, 5.4f);
            float friction = .31f + (level * 13 % 23) * .006f;
            w.Materials[0].Friction = friction;
            var floor = new V3(16, .3f, 16);
            w.AddStatic(w.Shapes.AddBox(V3.Zero, floor * .5f, Q.Identity), new Pose(Q.Identity, new V3(0, -.15f, 0)), Filter.Default);
            int stone = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, .32f), new Pose(Q.Identity, start), 1f, Filter.Default);
            w.MotionRef(stone).InvInertia = V3.Zero;
            w.MotionRef(stone).LinearDamping = 0;
            var radius = .69f - level * .0018f;
            var v = Slide(aim, force);
            var target = start + v * (M.Length(v) / (2 * friction * 9.81f));
            target.y = .026f;
            var take = new Take($"Sheet {level}", new V3(0, 0, 0), new V3(0, 17, 11), 30,
                "To centre · m", "Speed · m/s", "Friction");
            take.Add("box", "ground", floor, "Ice", new V3(0, -.15f, 0));
            for (int k = -4; k <= 4; k += 2)
                take.Add("box", "slate", new V3(15.6f, .012f, .028f), "Distance line", new V3(0, .006f, k));
            take.Add("ring", "blue", new V3(radius * 2 + .34f, .18f, radius * 2 + .34f), "House", target);
            take.Add("ring", "white", new V3(radius * 2, .055f, radius * 2), "Scoring line", target);
            take.Add("cylinder", "coral", new V3(.33f, .04f, .33f), "Button", target);
            int rock = take.Add("cylinder", "amber", new V3(.64f, .45f, .64f), "Stone");
            int handle = take.Add("box", "dark", new V3(.33f, .14f, .1f), "Handle");
            int arrow = take.Add("link", "amber", new V3(.08f), "Heading");
            var velocity = Slide(x, y);
            take.Link(arrow, start, start + velocity * .21f);
            float distance = 0;
            float speed = 0;
            for (int tick = 0; tick <= 204; tick++)
            {
                if (tick == 14)
                {
                    w.MotionRef(stone).Linear = velocity;
                    take.Hide(arrow);
                }
                if (tick % 2 == 0)
                {
                    var pos = w.Bodies[stone].Pose.pos;
                    take.Set(rock, pos - V3.Up * .095f);
                    take.Set(handle, pos + V3.Up * .19f);
                    pos.y = target.y;
                    distance = M.Distance(pos, target);
                    speed = M.Length(w.MotionRef(stone).Linear);
                    take.Capture(tick < 14 ? "Aim along the amber line" : speed < .02f ? "At rest" : "Sliding", distance, speed, friction);
                }
                w.Step();
            }
            bool won = distance <= radius && speed < .05f;
            take.Result = $"Centre offset {distance:0.00} m. The scoring radius is {radius:0.00} m.";
            return new Round(take, won, take.Result);
        }
        finally { w.Dispose(); }
    }

    static Round Intercept(int level, int aim, int delay)
    {
        var w = World.Create(8);
        try
        {
            var hint = InterceptHint(level);
            w.Gravity = V3.Zero;
            var start = new V3(0, .85f, 4.5f);
            var take = new Take($"Relay {level}", new V3(0, .7f, 0), new V3(0, 15, 9), 30,
                "Time · s", "Fire at · s", "Tags");
            take.Add("box", "ground", new V3(16, .4f, 12), "Field", new V3(0, -.2f, 0));
            int beacon = w.Shapes.AddSphere(V3.Zero, .35f);
            int pulse = w.Shapes.AddSphere(V3.Zero, .16f);
            int launch = 18 + delay;
            var velocity = new V3((aim - 50) * .093f, 0, -9);
            int beam = take.Add("link", "white", new V3(.045f), "Guide");
            take.Link(beam, start, start + velocity * .18f);
            take.Add("cylinder", "slate", new V3(1.1f, .6f, 1.1f), "Launcher", new V3(0, .3f, start.z));
            var tagged = new bool[2];
            int[] visuals = new int[2];
            int[] flags = new int[2];
            for (int i = 0; i < 2; i++)
            {
                float z = i == 0 ? 1.3f : -3.4f;
                float flight = (start.z - z) / 9;
                float speed = (i == 0 ? 1 : -1) * (1.85f + (level * (i + 5) % 31) * .033f);
                float centre = (hint.X - 50) * .093f * flight - speed * ((18 + hint.Y) / 60f + flight);
                int id = w.AddKinematic(beacon, new Pose(Q.Identity, new V3(centre, start.y, z)), new Filter(1u << i, 4));
                w.MotionRef(id).Linear = new V3(speed, 0, 0);
                take.Add("box", "slate", new V3(15.8f, .03f, .15f), "Track", new V3(0, .015f, z));
                visuals[i] = take.Add("ball", i == 0 ? "teal" : "violet", new V3(.7f), $"Beacon {i+1}");
                flags[i] = take.Add("ring", "lime", new V3(1.1f, .09f, 1.1f), "Hit confirmed");
                take.Hide(flags[i]);
            }
            int shot = w.AddDynamic(pulse, new Pose(Q.Identity, start), 1f, Filter.Zero);
            w.MotionRef(shot).LinearDamping = 0;
            int ball = take.Add("ball", "amber", new V3(.32f), "Pulse");
            int hits = 0;
            for (int tick = 0; tick <= launch + 68; tick++)
            {
                if (tick == launch)
                {
                    w.AddPush(new Push { Body = shot, VelocityChange = velocity });
                    take.Hide(beam);
                }
                var pose = w.Bodies[shot].Pose;
                for (int i = 0; i < 2; i++)
                {
                    var pos = w.Bodies[i].Pose.pos;
                    if (tick >= launch && !tagged[i])
                    {
                        var sweep = (velocity - w.MotionRef(i).Linear) * w.FixedDelta;
                        var cast = new CastInput(pulse, pose, sweep, new Filter(4, 1u << i), shot);
                        if (w.CastShape(cast, out var hit) && hit.Body == i)
                        {
                            tagged[i] = true;
                            hits++;
                        }
                    }
                    take.Set(visuals[i], pos);
                    if (tagged[i]) take.Set(flags[i], pos);
                }
                take.Set(ball, pose);
                if (tick % 2 == 0)
                    take.Capture(tick < launch ? "Waiting to fire" : hits == 2 ? "Both tagged" : "Pulse in flight", tick / 60f, launch / 60f, hits);
                w.Step();
            }
            take.Result = hits == 2 ? "Both beacons tagged with one pulse." :
                hits == 0 ? "Missed both. Watch where their paths cross your line of fire." :
                tagged[0] ? "Teal hit. Adjust the aim to reach violet." : "Violet hit. Adjust the delay to reach teal.";
            return new Round(take, hits == 2, take.Result);
        }
        finally { w.Dispose(); }
    }
}
