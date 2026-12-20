namespace Py.Showcase;

internal static class ArcadeField
{
    public static IEnumerable<Game> Build() =>
    [
        new("lunar-sling", "Lunar sling", "Pass teal, then amber. Launch faster for a wider orbit. At teal, a burn above 50 pushes outward and below 50 pulls inward.",
            "Launch speed", "Radial burn", Sling, SlingHint),
        new("tidal-locks", "Tidal locks", "Cross both locks without touching the walls. More ballast sinks the pod deeper. Purge later to start the climb farther right.",
            "Ballast", "Purge delay", Locks, LocksHint)
    ];

    static (int X, int Y) SlingHint(int level) => (38 + level * 17 % 37, 20 + level * 23 % 61);

    static float SpeedFactor(int launch) => 0.60f + launch * 0.0047f;
    static float Burn(int power) => (power - 50) * 0.093f;

    static Round Sling(int level, int launch, int power)
    {
        const float probe = 0.18f;
        var focus = V3.Up * 1.6f;
        var take = new Take($"Orbit {level}", focus, focus + new V3(0, 17.2f, 5.8f), 30, "Speed (m/s)", "Altitude (m)", "Gates");
        float planet = 0.96f + level * 19 % 23 * 0.008f;
        float radius = 4.65f + level * 13 % 27 * 0.02f;
        float circular = 6.5f + level * 11 % 27 * 0.035f;
        M.SinCos((level * 13 % 29 - 14) * 0.028f, out float sin, out float cos);
        var radial = new V3(cos, 0, sin);
        var tangent = new V3(-sin, 0, cos) * (level % 2 == 0 ? 1 : -1);
        var start = focus - radius * radial;
        var hint = SlingHint(level);
        float ratio = SpeedFactor(hint.X);
        float first = radius * ratio * ratio;
        float second = first / (2 - ratio * ratio - Burn(hint.Y) * ratio / circular);
        float width = M.Min(0.635f - level * 0.00125f, second - planet - 0.13f);
        var world = World.Create(16);
        var fields = VolumeSet.Create();
        try
        {
            world.Gravity = V3.Zero;
            fields.Gravity.Add(new GravityZone
            {
                Kind = GravityKind.Point, Center = focus, Radius = 15f, InnerRadius = planet, Filter = Filter.Default,
                Strength = radius * circular * circular / (planet * planet), Falloff = Falloff.InverseSquare
            });
            world.AddStatic(world.Shapes.AddSphere(V3.Zero, planet), new Pose(Q.Identity, focus), Filter.Default);
            int body = world.AddDynamic(world.Shapes.AddSphere(V3.Zero, probe), new Pose(Q.Identity, start), 1, Filter.Default);
            world.BodyRef(body).Flags |= BodyFlags.ReportContacts;
            world.MotionRef(body).Linear = tangent * (circular * SpeedFactor(launch));
            world.MotionRef(body).LinearDamping = 0;

            take.Add("ball", "violet", new V3(2 * planet), "Moon", focus);
            int band = take.Add("ring", "#dcc4ff", new V3(planet * 2.49f, 0.095f, planet * 2.49f), "Dust belt");
            take.Set(band, focus, M.AxisAngle(tangent, 0.85f));
            int outer = take.Add("ring", "#9165ce", new V3(planet * 2.74f, 0.04f, planet * 2.74f), "Outer belt");
            take.Set(outer, focus, M.AxisAngle(tangent, 0.85f));
            take.Add("ring", "#43627b", new V3(radius * 2, 0.028f, radius * 2), "Circular orbit", focus);
            for (int i = 0; i < 4; i++)
            {
                var n = M.Normalize(new V3(i % 2 == 0 ? -0.42f : 0.61f, 1f, i < 2 ? 0.56f : -0.35f));
                float diameter = planet * (0.15f + i * 0.075f);
                int crater = take.Add("cylinder", "#805acb", new V3(diameter, 0.08f, diameter), "Crater");
                take.Set(crater, focus + n * (planet - 0.028f), M.FromTo(V3.Up, n));
            }
            int gateA = OrbitGate(take, focus + tangent * first, tangent, width, "teal");
            int gateB = OrbitGate(take, focus + radial * second, radial, width, "amber");
            int arrow = take.Add("link", "white", new V3(0.06f), "Launch");
            take.Link(arrow, start, start + world.MotionRef(body).Linear * 0.25f);
            int orb = take.Add("ball", "white", new V3(2 * probe), "Probe");
            int panels = take.Add("box", "blue", new V3(0.78f, 0.08f, 0.18f), "Solar arrays");
            int thruster = take.Add("link", "coral", new V3(0.09f), "Thruster plume");
            take.Hide(thruster);
            int trail = Trail(take, 24);
            float previous = -radius, previousRange = 0;
            int gates = 0, burnAt = -20;
            string feedback = "";
            for (int tick = 0; tick <= 240; tick++)
            {
                var position = world.BodyRef(body).Pose.pos;
                var speed = world.MotionRef(body).Linear;
                var relative = position - focus;
                float a = M.Dot(relative, radial), b = M.Dot(relative, tangent);
                float plane = gates == 0 ? a : -b;
                float distance = gates == 0 ? b : a;
                if (world.Events.Length != 0) feedback = "Moon strike. Increase launch speed or burn outward.";
                else if (previous < 0 && plane >= 0)
                {
                    float crossing = previousRange + (distance - previousRange) * (-previous / (plane - previous));
                    float miss = crossing - (gates == 0 ? first : second);
                    if (MathF.Abs(miss) + probe > width)
                        feedback = gates == 0 ? miss < 0 ? "Too close to the moon at teal. Launch faster." : "Too wide at teal. Launch slower."
                            : miss < 0 ? "Too close to the moon at amber. Increase the radial burn." : "Too wide at amber. Reduce the radial burn.";
                    else if (++gates == 1)
                    {
                        burnAt = tick;
                        take.Set(gateA, focus + tangent * first);
                        world.AddPush(new Push { Body = body, VelocityChange = tangent * Burn(power) });
                        plane = -b;
                        distance = a;
                    }
                    else
                    {
                        take.Set(gateB, focus + radial * second);
                        feedback = "Both gates cleared in one flyby.";
                    }
                }
                else if (MathF.Abs(relative.x) > 7.3f || MathF.Abs(relative.z) > 5.7f || tick == 240)
                    feedback = gates == 0 ? "Missed teal. Lower launch speed." : "Missed amber. Reduce the radial burn.";
                previous = plane;
                previousRange = distance;
                if (tick == 12) take.Hide(arrow);
                if (tick % 10 == 0 && tick < 240) take.Set(trail + tick / 10, position);
                if (tick % 2 == 0 || feedback.Length > 0)
                {
                    take.Set(orb, position);
                    take.Set(panels, position, M.LookRotation(M.NormalizeSafe(speed, tangent), V3.Up));
                    if (tick - burnAt < 9 && power != 50)
                        take.Link(thruster, position, position - tangent * (MathF.CopySign(0.28f, Burn(power)) + Burn(power) * 0.18f));
                    else take.Hide(thruster);
                    take.Capture(feedback.Length > 0 ? feedback : gates == 0 ? "Approach teal" : tick - burnAt < 9 ? "Orbit correction" : "Approach amber",
                        M.Length(speed), M.Length(relative) - planet, gates);
                    if (feedback.Length > 0) break;
                }
                fields.Apply(ref world);
                world.Step();
            }
            take.Result = feedback;
            return new Round(take, gates == 2, feedback);
        }
        finally
        {
            fields.Dispose();
            world.Dispose();
        }
    }

    static int OrbitGate(Take take, V3 center, V3 axis, float half, string color)
    {
        for (int side = -1; side <= 1; side += 2)
        {
            var end = center + axis * (side * (half + 0.1f));
            take.Add("cylinder", color, new V3(0.2f, 0.8f, 0.2f), "Gate post", end);
            take.Add("ball", color, new V3(0.31f), "Navigation light", end + V3.Up * 0.4f);
        }
        take.Link(take.Add("link", color, new V3(0.045f), "Gate line"), center - axis * half, center + axis * half);
        int signal = take.Add("ring", "lime", new V3(0.93f, 0.1f, 0.93f), "Cleared");
        take.Hide(signal);
        return signal;
    }

    static int Trail(Take take, int count)
    {
        int first = take.Shapes.Count;
        for (int i = 0; i < count; i++) take.Hide(take.Add("ball", "white", new V3(0.09f), "Path"));
        return first;
    }

    static (int X, int Y) LocksHint(int level) => (24 + level * 19 % 55, 34 + level * 13 % 31);
    static float Density(int ballast) => 1.12f + 0.0175f * ballast;
    static int Release(int delay) => 34 + delay;

    static Round Locks(int level, int ballast, int delay)
    {
        const float radius = 0.22f, surface = 4.9f;
        var take = new Take($"Channel {level}", new V3(0, 2.8f, 0), new V3(1.6f, 5.2f, 13), 30,
            "Depth (m)", "Mass (kg)", "Locks");
        var hint = LocksHint(level);
        float flow = 3.45f + level * 17 % 21 * 0.028f;
        float gap = 0.72f - level * 0.00116f;
        var start = new V3(-5.15f, 4.22f, 0);
        var fields = VolumeSet.Create();
        var world = World.Create(16);
        try
        {
            fields.Water.Add(new WaterVolume
            {
                Region = new Aabb(new V3(-8, -1, -2), new V3(8, 6, 2)), Up = V3.Up, Surface = surface,
                Density = 1000f, LinearDrag = 2.4f + level * 23 % 29 * 0.02f, AngularDrag = 2,
                Current = V3.Right * flow, Filter = Filter.Default
            });
            int shape = world.Shapes.AddSphere(V3.Zero, radius);
            float mass = 1000f * world.Shapes[shape].Mass.Volume;
            int pod = world.AddDynamic(shape, new Pose(Q.Identity, start), mass * Density(hint.X), Filter.Default);
            world.MotionRef(pod).Linear = V3.Right * flow;
            world.MotionRef(pod).LinearDamping = 0;
            int drop = Release(hint.Y);
            var centers = new V3[2];
            for (int t = 0; t <= drop + 45; t++)
            {
                if (t == drop - 15) centers[0] = world.BodyRef(pod).Pose.pos;
                if (t == drop) world.SetMass(pod, mass * 0.54f);
                fields.Apply(ref world);
                world.Step();
            }
            centers[1] = world.BodyRef(pod).Pose.pos;
            world.Remove(pod);
            pod = world.AddDynamic(shape, new Pose(Q.Identity, start), mass * Density(ballast), Filter.Default);
            world.MotionRef(pod).Linear = V3.Right * flow;
            world.MotionRef(pod).LinearDamping = 0;
            world.BodyRef(pod).Flags |= BodyFlags.ReportContacts;
            take.Add("box", "#12406a", new V3(12.6f, surface, 0.12f), "Deep water", new V3(0, surface / 2, -1.6f));
            take.Add("box", "#0d304f", new V3(12.6f, 1.05f, 0.1f), "Riverbed", new V3(0, 0.525f, -1.49f));
            take.Add("box", "#1a6992", new V3(12.6f, 0.64f, 0.1f), "Shallows", new V3(0, surface - 0.32f, -1.49f));
            take.Add("box", "glass", new V3(12.6f, 0.07f, 3.1f), "Waterline", new V3(0, surface, 0));
            take.Add("box", "#68cdee", new V3(12.6f, 0.07f, 0.08f), "Surface", new V3(0, surface, -1.5f));
            Wall(ref world, take, new V3(0, -0.18f, 0), new V3(12.6f, 0.36f, 3.2f), "ground");
            for (int i = 0; i < 3; i++)
            {
                var arrow = new V3(-5.46f + i * 0.39f, 2.42f, -1.4f);
                take.Link(take.Add("link", "glass", new V3(0.08f), "Current"), arrow - new V3(0.22f, 0.25f, 0), arrow);
                take.Link(take.Add("link", "glass", new V3(0.08f), "Current"), arrow + new V3(-0.22f, 0.25f, 0), arrow);
            }
            for (int i = 0; i < 7; i++)
            {
                float height = 0.35f + level * (i + 7) % 17 * 0.032f;
                var stem = new V3((i % 2 == 0 ? -1 : 1) * (5.6f - 0.16f * i), 0, -0.68f);
                take.Link(take.Add("link", i % 2 == 0 ? "#278b81" : "#20967c", new V3(0.1f), "Kelp"), stem, stem + new V3(height * 0.35f, height, 0));
            }
            int[] checks = new int[2];
            for (int i = 0; i < 2; i++)
            {
                var c = centers[i];
                float bottom = c.y - gap, top = c.y + gap;
                Wall(ref world, take, new V3(c.x, bottom / 2, 0), new V3(0.14f, bottom, 1.4f), "dark");
                Wall(ref world, take, new V3(c.x, (top + 5.7f) / 2, 0), new V3(0.14f, 5.7f - top, 1.4f), "dark");
                foreach (int sign in new[] { -1, 1 })
                    take.Add("box", i == 0 ? "teal" : "amber", new V3(0.21f, 0.11f, 1.44f), "Lock edge", c + V3.Up * (sign * (gap + 0.055f)));
                checks[i] = take.Add("ball", "lime", new V3(0.2f), "Lock light", new V3(c.x, 5.8f, 0));
                take.Hide(checks[i]);
            }
            int shell = take.Add("ball", "amber", new V3(radius * 2), "Research pod");
            int port = take.Add("ball", "white", new V3(0.18f), "Porthole");
            int tank = take.Add("cylinder", "slate", new V3(0.32f, 0.11f, 0.32f), "Ballast tank");
            int trail = Trail(take, 20);
            int cleared = 0, purge = Release(delay);
            string result = "";
            for (int tick = 0; tick <= 200; tick++)
            {
                if (tick == purge) world.SetMass(pod, mass * 0.54f);
                var p = world.BodyRef(pod).Pose.pos;
                if (world.Events.Length > 0)
                {
                    bool high = p.y > centers[cleared].y;
                    result = cleared == 0 ? high ? "Above teal. Add ballast or purge later." : "Below teal. Reduce ballast."
                        : high ? "Above amber. Purge later." : "Below amber. Purge earlier.";
                }
                else if (cleared < 2 && p.x >= centers[cleared].x + radius + 0.08f)
                {
                    take.Set(checks[cleared], new V3(centers[cleared].x, 5.8f, 0));
                    if (++cleared == 2) result = "Both locks clear. The pod is through.";
                }
                if (tick == 200 && result.Length == 0) result = "Out of time. Adjust ballast to clear both locks.";
                if (tick % 10 == 0 && tick < 200) take.Set(trail + tick / 10, p);
                if (tick % 2 == 0 || result.Length > 0)
                {
                    take.Set(shell, p);
                    take.Set(port, p + V3.Forward * 0.18f);
                    if (tick < purge) take.Set(tank, p - V3.Up * 0.17f);
                    else take.Hide(tank);
                    take.Capture(result.Length > 0 ? result : tick < purge ? "Diving with ballast" : "Ballast purged",
                        surface - p.y, 1 / world.MotionRef(pod).InvMass, cleared);
                    if (result.Length > 0) break;
                }
                fields.Apply(ref world);
                world.Step();
            }
            take.Result = result;
            return new Round(take, cleared == 2, result);
        }
        finally
        {
            fields.Dispose();
            world.Dispose();
        }
    }

    static void Wall(ref World world, Take take, V3 position, V3 size, string color)
    {
        int shape = world.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        world.AddStatic(shape, new Pose(Q.Identity, position), Filter.Default);
        take.Add("box", color, size, "Lock wall", position);
    }
}
