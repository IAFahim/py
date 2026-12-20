namespace Py.Showcase;

internal static partial class Dynamics
{
    public static IEnumerable<Stage> Build() =>
    [
        new("sweeper", "Constraints", "Motor sweeper",
            "A powered hinge drives a paddle through twelve loose blocks.",
            "Target speed", "Try the fast motor, then scrub to first contact and watch how the angular speed recovers under load.",
            ["Joint.Hinge", "Joint.MotorSpeed", "Joint.MaxMotorTorque"], [Sweeper(1), Sweeper(4)]),
        new("wind-tunnel", "Constraints", "Wind tunnel",
            "A gust lifts a sheet pinned only at its upper corners.",
            "Gust speed", "Compare the free edge at two seconds. Reduce the gust or increase the sheet mass for less lift.",
            ["Cloth.Sheet", "Cloth.Pin", "Cloth.Step"], [Sail(3), Sail(12)]),
        new("safety-net", "Constraints", "Safety net",
            "A falling crate deflects a net suspended from four corner pins.",
            "Contact response", "Turn on two-way coupling to let the net catch the crate. One-way contact lets the crate push through.",
            ["ClothFlags.Couple", "Cloth.Sheet", "Cloth.ApplyPushes"], [Net(true), Net(false)]),
        new("swing", "Constraints", "Wrecking pendulum",
            "A hanging load swings toward a tower of loose blocks.",
            "Launch speed", "Choose the smallest push that reaches the tower. The load pulls back on its rope each tick.",
            ["Cloth.Rope", "Cloth.Attach", "Cloth.ApplyPushes"], [Swing(5), Swing(1)]),
        new("tumble", "Interactions", "Stair tumble",
            "Twelve rigid bodies form a jointed stunt dummy that lands on a flight of steps.",
            "Forward speed", "Scrub the first landing. Increase forward speed to clear more steps before the legs touch down.",
            ["Ragdoll.Humanoid", "Ragdoll.BindPose", "Ragdoll.Create", "Joint.ConeTwist"], [Tumble(1), Tumble(4)]),
        new("masonry", "Interactions", "Breakable masonry",
            "A ball strikes a wall whose blocks separate when the accumulated damage reaches 300 N·s.",
            "Ball mass", "Keep the launch speed fixed and increase mass. The wall absorbs 30 N·s from each tick of impacts.",
            ["Fracture.Bricks", "DestructibleDesc.Default", "Destructibles.Update"], [Masonry(90), Masonry(8)]),
        new("buoyancy", "Interactions", "Float or sink",
            "Three equally sized crates enter a tank with a gentle current.",
            "Crate density", "Change the amber crate's density. The reference crates stay at 300 and 1,600 kg/m³ in water at 1,000 kg/m³.",
            ["WaterVolume", "VolumeSet.Apply", "WaterVolume.Current"], [Tank(600), Tank(1300)]),
        new("thin-wall", "Interactions", "Thin wall",
            "Six spinning shots launch at 120 m/s. Playback shows every physics tick at one third speed.",
            "Collision mode", "With standard collision, a shot can cross the entire wall between ticks. Enable continuous detection for fast bodies.",
            ["World.SetBullet", "World.Step"], [Shots(true), Shots(false)])
    ];

    static void Solid(ref World world, Take take, V3 size, V3 position, string color, string name)
    {
        int shape = world.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        world.AddStatic(shape, new Pose(Q.Identity, position), Filter.Default);
        take.Add("box", color, size, name, position);
    }

    static void Floor(ref World world, Take take, float width, float depth)
        => Solid(ref world, take, new(width, 0.2f, depth), new(0f, -0.1f, 0f), "ground", "Floor");

    static Take Sweeper(int speed)
    {
        var t = new Take($"{speed} rad/s", new(0, 0.4f, 0), new(3, 12, 10), 30, "Speed (rad/s)", "Turns", "Outside ring");
        var w = World.Create(32);
        try
        {
            Floor(ref w, t, 9.6f, 9.6f);
            foreach (int side in new[] { -1, 1 })
            {
                Solid(ref w, t, new(9.6f, 0.8f, 0.2f), new(0, 0.4f, side * 4.7f), "slate", "Rail");
                Solid(ref w, t, new(0.2f, 0.8f, 9.2f), new(side * 4.7f, 0.4f, 0), "slate", "Rail");
            }
            t.Add("ring", "teal", new(5.2f, 0.04f, 5.2f), "Sweep radius", new(0, 0.016f, 0));
            var pivot = new V3(0, 0.36f, 0);
            var size = new V3(5.2f, 0.44f, 0.24f);
            int arm = w.AddDynamic(w.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity), new Pose(Q.Identity, pivot), 3, Filter.Default);
            var axis = M.AxisAngle(V3.Forward, M.HalfPi);
            var hinge = Joint.Hinge(arm, new Pose(axis, V3.Zero), Joint.World, new Pose(axis, pivot));
            hinge.EnableMotor = 1;
            hinge.MotorSpeed = speed;
            hinge.MaxMotorTorque = 250;
            w.AddJoint(hinge);
            int paddle = t.Add("box", "amber", size, "Paddle");
            t.Add("cylinder", "dark", new(0.8f, 0.75f, 0.8f), "Hub", pivot);
            t.Add("cylinder", "white", new(0.42f, 0.08f, 0.42f), "Bearing", pivot + V3.Up * 0.4f);
            var blocks = new (int body, int shape)[12];
            const float edge = 0.58f;
            int cube = w.Shapes.AddBox(V3.Zero, new V3(edge * 0.5f), Q.Identity);
            for (int i = 0; i < blocks.Length; i++)
            {
                float angle = (i + 0.5f) * (2 * M.Pi / blocks.Length);
                var pos = new V3(M.Cos(angle) * 2.15f, edge * 0.5f, M.Sin(angle) * 2.15f);
                blocks[i] = (w.AddDynamic(cube, new Pose(Q.Identity, pos), 0.7f, Filter.Default),
                    t.Add("box", i % 2 == 0 ? "coral" : "teal", new(edge), "Block"));
            }
            float turns = 0;
            int outside = 0;
            for (int tick = 0; tick <= 300; tick++)
            {
                float rate = MathF.Abs(w.MotionRef(arm).Angular.y);
                turns += rate * w.FixedDelta / (2 * M.Pi);
                if (tick % 2 == 0)
                {
                    t.Set(paddle, w.BodyRef(arm).Pose);
                    outside = 0;
                    foreach (var (body, shape) in blocks)
                    {
                        var pose = w.BodyRef(body).Pose;
                        t.Set(shape, pose);
                        if (pose.pos.x * pose.pos.x + pose.pos.z * pose.pos.z > 2.6f * 2.6f) outside++;
                    }
                    t.Capture(rate < speed * 0.95f ? "Motor under load" : "Running at target speed", rate, turns, outside);
                }
                if (tick < 300) w.Step();
            }
            if (turns < 0.5f || turns > speed || (speed == 4 && turns < 2))
                throw new InvalidOperationException($"Sweeper at {speed} rad/s completed {turns} turns.");
            t.Result = $"The arm made {turns:F2} turns. {outside} of 12 blocks ended outside the ring.";
            return t;
        }
        finally { w.Dispose(); }
    }
}
