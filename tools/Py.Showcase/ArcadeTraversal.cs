using Py.Character;
using Py.Vehicles;

namespace Py.Showcase;

internal static class ArcadeTraversal
{
    public static IEnumerable<Game> Build() =>
    [
        new("stunt-ramp", "Stunt ramp", "Send the car centre through the gold window. Touch down on teal and settle on all four wheels.",
            "Entry speed", "Ramp angle", Stunt, StuntHint),
        new("harbor-swing", "Harbor swing", "Release the rope, land in the white circle and ride the ferry. Release later for more distance. Set drift to 50 to fly straight.",
            "Release time", "Drift left to right", Harbor, HarborHint)
    ];

    const float WindowZ = 3;

    static (int X, int Y) StuntHint(int level) => (14 + level * 17 % 74, 8 + level * 29 % 85);

    static Round Stunt(int level, int speed, int tilt)
    {
        var (x, y) = StuntHint(level);
        float ground = 2.6f + level * 13 % 21 * 0.04f;
        var reference = Launch(x, y, ground);
        float tolerance = 1.25f - level * 0.003f;
        var gate = new Gate(new Pose(Q.Identity, new V3(0, reference.Height, WindowZ)), 2, 0.46f - level * 0.0011f);
        var film = new Take($"Jump {level}", new V3(0, 3.5f, 7), new V3(-36, 16, 2), 30,
            "Speed · km/h", "Height · m", "Wheels down");
        film.Add("box", "teal", new V3(7, 0.035f, 2 * tolerance), "Touchdown zone", new V3(0, ground + 0.02f, reference.Touchdown));
        for (int sign = -1; sign <= 1; sign += 2)
        {
            film.Add("box", "white", new V3(7, 0.05f, 0.12f), "Zone edge", new V3(0, ground + 0.03f, reference.Touchdown + sign * tolerance));
            film.Add("box", "amber", new V3(4.15f, 0.085f, 0.085f), "Window", gate.Pose.pos + V3.Up * (sign * gate.HalfHeight));
            film.Add("box", "amber", new V3(0.15f, gate.HalfHeight * 2, 0.15f), "Window", gate.Pose.pos + V3.Right * (sign * gate.HalfWidth));
        }
        var run = Launch(speed, tilt, ground, film, gate);
        float error = run.Touchdown - reference.Touchdown;
        bool won = run.Passed && MathF.Abs(error) <= tolerance && run.Stable;
        string feedback = !run.Passed ? run.Height > reference.Height ? "Too high. Lower the ramp." : "Too low. Raise the ramp." :
            error < -tolerance ? "Landed short. Add speed." : error > tolerance ? "Overshot the strip. Reduce speed." :
            !run.Stable ? "Try a flatter landing." : $"Stable landing {MathF.Abs(error):0.00} m from centre.";
        film.Result = $"Target at {reference.Touchdown:0.0} m from the lip. {feedback}";
        return new Round(film, won, feedback);
    }

    static (float Height, float Touchdown, bool Passed, bool Stable) Launch(int speed, int tilt, float ground, Take? film = null, Gate gate = default)
    {
        var rotation = M.AxisAngle(V3.Right, -(5 + 0.2f * tilt) * M.DegToRad);
        var tip = new V3(0, 4.5f, 0);
        var road = new V3(0, ground - 0.3f, 15);
        var deck = new V3(7, 0.6f, 26);
        var spawn = tip + rotation * new V3(0, 0.73f, -6.25f);
        var sim = Motion.Car(spawn, road, deck, rotation: rotation);
        try
        {
            var size = new V3(6, 0.55f, 9);
            var slope = new Pose(rotation, tip + rotation * new V3(0, -size.y * 0.5f, -size.z * 0.5f));
            int ramp = sim.World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
            sim.World.AddStatic(ramp, slope, new Filter(1, ~0u));
            int chassis = sim.BodyIds[0];
            float velocity = 9.6f + 0.068f * speed;
            sim.World.MotionRef(chassis).Linear = rotation * V3.Forward * velocity;
            for (int i = 0; i < 4; i++) sim.Wheels[i].AngularVelocity = velocity / sim.WheelSpecs[i].Radius;
            int car = -1, mark = -1;
            if (film != null)
            {
                film.Add("box", "ground", deck, "Runout", road);
                film.Set(film.Add("box", "blue", size, "Launch ramp"), slope);
                for (int i = -1; i <= 1; i += 2)
                {
                    int rail = film.Add("box", "white", new V3(0.12f, 0.045f, 9), "Ramp edge");
                    film.Set(rail, slope.Apply(new V3(2.65f * i, 0.28f, 0)), rotation);
                    film.Add("box", "white", new V3(0.1f, 0.03f, 26), "Lane edge", new V3(3.16f * i, ground + 0.02f, 15));
                }
                mark = film.Add("box", "amber", new V3(5, 0.04f, 0.13f), "First contact");
                film.Hide(mark);
                car = film.Add("car", "coral", VehiclePresets.CarSize, "Stunt car");
            }
            bool passed = false;
            float height = 0, touchdown = 0;
            int stable = 0;
            for (int t = 0; t < 148; t++)
            {
                var before = sim.CarPose(0).pos;
                sim.Step();
                var pose = sim.CarPose(0);
                if (before.z < WindowZ && pose.pos.z >= WindowZ)
                {
                    height = before.y + (pose.pos.y - before.y) * ((WindowZ - before.z) / (pose.pos.z - before.z));
                    passed = film != null && Race.Crossed(gate, before, pose.pos);
                }
                int wheels = 0, onDeck = 0;
                for (int i = 0; i < 4; i++)
                {
                    var hit = sim.Contacts[i];
                    if (hit.Grounded == 0) continue;
                    wheels++;
                    if (hit.Body == 0)
                    {
                        onDeck++;
                        if (touchdown == 0)
                        {
                            touchdown = hit.Point.z;
                            film?.Set(mark, new V3(0, ground + 0.07f, touchdown));
                        }
                    }
                }
                if (film == null)
                {
                    if (touchdown > 0) break;
                    continue;
                }
                stable = onDeck == 4 && pose.Rotate(V3.Up).y > 0.98f ? stable + 1 : 0;
                if ((t & 1) != 0) continue;
                film.Set(car, pose);
                string note = stable >= 12 ? "Settled" : touchdown > 0 ? "Touchdown" : wheels > 0 ? "On the ramp" : "Airborne";
                film.Capture(note, M.Length(sim.World.MotionRef(chassis).Linear) * 3.6f, pose.pos.y, wheels);
                if (stable >= 12) break;
            }
            return (height, touchdown, passed, stable >= 12);
        }
        finally
        {
            sim.Dispose();
        }
    }

    static (int X, int Y) HarborHint(int level) => (30 + level * 11 % 51, 12 + level * 37 % 77);

    static Round Harbor(int level, int release, int drift)
    {
        var (x, y) = HarborHint(level);
        var target = Swing(x, y, null);
        var film = new Take($"Ferry {level}", new V3(0, 5.3f, 2), new V3(-12, 21, -16), 30,
            "Height · m", "To ferry · m", "Speed · m/s");
        float speed = ((level & 1) == 0 ? -1 : 1) * (1.5f + 0.009f * level);
        float radius = 1.25f - 0.00275f * level;
        var run = Swing(release, drift, film, target.Feet, target.Tick, speed, radius);
        bool won = run.OnFerry && M.Length(run.Offset) <= radius;
        string feedback = won ? $"Riding the ferry after landing {M.Length(run.Offset):0.00} m from centre." :
            MathF.Abs(run.Offset.x) > MathF.Abs(run.Offset.z) ? run.Offset.x > 0 ? "Drift farther right." : "Drift farther left." :
            run.Offset.z < 0 ? "Release later." : "Release earlier.";
        film.Result = $"The ferry moves at {MathF.Abs(speed):0.0} m/s. {feedback}";
        return new Round(film, won, feedback);
    }

    static unsafe (V3 Feet, int Tick, V3 Offset, bool OnFerry) Swing(int release, int drift, Take? film, V3 goal = default, int arrival = 0, float speed = 0, float radius = 0)
    {
        var take = film ?? new Take("", default, default, 30);
        using var runner = new Motion.Runner(take, new V3(0, 8, -6));
        runner.Controller.Params.Abilities = PlatformerAbilities.Rope;
        runner.Controller.Params.AirAcceleration = 24;
        runner.Controller.Params.AirMaxSpeed = 20;
        runner.Controller.Params.GroundSharpness = 85;
        var anchor = new V3(0, 12, 0);
        var env = new PlatformerEnv { Anchors = &anchor, AnchorCount = 1 };
        int platform = -1, boat = -1, hull = -1, ring = -1, rope = -1;
        if (film == null)
            runner.Block("Calibration deck", "ground", new V3(24, 1, 30), new V3(0, 1.5f, 4));
        else
        {
            runner.Block("Harbor", "blue", new V3(21, 0.5f, 26), new V3(0, -0.25f, 3));
            var centre = new V3(goal.x - speed * (arrival + 1) / 60, 1, goal.z);
            var size = new V3(radius * 2 + 1, 2, radius * 2 + 1);
            int shape = runner.World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
            platform = runner.World.AddKinematic(shape, new Pose(Q.Identity, centre), Filter.Default);
            runner.World.MotionRef(platform).Linear = V3.Right * speed;
            runner.Characters.AddPlatform(runner.World, platform);
            boat = film.Add("box", "teal", new V3(size.x, 0.4f, size.z), "Ferry deck");
            hull = film.Add("box", "dark", new V3(size.x, 1.6f, size.z), "Ferry hull");
            ring = film.Add("ring", "white", new V3(radius * 2, 0.08f, radius * 2), "Landing zone");
            film.Add("ball", "violet", new V3(0.8f), "Pivot", anchor);
            film.Add("box", "slate", new V3(19, 0.25f, 0.25f), "Gantry", anchor);
            for (int side = -1; side <= 1; side += 2)
                film.Add("cylinder", "slate", new V3(0.4f, 12, 0.4f), "Pier", new V3(side * 9, 6, 0));
            rope = film.Add("link", "white", new V3(0.1f), "Rope");
        }
        int detach = 34 + (release * 29 + 50) / 100;
        int landed = -1;
        bool boarded = false;
        var offset = V3.Zero;
        for (int t = 0; t < 155; t++)
        {
            var move = t > detach && landed == -1 ? V3.Right * ((50 - drift) * 0.02f) : default;
            runner.Tick(move, t == 0 || t == detach ? PlatformerButtons.Interact : default, env);
            if (film == null)
            {
                if (runner.State.IsGrounded) return (runner.Feet, t, default, false);
                continue;
            }
            var pose = runner.World.BodyRef(platform).Pose;
            if (landed == -1 && runner.State.IsGrounded)
            {
                landed = t;
                boarded = runner.State.Parent == platform;
                offset = runner.Feet - pose.pos;
                offset.y = 0;
            }
            if ((t & 1) != 0) continue;
            film.Set(boat, pose.pos + V3.Up * 0.8f);
            film.Set(hull, pose.pos - V3.Up * 0.2f);
            film.Set(ring, pose.pos + V3.Up * 1.04f);
            if (runner.Controller.States[0].Mode == PlatformerMode.Rope) film.Link(rope, anchor, runner.Feet + V3.Up);
            else film.Hide(rope);
            string note = t < detach ? "Swinging" : landed == -1 ? "Released" : runner.State.Parent == platform ? "Riding" : "In the water";
            film.Capture(note, runner.Feet.y, M.Length(M.ProjectOnPlane(runner.Feet - pose.pos, V3.Up)), M.Length(runner.State.Velocity));
        }
        return (runner.Feet, landed, offset, boarded && runner.State.Parent == platform);
    }
}
